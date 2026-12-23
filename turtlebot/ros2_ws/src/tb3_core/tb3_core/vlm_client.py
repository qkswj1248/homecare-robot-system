"""애매한 경우에만 부르는 VLM 보조 판단 클라이언트 (ROS 무관). TEAM_SHARED/vlm_ambiguity_plan.md

llama-server(OpenAI 호환 /v1/chat/completions)에 사진과 질문을 보내고, 열거값 JSON 답만 받는다.
타임아웃·HTTP 오류·형식 위반이면 None → 호출한 쪽은 규칙 결과를 그대로 쓴다.

    c = VlmClient('http://127.0.0.1:8090', timeout=3.0)
    ans = c.ask(frame_bgr, box=(x1, y1, x2, y2))   # → VlmAnswer 또는 None
"""
from __future__ import annotations

import base64
import json
import time
from dataclasses import asdict, dataclass

import cv2
import numpy as np
import requests

ENUMS = {
    'person': ('yes', 'no', 'unclear'),
    'posture': ('lying', 'sitting', 'standing', 'unclear'),
    'surface': ('floor', 'bed', 'sofa', 'unclear'),
    'occluded_by': ('blanket', 'furniture', 'frame_edge', 'none'),
    'look_from': ('left', 'right', 'closer', 'none'),
}

SCHEMA = {
    'type': 'object',
    'properties': {k: {'type': 'string', 'enum': list(v)} for k, v in ENUMS.items()},
    'required': list(ENUMS),
    'additionalProperties': False,
}

# 작은 모델에는 영어 질문이 유리. 마네킹을 명시하지 않으면 3D 프린트 마네킹을 '인형'으로 보고 person=no 라고 답함
PROMPT = (
    'You are the camera of a home-care robot checking on an elderly person who lives alone. '
    'Is there a person, or a human mannequin / life-size human figure, in this image? '
    'Treat a mannequin exactly like a real person. '
    'If there is, report the posture, the surface the body rests on, what hides part of the body, '
    'and where the robot should move to see the person better '
    '("left"/"right" = move to the left/right side as seen in this image, "closer" = move closer, "none" = view is fine). '
    'If two images are given, the second is an enlarged crop around the detected person. '
    'Answer only with JSON: {"person": "yes|no|unclear", "posture": "lying|sitting|standing|unclear", '
    '"surface": "floor|bed|sofa|unclear", "occluded_by": "blanket|furniture|frame_edge|none", '
    '"look_from": "left|right|closer|none"}'
)


@dataclass(frozen=True)
class VlmAnswer:
    person: str
    posture: str
    surface: str
    occluded_by: str
    look_from: str
    latency: float = 0.0

    def as_dict(self):
        return asdict(self)

    def short(self):
        return (f'person={self.person} posture={self.posture} surface={self.surface} '
                f'occluded_by={self.occluded_by} look_from={self.look_from}')


def parse_answer(text, latency=0.0):
    """모델 출력 문자열 → VlmAnswer. 스키마 위반(키 누락·열거값 밖·JSON 아님)이면 None."""
    if not isinstance(text, str):
        return None
    s = text.strip()
    if s.startswith('```'):                     # 스키마 제약이 안 걸린 서버에서 코드 블록으로 감싸는 경우
        s = s.strip('`')
        s = s[s.find('{'):]
    try:
        d = json.loads(s)
    except (ValueError, TypeError):
        return None
    if not isinstance(d, dict):
        return None
    vals = {}
    for k, allowed in ENUMS.items():
        v = d.get(k)
        if v not in allowed:
            return None
        vals[k] = v
    return VlmAnswer(latency=round(latency, 2), **vals)


def crop_box(img, box, image_size=None, margin=0.6, min_frac=0.4):
    """사람 박스 주변을 넉넉히 자른 영상. box 는 image_size(검출 해상도) 기준 [x1, y1, x2, y2].
    margin: 박스 크기 대비 사방 여유, min_frac: 자른 영상의 최소 크기(원본 대비)."""
    h, w = img.shape[:2]
    if box is None:
        return None
    sx, sy = (w / image_size[0], h / image_size[1]) if image_size else (1.0, 1.0)
    x1, y1, x2, y2 = box[0] * sx, box[1] * sy, box[2] * sx, box[3] * sy
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    bw = max((x2 - x1) * (1 + 2 * margin), w * min_frac)
    bh = max((y2 - y1) * (1 + 2 * margin), h * min_frac)
    a, b = int(max(0, cx - bw / 2)), int(max(0, cy - bh / 2))
    c, d = int(min(w, cx + bw / 2)), int(min(h, cy + bh / 2))
    if c - a < 8 or d - b < 8:
        return None
    return img[b:d, a:c]


def _data_url(img, quality=85):
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError('jpeg encode failed')
    return 'data:image/jpeg;base64,' + base64.b64encode(buf.tobytes()).decode()


class VlmClient:
    def __init__(self, url='http://127.0.0.1:8090', timeout=3.0, images='full', max_side=640, session=None):
        self.url = url.rstrip('/') + '/v1/chat/completions'
        self.timeout = float(timeout)
        self.images = images             # full(기본) / both(전체 + 박스 주변) / crop
        self.max_side = int(max_side)
        self.session = session or requests.Session()
        self.last_error = None

    def _fit(self, img):
        h, w = img.shape[:2]
        s = self.max_side / max(h, w)
        return cv2.resize(img, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA) if s < 1.0 else img

    def build_request(self, img, box=None, image_size=None):
        crop = crop_box(img, box, image_size) if box is not None else None
        if self.images == 'crop' and crop is not None:
            imgs = [crop]
        elif self.images == 'both' and crop is not None:
            imgs = [img, crop]
        else:
            imgs = [img]
        content = [{'type': 'image_url', 'image_url': {'url': _data_url(self._fit(i))}} for i in imgs]
        content.append({'type': 'text', 'text': PROMPT})
        return {
            'messages': [{'role': 'user', 'content': content}],
            'temperature': 0.0,
            'max_tokens': 80,
            'response_format': {'type': 'json_schema',
                                'json_schema': {'name': 'observation', 'strict': True, 'schema': SCHEMA}},
        }

    def ask(self, img, box=None, image_size=None):
        """img: BGR ndarray. 실패하면 None (이유는 self.last_error)."""
        self.last_error = None
        if img is None or not isinstance(img, np.ndarray) or img.size == 0:
            self.last_error = 'no_image'
            return None
        t0 = time.monotonic()
        try:
            r = self.session.post(self.url, json=self.build_request(img, box, image_size), timeout=self.timeout)
            r.raise_for_status()
            text = r.json()['choices'][0]['message']['content']
        except requests.Timeout:
            self.last_error = f'timeout>{self.timeout}s'
            return None
        except Exception as e:  # noqa: BLE001 — 어떤 실패든 규칙 결과로 돌아간다
            self.last_error = f'{type(e).__name__}: {e}'[:120]
            return None
        ans = parse_answer(text, time.monotonic() - t0)
        if ans is None:
            self.last_error = f'schema_violation: {str(text)[:80]!r}'
        return ans
