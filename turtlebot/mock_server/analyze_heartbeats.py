#!/usr/bin/env python3
"""Mock 서버가 저장한 heartbeat JSONL(--log) 분석: seq 누락, 수신 간격, 끊긴 구간, mode·room 분포.

    python3 mock_server/analyze_heartbeats.py /tmp/hb.jsonl
"""
import json
import sys
from collections import Counter
from datetime import datetime


def main(path):
    rows = [json.loads(line) for line in open(path) if line.strip()]
    if not rows:
        print('비어 있음')
        return
    by_boot = {}
    for r in rows:
        by_boot.setdefault(r['body']['boot_id'], []).append(r)
    for boot, rs in by_boot.items():
        seqs = [r['body']['seq'] for r in rs]
        rx = [datetime.fromisoformat(r['rx']) for r in rs]
        ts = [datetime.fromisoformat(r['body']['ts']) for r in rs]
        span = (rx[-1] - rx[0]).total_seconds()
        gaps = [(a, b) for a, b in zip(seqs, seqs[1:]) if b != a + 1]
        iv = sorted((b - a).total_seconds() for a, b in zip(rx, rx[1:]))
        lat = sorted((a - b).total_seconds() for a, b in zip(rx, ts))
        print(f'boot_id {boot}: heartbeat {len(rs)}개, seq {seqs[0]}~{seqs[-1]}, '
              f'수신 구간 {span / 60:.1f}분')
        print(f'  seq 누락 구간 {len(gaps)}개, 누락 개수 {sum(b - a - 1 for a, b in gaps)}, '
              f'역전 {sum(1 for a, b in gaps if b <= a)}')
        for a, b in gaps[:10]:
            i = seqs.index(b)
            print(f'    {a} → {b} ({b - a - 1}개 누락), 수신 공백 {(rx[i] - rx[i - 1]).total_seconds():.1f}s')
        normal = [x for x in iv if x < 5]
        if normal:
            print(f'  수신 간격(5초 미만만): 평균 {sum(normal) / len(normal):.3f}s, '
                  f'중앙 {normal[len(normal) // 2]:.3f}s, 99% {normal[int(len(normal) * 0.99)]:.3f}s, '
                  f'최대 {normal[-1]:.3f}s, 2초 초과 {sum(1 for x in normal if x > 2.0)}개')
        print(f'  ts→수신 지연: 중앙 {lat[len(lat) // 2] * 1000:.0f}ms, 최대 {lat[-1] * 1000:.0f}ms')
        modes = Counter(r['body']['mode'] for r in rs)
        rooms = Counter(r['body']['room'] for r in rs)
        navs = Counter(r['body']['nav_state'] for r in rs)
        cam = Counter(r['body']['modules']['camera'] for r in rs)
        print(f'  mode {dict(modes)} | nav_state {dict(navs)} | room {dict(rooms)} | camera {dict(cam)}')


if __name__ == '__main__':
    main(sys.argv[1])
