"""로봇 코어 노드: mode 관리 + 순찰 + heartbeat 리포터 (Step 3) + 응급 시작 경로 A·B (Step 5).

Step 6·7 의 접근 정차·captures·end_emergency 보강도 이 노드에 붙인다.
한 노드에 모으는 이유: heartbeat 에 넣을 값(mode, nav_state, pose, room, event_id, command_result)이
모두 여기서 결정되므로, 노드를 나누면 그 값들을 토픽으로 주고받는 동기화 문제가 생긴다.

    ros2 launch tb3_core robot.launch.py                    # config/robot.yaml 사용
    ros2 launch tb3_core robot.launch.py server_url:=http://192.168.0.10:8080

타이머 2개 (둘 다 ROS executor 스레드에서 돎 → 상태 변수에 락이 필요 없음)
  - 0.2초 tick: 순찰 진행, 경로 B 관찰·판단, 서버 응답(명령) 처리
  - heartbeat_period(벽시계): heartbeat 만들어 전송 스레드에 맡김 (기다리지 않음)

상태 (mode / 순찰 안의 세부 단계 sub)
    patrol ─ sub=patrolling ──(정책: stop_and_observe)──▶ observing ──report_emergency──▶ emergency (경로 B)
                   ▲                                       │  │
                   └────────────── dismiss ────────────────┘  └─reposition─▶ repositioning ─도착─▶ observing
    patrol/idle ──(명령 simulate_mmwave)──▶ emergency (경로 A: 이벤트 먼저 보내고 좌표 접근점으로 출발)
    patrol/idle ──(명령 check_resident)──▶ emergency (활동 미감지: 사고를 열고 방을 차례로 둘러봄, 좌표 없는 경로 A)
    emergency 안 (Step 6, tb3_core.emergency): 접근(경로 A) → arrived/nav_failed → 사람 확인(person_found) 또는
              360° 탐색 → 반경 1m 접근점 2곳 → person_not_found. 확인 뒤 사진(PhotoSession) → capture_done.
              바닥 발견(경로 A 는 좌표 도착)~종료 동안 카메라 영상을 MediaMTX 로 송출 (streamer.py, interface H절), 사진은 captures.py 가 올림
    emergency ──(명령 end_emergency)──▶ patrol (그 자리는 ignore_after_end_sec 동안 다시 신고 안 함)
    독 대기 (idle_behavior=dock, 12/14 컨셉): 순찰 대신 mode=idle 로 독에 들어가 대기 (heartbeat docked=true).
      독 앞 목표점(NAV2) → 제자리 yaw 맞춤 → 저속 직진(tb3_core.dock) → docked. 출동 명령이 오면 후진 이탈 뒤 응급 흐름,
      end_emergency 뒤에는 다시 독으로. 독 진입 실패는 후진해 나와 dock_retry_sec 뒤 다시
    응급 중 end_emergency 외 명령 → failed(busy_emergency)
판단은 tb3_core.policy.decide() 가 하고, 이 노드는 고른 스킬을 실행만 한다.
"""
import json
import math
import os
import threading
import time
import uuid
from dataclasses import fields, replace
from datetime import datetime
from zoneinfo import ZoneInfo

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String

from tb3_core.aruco import ArucoConfig, ArucoHomeDetector
from tb3_core.captures import CaptureUploader
from tb3_core.dock import (DockConfig, DockController, WallHeadingHold, align_w, front_min, front_wall_angle, lateral_offset,
                           marker_lateral_offset, sector_min, steer_w, wrap)
from tb3_core.emergency import EmergencyConfig, EmergencyFlow, PhotoConfig, PhotoSession
from tb3_core.medication import MedicationConfig, MedicationFlow
from tb3_core.events import EventIdGen, EventSender, Incident
from tb3_core.outbox import Outbox
from tb3_core.geometry import (GroundProjector, approach_candidates, disc_points, look_from_rank, point_toward,
                               side_views)
from tb3_core.streamer import Streamer
from tb3_core.stuck import StallMonitor, rear_clear, rear_min
from tb3_core.heartbeat import COMPLETED, FAILED, CommandTracker, HeartbeatBuilder, person_unavailable
from tb3_core.http_sender import HeartbeatSender
from tb3_core.patrol import Patrol
from tb3_core.policy import CAND_TRIGGER, FINAL_CALL_WHY, VLM_REASONS, Finding, PolicyConfig, ask_vlm_early, decide
from tb3_core.vlm_client import VlmClient
from tb3_core.spots import UNCERTAIN_DISMISS, SpotMemory
from tb3_core.incident_store import IncidentStore
from tb3_core.lights import Lights, dispatch_clip_for, is_night
from tb3_nav.go_to import ARRIVED, GoTo
from tb3_nav.go_to import FAILED as NAV_FAILED
from tb3_nav.rooms import RoomMap

CAMERA_TYPES = {'camera_info': CameraInfo, 'compressed': CompressedImage, 'raw': Image}


def _dock_param(name):
    """DockConfig 필드 → ROS 파라미터 이름 (dock_ 접두어, dock_timeout 은 그대로)."""
    return name if name.startswith('dock_') else 'dock_' + name


def _med_param(name):
    """MedicationConfig 필드 → ROS 파라미터 이름 (med_ 접두어)."""
    return name if name.startswith('med_') else 'med_' + name


class RobotNode(Node):
    def __init__(self):
        super().__init__('tb3_robot')
        home = get_package_share_directory('tb3_home')
        p = self.declare_parameter
        p('robot_id', 'tb3-01')
        p('map_id', 'home-01')
        p('timezone', 'Asia/Seoul')
        p('server_url', 'http://127.0.0.1:8080')
        p('token', 'dev-token')               # 환경변수 TB3_SERVER_TOKEN 이 있으면 그쪽 우선
        p('heartbeat_period', 1.0)
        p('http_timeout', 1.0)
        p('rooms_file', os.path.join(home, 'maps', 'home-01_rooms.yaml'))
        p('patrol_rooms', ['living', 'bedroom'])
        p('check_rooms', ['living', 'bedroom'])   # 활동 미감지 출동(check_resident) 때 둘러볼 방 순서 (room_goals 에서 봄)
        p('dwell_sec', 5.0)
        p('retry_wait_sec', 3.0)
        p('go_to_timeout', 90.0)
        p('autostart_patrol', True)
        p('idle_behavior', 'patrol')       # patrol: 평소 순찰 / dock: 평소 독에서 대기 (12/14 컨셉, rooms 파일의 dock.front 필요)
        for f in fields(DockConfig):       # dock_<이름>: 독 진입·이탈 판단값 (tb3_core/dock.py DockConfig 기본값)
            p(_dock_param(f.name), getattr(DockConfig, f.name))
        p('dock_align_tol', 0.05)          # 독 앞에서 진입 전 yaw 맞춤 허용 오차 (rad). NAV2 도착 yaw 오차 0.25 는 너무 큼
        p('dock_align_gain', 1.5)          # yaw 맞춤 회전 속도 = gain × 오차 (rad/s per rad)
        p('dock_align_max_w', 0.4)         # yaw 맞춤 최대 회전 속도 (rad/s)
        p('dock_align_min_w', 0.15)        # 이보다 느리면 바퀴 마찰로 안 돎
        p('dock_align_timeout', 10.0)      # yaw 맞춤 상한 (s). 넘었을 때 오차가 dock_align_max_err 안이면 진입
        p('dock_align_max_err', 0.35)      #   … 넘거나 위치를 모르면 진입하지 않고 실패 (재시도 대기)
        p('dock_handoff_dist', 0.0)        # NAV2 이동 중 독 앞 목표점에 이만큼 들어오면 방향 맞추기를 독 정렬(마커)에 넘김 (m, 0 = 끔)
        p('dock_retry_sec', 15.0)          # 독 가기·진입 실패 뒤 다시 시도까지 (s)
        p('dock_left_margin', 0.10)        # docked 인데 정면 거리가 정차 기준 + 여유 + 이 값보다 2초 이어 멀면 독에서 밀려난 것으로 봄
        p('dock_heading_gain', 2.5)        # 진입·이탈 직진 중 벽 수직 방향 유지 (rad/s per rad)
        p('dock_heading_max_w', 0.35)
        p('dock_line_gain', 5.0)           # 진입: HOME 중심선 따라가기. 옆 오차 1m 당 목표 방향을 atan(gain) 만큼 꺾음
        p('dock_line_max_turn', 0.50)      #   꺾는 상한 (rad)
        p('dock_aruco_enabled', True)      # 진입(align·entering) 동안만 카메라로 HOME ArUco 마커를 읽어 정밀 정렬
        p('dock_aruco_id', 0)              # DICT_4X4_50 마커 ID
        p('dock_aruco_size', 0.08)         # 검은 마커 외곽 정사각형 한 변 길이 (m)
        p('dock_aruco_min_dist', 0.24)     # 카메라 우측 편심(4.7cm)으로 좌측 경계 잘리기 전 맞춰 둔 수직 축으로 직진 마무리
        p('dock_aruco_stale_sec', 0.45)
        p('dock_wall_sector_deg', 30.0)    # 평평한 정면 벽 수직 각도 계산용 라이다 섹터 (deg)
        p('dock_hold_tol', 0.06)           # 정차 중 라이다 벽 수직 오차가 이보다 크면 제자리에서 수직으로 되돌림 (rad, 카메라 안 씀)
        p('dock_hold_stop_tol', 0.02)      # 되돌리기 시작했으면 이 안으로 들어올 때까지 돈다 (히스테리시스, 잡음에 켜졌다 꺼졌다 방지)
        p('dock_hold_settle_sec', 1.0)     # 보정 회전을 멈춘 뒤 이 시간 동안은 다시 시작하지 않음 (서고 새 스캔 받을 시간)
        p('dock_hold_sector_deg', 80.0)    # 정차 중 벽 각도는 넓은 섹터로 (0.16m 에서 30° 섹터는 벽 위 점이 ±4cm 뿐이라 잡음이 큼)
        p('dock_side_deg', [45.0, 100.0])  # (폴백용) 좌우 거리를 잴 라이다 방향 범위
        p('dock_center_zone', 0.40)
        for f in fields(MedicationConfig):  # med_<이름>: 복약 배달 판단값 (tb3_core/medication.py MedicationConfig 기본값)
            p(_med_param(f.name), getattr(MedicationConfig, f.name))
        p('speech_topic', '/tb3/speech')   # 음성 클립 키 발행 토픽 (Pi 의 tb3_pi speech_node 가 재생)
        p('dispatch_notice_sources', ['simulation', 'activity_alarm'])   # 이 source 로 응급 출동할 때 출동 음성 고지 발행
        p('dispatch_notice_clip', 'dispatch_notice')                     # 출동 음성 고지 클립 키 (interface H절)
        p('battery_topic', '/battery_state')
        p('battery_empty_v', 11.0)            # percentage 가 없을 때 전압 환산: 3S LiPo 11.1V 기준
        p('battery_full_v', 12.6)
        p('camera_topic', '/camera/camera_info')
        p('camera_msg_type', 'camera_info')   # camera_info / compressed / raw
        p('camera_stale_sec', 3.0)
        p('person_topic', '/person_observation')   # tb3_vision 출력 (JSON)
        p('person_stale_sec', 2.0)                 # 이보다 오래된 관찰이면 unavailable
        # Step 5: 응급
        p('event_id_file', '~/.tb3/event_ids.json')  # 날짜별 마지막 event_id 번호 (재시작해도 이어서)
        p('approach_dist', 0.7)            # 경로 A: 좌표에서 이만큼 떨어진 접근점 (Step 6 에서 빈 곳 고르기 보강)
        p('path_b_enabled', True)
        p('camera_height', 0.107)          # 바닥 투영용 카메라 위치 (base_footprint 기준, m). 시뮬 waffle 값, 실물은 12/21 실측
        p('camera_x', 0.069)
        p('camera_y', -0.047)
        p('camera_hfov', 0.942)            # Pi 카메라 약 54°
        p('camera_yaw', 0.0)               # 카메라 좌우 틀어짐 (rad, + 왼쪽). 시뮬 0, 실물은 real_overrides.yaml
        p('camera_pitch', 0.0)             # 카메라 기울기 (rad, + 아래)
        p('zone_margin', 0.20)             # 누워도 되는 구역 여유폭 (투영 오차)
        p('settle_sec', 2.5)
        p('observe_sec', 10.0)
        p('observe_timeout_sec', 30.0)     # 한 자리 관찰 상한 (policy.py)
        p('lost_sec', 3.0)
        p('not_lying_sec', 4.0)
        p('max_repositions', 2)
        p('reposition_dists', [0.8, 0.55])
        p('reposition_angles_deg', [90.0, -90.0, 60.0, -60.0, 120.0, -120.0])
        p('wall_clearance', 0.25)          # 다시 보기 지점은 방 경계(벽 중심선)에서 이만큼 안쪽
        p('ignore_radius', 0.6)            # dismiss·응급 종료한 자리 둘레는 한동안 다시 보지 않음
        p('ignore_sec', 60.0)
        p('ignore_after_end_sec', 1800.0)  # 관제가 닫은 자리 (12/13 결정 13번: 물건이라 판정 → 길게)
        p('repeat_dismiss_n', 3)           # 같은 자리 '판단 못 하고 지나감'이 이만큼 쌓이면 관제에 suspected
        p('repeat_dismiss_window_sec', 600.0)
        p('cannot_get_up_sec', 60.0)       # 바닥 누움 + 움직임 → 이만큼이면 suspected (12/13 결정 12번)
        p('posture_recover_sec', 3.0)      # 누움을 본 뒤 앉음·서 있음이 이만큼 이어지면 자세 회복
        p('lying_observe_timeout_sec', 80.0)
        p('incident_max_resume_sec', 3600.0)   # 응급 중 재시작: 이보다 오래된 응급은 이어 가지 않음 (12/13 결정 10번)
        p('odom_topic', '/odom')
        p('cmd_vel_topic', '/cmd_vel')
        p('still_lin', 0.01)               # 오도메트리 속도가 이 아래면 정지 (m/s, rad/s)
        p('still_ang', 0.4)                # 시뮬 로봇은 명령 없이도 0.05~0.37rad/s 로 돎 → 비전이 회전 보정, 확실한 회전만 관찰 재시작
        p('face_deadband', 0.08)           # 관찰 중 사람 방향 유지: 이 각도(rad, 약 4.6°) 넘게 벗어나면 돌려 맞춤
        p('face_gain', 1.0)                # 회전 속도 = gain × 각도 오차 (rad/s)
        p('face_max_w', 0.06)              # still_ang 아래로: 보정 회전이 관찰을 끊지 않게 (비전이 회전 보정)
        p('moved_min_sec', 1.0)
        # 끼임 (stuck.py): 명령은 있는데 stall_sec 동안 안 움직임 → 복구(뒤가 비면 후진, 막혔으면 제자리 회전) → 하던 일 계속
        p('stall_sec', 3.0)
        p('scan_topic', '/scan')
        p('recover_back_speed', 0.05)      # 후진 속도 m/s
        p('recover_sec', 2.0)              # 복구 동작 시간 (후진 0.05 × 2 = 10cm)
        p('recover_turn_speed', 0.6)       # 뒤가 막혔을 때 제자리 회전 rad/s
        p('stuck_max', 3)                  # 끼임이 연속 이만큼(또는 순찰 연속 실패 이만큼)이면 mode=error, 순찰 멈춤
        p('stuck_retry_sec', 60.0)         # error 에서 이만큼마다 복구 후 순찰 재시도
        # 사람 추정 위치를 NAV2 가상 장애물로 (nav2_params.yaml obstacle_layer 의 person 관측원)
        p('virtual_obstacle_topic', '/virtual_obstacles')
        p('person_obstacle_radius', 0.15)  # 마네킹 길이 0.175m + 위치 추정 오차 약 0.1m
        p('approach_if_farther', 1.0)      # 경로 B: 사람이 이보다 멀면 다가가서 관찰
        p('observe_dist', 0.7)             #   … 사람에서 이 거리까지
        # Step 6: 접근 정차·사람 확인·사진·영상
        p('costmap_topic', '/global_costmap/costmap')   # 접근점이 빈 곳인지 (OccupancyGrid 0~100)
        p('approach_max_cost', 50)         # 접근점 비용 상한 (99 = 로봇이 벽에 닿음). 없으면 98 까지 완화
        p('approach_tries', 3)             # 첫 접근점 후보 수 (nav_failed 마다 다음)
        p('search_dist', 1.0)              # 사람이 안 보이면: 좌표 반경 이 거리 접근점
        p('search_points', 2)              #   … 이만큼
        p('look_sec', 4.0)                 # 한 자리에서 사람을 찾는 시간
        p('spin_speed', 0.5)               # 360° 탐색 각속도 rad/s
        p('assess_sec', 3.0)               # 확인 뒤 자세가 바뀐 채 이만큼 → assessment_updated
        p('photo_extra_max', 2)            # 시점 바꾸기 최대 자리 수 (12/13: 2곳·60초, suspected 이거나 얼굴 사진 없을 때만)
        p('photo_total_sec', 60.0)         # 촬영 전체 상한
        p('photo_first_wait_sec', 6.0)     # 첫 자리에서 얼굴 보이는 사진 기다림
        p('photo_spot_wait_sec', 5.0)
        p('photo_dists', [0.7, 0.5])       # 추가 각도 자리 거리 (0.7 이 막히면 근접 0.5)
        p('capture_topic', '/vision/capture/compressed')   # 비전 노드가 사람 확정 프레임을 640x480 JPEG 로
        p('outbox_db', '~/.tb3/outbox.db')          # Step 7: ACK 안 된 이벤트·사진 영속 큐 (재시작해도 남음)
        p('outbox_max_age_sec', 86400.0)            #   … 이보다 오래 못 보낸 항목은 포기 (expired)
        p('capture_retry_window_sec', 30.0)         # 사진: 이 동안 빠른 재시도 → 이후 로컬 큐 보관
        p('capture_kept_retry_sec', 30.0)           #   … 보관 사진 재시도 간격 (서버가 다시 응답하면 즉시)
        p('stream_enabled', True)
        p('stream_topic', '/camera/image_raw')             # 실물: /camera/image_raw/compressed + stream_msg_type compressed
        p('stream_msg_type', 'raw')        # raw / compressed
        p('ffmpeg', '~/tb3_tools/ffmpeg')
        p('rtsp_base', 'rtsp://127.0.0.1:8554')            # MediaMTX (노트북). 관제는 WebRTC :8889/<stream_id>
        p('stream_fps', 10)
        # 애매한 경우에만 VLM 보조 판단 (TEAM_SHARED/vlm_ambiguity_plan.md). 문제가 생기면 끄기만 하면 됨
        p('vlm_enabled', False)
        p('vlm_fast_suspect', True)        # YOLO 누움 후보 + VLM 바닥 누움 일치 → 바로 suspected (vlm_enabled 일 때만)
        p('vlm_candidate_stop', True)          # VLM 이 켜졌을 때 후보(0.30~0.55) + 바닥 sitting/unknown 에서도 멈춰 묻기
        p('vlm_url', 'http://127.0.0.1:8090')     # llama-server (OpenAI 호환)
        p('vlm_timeout_sec', 3.0)                  # 넘으면 버리고 규칙 결과
        p('vlm_max_calls_per_spot', 2)
        p('vlm_images', 'full')                    # full / both / crop (자른 사진은 frame_edge 가림으로 오답, 12/19)
        p('vlm_camera_topic', '')                  # 빈 값 = stream_topic
        p('vlm_camera_msg_type', '')               # 빈 값 = stream_msg_type (raw / compressed)
        p('vlm_save_dir', '')                      # VLM 에 보낸 사진을 여기에 남김 (빈 값 = 안 남김, 원인 확인용)
        p('vlm_frame_stale_sec', 1.0)              # 이보다 오래된 프레임이면 묻지 않음
        # 조명·촬영 LED (12/13 설계 결정 3번·4번). 실물은 Pi GPIO LED 모듈이 Bool 토픽을 구독
        p('night_light_enabled', True)     # 경로 A + 야간이면 조명 켜고 출동 (순찰 중에는 켜지 않음)
        p('night_start_hour', 22)          # 야간 시간대 (현지 시각, 자정 넘김 가능)
        p('night_end_hour', 6)
        p('light_topic', '/tb3/light')
        p('rec_led_topic', '/tb3/rec_led')
        g = lambda name: self.get_parameter(name).value   # noqa: E731

        self.rooms = RoomMap.load(g('rooms_file'))
        self.nav = GoTo(self, self.rooms, timeout_sec=g('go_to_timeout'))
        self.patrol = Patrol(self.nav, g('patrol_rooms'), dwell_sec=g('dwell_sec'),
                             retry_wait_sec=g('retry_wait_sec'), logger=self.get_logger().info)
        self.mode = 'idle'
        self.sub = 'patrolling'   # mode=patrol 일 때: patrolling / observing / repositioning
        self.event_id = None      # 응급 중에만
        self._person_found_eid = None   # person_found 를 보낸 사고의 event_id (heartbeat detected 낮춤 해제)
        self.incident = None
        self.robot_id, self.map_id, self.tz_name = g('robot_id'), g('map_id'), g('timezone')

        self.hb = HeartbeatBuilder(g('robot_id'), g('map_id'), tz=g('timezone'))
        self.check_rooms = list(g('check_rooms'))
        self.cmds = CommandTracker(handlers={'simulate_mmwave': self._cmd_simulate_mmwave,
                                             'check_resident': self._cmd_check_resident,
                                             'deliver_medication': self._cmd_deliver_medication,
                                             # 서버 명령 이름 (12/15 서버 회신). 동작은 deliver_medication 과 같다
                                             'medication_reminder': self._cmd_deliver_medication,
                                             'end_emergency': self._cmd_end_emergency},
                                   guard=self._command_guard, tz=g('timezone'), logger=self.get_logger().info)
        token = os.environ.get('TB3_SERVER_TOKEN', g('token'))
        base = g('server_url').rstrip('/')
        url = base + '/api/robot/heartbeat'
        self.sender = HeartbeatSender(url, token, timeout_sec=g('http_timeout'), logger=self._log_level)
        self.outbox = Outbox(g('outbox_db'), max_age_sec=g('outbox_max_age_sec'))
        if self.outbox.expired:
            self.get_logger().warning(f'재전송 큐: 오래돼 포기한 항목 {len(self.outbox.expired)}개 {self.outbox.expired[:5]}')
        left_ev, left_cap = self.outbox.count('event'), self.outbox.count('capture')
        if left_ev or left_cap:
            self.get_logger().warning(f'재전송 큐: 이전 실행에서 못 보낸 이벤트 {left_ev}개·사진 {left_cap}장 → 순서대로 재전송')
        self.events = EventSender(base + '/api/robot/events', token, self.outbox, logger=self._log_level,
                                  on_link=lambda: getattr(self, 'uploader', None) and self.uploader.wake())
        self.ids = EventIdGen(g('event_id_file'), tz=g('timezone'))

        # 경로 B
        self.path_b = g('path_b_enabled')
        self.approach_dist = g('approach_dist')
        self.proj = GroundProjector(cam_height=g('camera_height'), cam_x=g('camera_x'), cam_y=g('camera_y'),
                                    hfov=g('camera_hfov'), yaw=float(g('camera_yaw')), pitch=float(g('camera_pitch')))
        self.zone_margin = g('zone_margin')
        self.pcfg = PolicyConfig(settle_sec=g('settle_sec'), observe_sec=g('observe_sec'),
                                 observe_timeout_sec=g('observe_timeout_sec'), lost_sec=g('lost_sec'),
                                 not_lying_sec=g('not_lying_sec'), max_repositions=g('max_repositions'),
                                 moved_min_sec=g('moved_min_sec'), approach_if_farther=g('approach_if_farther'),
                                 cannot_get_up_sec=g('cannot_get_up_sec'), recover_sec=g('posture_recover_sec'),
                                 lying_observe_timeout_sec=g('lying_observe_timeout_sec'))
        self.observe_dist = g('observe_dist')
        self.repo_dists = list(g('reposition_dists'))
        self.repo_angles = [math.radians(a) for a in g('reposition_angles_deg')]
        self.wall_clearance = g('wall_clearance')
        self.ignore_radius, self.ignore_sec = g('ignore_radius'), g('ignore_sec')
        self.ignore_after_end_sec = g('ignore_after_end_sec')
        self.spots = SpotMemory(radius=self.ignore_radius, repeat_n=g('repeat_dismiss_n'),
                                repeat_window_sec=g('repeat_dismiss_window_sec'))
        self.finding = None
        self._others_posture = None
        self._repo_goals = []
        self._last_decision = None
        self._emerg_nav_reported = None
        self._last_target = None
        self._upgrade_log_t = 0.0
        self._streaming = False           # 이번 응급에서 영상 송출을 시작했나 (interface H절: 바닥 발견·경로 A 도착 때부터)
        # 관찰할 때 로봇이 정말 멈췄는지: 이동 취소 후에도 2초 넘게 조금씩 회전하는 것을 12/12 시험에서 확인
        self.still_lin, self.still_ang = g('still_lin'), g('still_ang')
        self.face_deadband, self.face_gain, self.face_max_w = g('face_deadband'), g('face_gain'), g('face_max_w')
        self.stall = StallMonitor(stall_sec=g('stall_sec'))
        self.recover_back, self.recover_sec, self.recover_turn = (g('recover_back_speed'), g('recover_sec'),
                                                                  g('recover_turn_speed'))
        self.stuck_max, self.stuck_retry_sec = g('stuck_max'), g('stuck_retry_sec')
        self.stuck_count = 0             # 연속 끼임 (순찰 도착하면 0)
        self._recovery = None            # 복구 동작 중: {'until', 'twist', 'resume'}
        self.error_reason = None         # mode=error 이유 ('stuck' / 'nav_failed_repeatedly' / 'nav2_unavailable')
        self._error_retry_at = 0.0
        self._arrived_seen = 0
        self._scan = None

        # Step 6
        self.ecfg = EmergencyConfig(approach_dist=g('approach_dist'), alt_dist=g('search_dist'),
                                    alt_count=g('search_points'), max_approach_tries=g('approach_tries'),
                                    look_sec=g('look_sec'), spin_speed=g('spin_speed'), assess_sec=g('assess_sec'))
        self.phcfg = PhotoConfig(extra_max=g('photo_extra_max'), total_sec=g('photo_total_sec'),
                                 first_wait_sec=g('photo_first_wait_sec'), spot_wait_sec=g('photo_spot_wait_sec'),
                                 dists=tuple(g('photo_dists')))
        self.approach_max_cost = g('approach_max_cost')
        self.flow = None                 # EmergencyFlow (응급 중)
        self.photo = None                # PhotoSession (사람 확인 뒤)
        self.start_mid = None            # emergency_started message_id (사진은 이것이 ACK 된 뒤)
        self.capture_seq = 0
        self.photo_done = False          # 이 사고의 capture_done 을 보냄 (재시작 뒤 다시 찍지 않게)
        self._incident_started = None    # 사고 시작 시각 (epoch 초, 저장용)
        self._spinning = False
        self._costmap = None
        self.create_subscription(OccupancyGrid, g('costmap_topic'), self._on_costmap,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self._cap_imgs, self._cap_meta = {}, {}      # 영상 시각 → JPEG / 그 프레임의 검출 정보 (짝 맞춤)
        self._cap_latest = None
        self.create_subscription(CompressedImage, g('capture_topic'), self._on_capture, 10)
        self.uploader = CaptureUploader(base + '/api/robot/captures', token, self.events.is_acked, self.outbox,
                                        logger=self._log_level, retry_window_sec=g('capture_retry_window_sec'),
                                        kept_retry_sec=g('capture_kept_retry_sec'))
        self.tz = ZoneInfo(g('timezone'))
        self.stream_enabled = g('stream_enabled')
        self.stream_topic, self.stream_msg_type = g('stream_topic'), g('stream_msg_type')
        self.streamer = Streamer(ffmpeg=g('ffmpeg'), rtsp_base=g('rtsp_base'), fps=g('stream_fps'),
                                 logger=self._log_level)
        self._stream_sub = None
        self.vlm_enabled = g('vlm_enabled')
        self.vlm_timeout = g('vlm_timeout_sec')
        self.vlm_max_calls = g('vlm_max_calls_per_spot')
        self.vlm_frame_stale = g('vlm_frame_stale_sec')
        self.vlm_save_dir = os.path.expanduser(g('vlm_save_dir'))
        self._vlm_lock = threading.Lock()
        self._vlm_frame = None            # (msg, monotonic) — 최신 카메라 프레임 1장 (디코딩은 물을 때만)
        self._vlm_result = None           # 스레드가 넣는 (finding, view, reason, answer, error)
        # 후보만 보이는 자세 미확정에서 멈추기는 VLM 이 켜졌을 때만 (꺼지면 규칙만과 완전히 같음)
        self.pcfg.vlm_fast_suspect = bool(self.vlm_enabled and g('vlm_fast_suspect'))
        self.pcfg.vlm_candidate_stop = bool(self.vlm_enabled and g('vlm_candidate_stop'))
        if self.vlm_enabled:
            self.vlm = VlmClient(g('vlm_url'), timeout=self.vlm_timeout, images=g('vlm_images'))
            topic = g('vlm_camera_topic') or g('stream_topic')
            mtype = g('vlm_camera_msg_type') or g('stream_msg_type')
            self.create_subscription(CompressedImage if mtype == 'compressed' else Image, topic,
                                     self._on_vlm_frame, qos_profile_sensor_data)
            self.get_logger().info(f'[VLM] 보조 판단 켜짐: {g("vlm_url")} timeout={self.vlm_timeout}s 카메라={topic}')
        self.lights = Lights(night_light=g('night_light_enabled'))
        self.night_hours = (g('night_start_hour'), g('night_end_hour'))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.light_pub = self.create_publisher(Bool, g('light_topic'), latched)
        self.rec_led_pub = self.create_publisher(Bool, g('rec_led_topic'), latched)
        self.speech_pub = self.create_publisher(String, g('speech_topic'), 10)
        self.dispatch_notice_sources = tuple(g('dispatch_notice_sources') or ())
        self.dispatch_notice_clip = str(g('dispatch_notice_clip') or '').strip()
        for pub in (self.light_pub, self.rec_led_pub):
            pub.publish(Bool(data=False))
        self.create_subscription(LaserScan, g('scan_topic'), self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, g('cmd_vel_topic'), self._on_cmd_vel, 10)
        self.obst_pub = self.create_publisher(PointCloud2, g('virtual_obstacle_topic'), 10)
        self.obst_radius = g('person_obstacle_radius')
        self._obst_sent = None           # 마지막으로 보낸 장애물 중심 (None = 빈 점구름 보냄)
        self.robot_moving = None
        self._odom_twist = (0.0, 0.0)
        self._odom_xy = (0.0, 0.0)
        self._odom_yaw = 0.0
        self._dock_yaw = 0.0              # 독 진입·이탈 중 유지할 오도메트리 방향
        self._has_dock_yaw = False        # align 에서 독 진입 축 오도메트리 방향을 잡았는지
        self.create_subscription(Odometry, g('odom_topic'), self._on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, g('cmd_vel_topic'), 10)
        self._zero_until = 0.0

        self.battery = None
        self.batt_empty_v = g('battery_empty_v')
        self.batt_full_v = g('battery_full_v')
        self.create_subscription(BatteryState, g('battery_topic'), self._on_battery, 10)
        self.camera_stale_sec = g('camera_stale_sec')
        self._camera_last = None
        self._camera_K = None
        self.create_subscription(CAMERA_TYPES[g('camera_msg_type')], g('camera_topic'),
                                 self._on_camera, qos_profile_sensor_data)

        self.person_obs = None           # 비전 노드의 마지막 관찰 (dict)
        self._person_mono = None
        self.person_stale_sec = g('person_stale_sec')
        self.create_subscription(String, g('person_topic'), self._on_person, 10)

        self.create_timer(0.2, self._tick)
        # heartbeat 는 '벽시계' 기준 주기여야 한다(서버가 수신 시각으로 10초/30초 판정).
        # use_sim_time 이면 기본 타이머는 Gazebo 시계를 따라가 실시간보다 느려질 수 있어 STEADY 시계로 돌린다
        self.create_timer(g('heartbeat_period'), self._send_heartbeat,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._autostart = g('autostart_patrol')
        self.idle_behavior = g('idle_behavior')
        if self.idle_behavior not in ('patrol', 'dock'):
            self.get_logger().error(f'idle_behavior={self.idle_behavior} 를 모름 (patrol/dock) → 순찰로')
            self.idle_behavior = 'patrol'
        if self.idle_behavior == 'dock' and self.rooms.dock_front is None:
            self.get_logger().error('idle_behavior=dock 인데 rooms 파일에 dock.front 가 없음 → 순찰로')
            self.idle_behavior = 'patrol'
        self.dock = DockController(DockConfig(**{f.name: type(getattr(DockConfig, f.name))(g(_dock_param(f.name)))
                                                 for f in fields(DockConfig)}))
        self.dock_align_tol, self.dock_align_max_w = g('dock_align_tol'), g('dock_align_max_w')
        self.dock_align_gain, self.dock_align_min_w = g('dock_align_gain'), g('dock_align_min_w')
        self.dock_align_max_err = g('dock_align_max_err')
        self.dock_side_deg = [float(a) for a in g('dock_side_deg')]
        self.dock_left_margin = g('dock_left_margin')
        self._dock_center = False          # 진입 중 가이드·홈 안에 들어와 라이다 가운데 맞춤으로 바꿨나
        self._undock_retry = False         # 이탈 끼임 뒤 한 번 더 후진했나
        self._dock_far_since = None
        self.dock_handoff_dist = float(g('dock_handoff_dist'))
        self.dock_align_timeout, self.dock_retry_sec = g('dock_align_timeout'), g('dock_retry_sec')
        self.dock_heading_gain, self.dock_heading_max_w = g('dock_heading_gain'), g('dock_heading_max_w')
        self.dock_line_gain, self.dock_line_max_turn = g('dock_line_gain'), g('dock_line_max_turn')
        self.dock_center_zone = g('dock_center_zone')
        self.dock_aruco_enabled = bool(g('dock_aruco_enabled'))
        self.dock_aruco_min_dist = float(g('dock_aruco_min_dist'))
        self.dock_aruco_stale_sec = float(g('dock_aruco_stale_sec'))
        self.dock_wall_sector_deg = float(g('dock_wall_sector_deg'))
        self.dock_hold = WallHeadingHold(float(g('dock_hold_tol')), float(g('dock_hold_stop_tol')),
                                         settle_sec=float(g('dock_hold_settle_sec')))
        self.dock_hold_sector_deg = float(g('dock_hold_sector_deg'))
        self.aruco = ArucoHomeDetector(ArucoConfig(
            marker_id=int(g('dock_aruco_id')),
            marker_size=float(g('dock_aruco_size')),
            cam_x=float(g('camera_x')),
            cam_y=float(g('camera_y')),
            hfov=float(g('camera_hfov')),
            cam_yaw=float(g('camera_yaw')),
            cam_pitch=float(g('camera_pitch')),
        )) if self.dock_aruco_enabled else None
        self._dock_cam_sub = None          # align·entering 동안만 카메라 구독 (정차 후 즉시 해제해 사생활 원칙 유지)
        self._aruco_obs = None             # 마지막 ArucoObservation
        self._aruco_mono = 0.0
        self._aruco_infer_mono = 0.0
        self._aruco_seen = False           # 이번 진입에서 ArUco 마커로 중심선을 잡았는지
        self._aruco_last_lat = None
        # 독 단계: None / to_front(NAV2) / align(yaw 맞춤) / entering / docked / leaving / failed(재시도 대기)
        self.dock_phase = None
        self._dock_t0 = 0.0
        self._dock_retry_at = 0.0
        self._dock_after_leave = None
        self.mcfg = MedicationConfig(**{f.name: type(getattr(MedicationConfig, f.name))(g(_med_param(f.name)))
                                        for f in fields(MedicationConfig)})
        self.med = None                    # 마지막 복약 배달 흐름 (종료 뒤에도 다음 배달 전까지 heartbeat 용으로 보관)
        self._med_spinning = False
        # 응급 중 재시작이었나 (12/13 결정 10번): 저장된 응급이 있으면 NAV2 가 준비된 뒤 이어 간다
        self.incident_store = IncidentStore(self.outbox, max_resume_sec=g('incident_max_resume_sec'))
        self._resume_plan = self.incident_store.load()
        if self._resume_plan:
            self.get_logger().warning(f'저장된 응급 {self._resume_plan[1]["event_id"]} 있음 ({self._resume_plan[0]}) '
                                      f'→ NAV2 준비되면 처리')
        self._started_mono = time.monotonic()
        self.get_logger().info(f'boot_id={self.hb.boot_id} → {url} (주기 {g("heartbeat_period")}s)')

    # ------------------------------------------------------------------ 입력
    def _on_battery(self, msg):
        """실물: turtlebot3_node 가 OpenCR 보드에서 잰 배터리 전압으로 /battery_state 발행 (Pi 에 ADC 불필요).
        percentage 가 유효하면 그대로, 비어 있으면(NaN·0) 전압을 3S LiPo 범위로 선형 환산한다."""
        pct = msg.percentage
        if not math.isnan(pct) and pct > 0.0:
            self.battery = pct / 100.0 if pct > 1.0 else pct     # 드라이버에 따라 0~100 으로 오는 경우 대비
        elif msg.voltage > 0.0:
            # 전압-잔량은 실제로는 비선형(방전 곡선)이라 대략값. 데모의 '배터리 낮음' 표시 정도로만 쓴다
            self.battery = (msg.voltage - self.batt_empty_v) / (self.batt_full_v - self.batt_empty_v)

    def _on_scan(self, msg):
        self._scan = msg

    def _on_cmd_vel(self, msg):
        # NAV2(velocity_smoother) 와 이 노드가 내는 명령 모두. 관찰 중 방향 유지(≤0.06rad/s)는 기준 아래라 안 셈
        self.stall.on_cmd(msg.linear.x, msg.angular.z, time.monotonic())

    def _on_odom(self, msg):
        t = msg.twist.twist
        # 차동 구동이라 옆(linear.y)으로는 못 움직인다. Gazebo 오도메트리는 y 에 미끄럼 값이 남아 제외
        self.robot_moving = abs(t.linear.x) > self.still_lin or abs(t.angular.z) > self.still_ang
        self._odom_twist = (t.linear.x, t.angular.z)
        self._odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self._odom_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _note_view(self, f):
        """관찰을 시작한 방향(사람 → 로봇)을 기록. 다시 보기 후보에서 이미 본 방향을 빼는 데 씀."""
        pose = self.nav.pose()
        if f.position is not None and pose is not None:
            f.view_dirs.append(math.atan2(pose[1] - f.position[1], pose[0] - f.position[0]))

    def _face_person(self, f, pose):
        """관찰 중 사람 추정 위치 쪽으로 방향 유지 (카메라 정면에 사람).
        12/12 Gazebo: 정지 명령 뒤에도 로봇이 0.05~0.07rad/s 로 돌아 사람이 화면 밖으로 밀려나 '놓침' →
        누움 확정까지 잡은 시점을 잃음. 실물에서도 사람이 화면 가장자리에서 잘리지 않게 하는 효과.
        보정 회전은 face_max_w(< still_ang) 로 제한해 관찰을 끊지 않는다(비전이 회전 보정)."""
        self._face_point(f.position, pose)

    def _face_point(self, pos, pose):
        if pos is None or pose is None or self.nav.state == 'moving' or time.monotonic() < self._zero_until:
            return
        e = math.atan2(pos[1] - pose[1], pos[0] - pose[0]) - pose[2]
        e = math.atan2(math.sin(e), math.cos(e))
        t = Twist()
        if abs(e) > self.face_deadband:
            t.angular.z = max(-self.face_max_w, min(self.face_max_w, self.face_gain * e))
        self.cmd_pub.publish(t)

    def _hold_still(self, sec=1.0):
        """이동 취소 직후 0 속도를 잠깐 보내 확실히 세운다 (NAV2 목표가 없을 때만 부름)."""
        self._zero_until = time.monotonic() + sec

    def _on_camera(self, msg):
        self._camera_last = time.monotonic()
        if self._camera_K is None and isinstance(msg, CameraInfo) and len(msg.k) == 9 and msg.k[0] > 0.0:
            self._camera_K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _set_dock_camera(self, active):
        """HOME 진입(align·entering) 구간에만 카메라 토픽을 구독하고, 정차·이탈 시 즉시 해제한다."""
        if not self.dock_aruco_enabled or self.aruco is None:
            return
        if active:
            if self._dock_cam_sub is None:
                typ = CompressedImage if self.stream_msg_type == 'compressed' else Image
                self._dock_cam_sub = self.create_subscription(
                    typ, self.stream_topic, self._on_dock_image, qos_profile_sensor_data)
        else:
            if self._dock_cam_sub is not None:
                self.destroy_subscription(self._dock_cam_sub)
                self._dock_cam_sub = None
            self._aruco_obs = None

    def _on_dock_image(self, msg):
        now = time.monotonic()
        if now - self._aruco_infer_mono < 0.15:   # 최대 약 6~7Hz 로 제한 (0.04m/s 저속 진입에 충분)
            return
        self._aruco_infer_mono = now
        try:
            if isinstance(msg, CompressedImage):
                gray = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
            else:
                if msg.encoding == 'mono8':
                    gray = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
                elif msg.encoding in ('rgb8', 'bgr8'):
                    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
                    a = a.reshape(msg.height, msg.width, 3)
                    code = cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY
                    gray = cv2.cvtColor(a, code)
                else:
                    return
        except Exception:
            return
        obs = self.aruco.detect(gray, camera_matrix=self._camera_K)
        if obs is not None:
            self._aruco_obs = obs
            self._aruco_mono = now

    def _fresh_aruco(self, now):
        if self._aruco_obs is None or now - self._aruco_mono > self.dock_aruco_stale_sec:
            return None
        return self._aruco_obs

    # ------------------------------------------------------------------ VLM 보조 판단 (애매한 경우에만)
    def _on_vlm_frame(self, msg):
        self._vlm_frame = (msg, time.monotonic())

    @staticmethod
    def _decode_bgr(msg):
        if isinstance(msg, CompressedImage):
            return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if msg.encoding in ('rgb8', 'bgr8'):
            a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            a = a.reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()
        return None

    def _vlm_ask(self, f, reason, o):
        """별도 스레드로 한 번 묻는다 (정책 tick 을 막지 않음). 물었으면 True."""
        if not self.vlm_enabled or f.vlm_pending_since is not None:
            return False
        view = f.repositions
        if view in f.vlm_asked or f.vlm_calls >= self.vlm_max_calls:
            return False
        fr = self._vlm_frame
        if fr is None or time.monotonic() - fr[1] > self.vlm_frame_stale:
            self.get_logger().info(f'[VLM] {reason}: 최근 카메라 프레임 없음 → 묻지 않음', throttle_duration_sec=10.0)
            return False
        o = o or {}
        box = o.get('box') if o.get('detected') else o.get('frame_box')
        size = o.get('image_size')
        f.vlm_asked.add(view)
        f.vlm_calls += 1
        f.vlm_pending_since = time.monotonic()

        def work(msg=fr[0]):
            try:
                img = self._decode_bgr(msg)
                ans = self.vlm.ask(img, box=box, image_size=size)
                err = self.vlm.last_error
                if self.vlm_save_dir and img is not None:
                    os.makedirs(self.vlm_save_dir, exist_ok=True)
                    name = f'{time.strftime("%H%M%S")}_{ans.person if ans else "fail"}_view{view}.jpg'
                    cv2.imwrite(os.path.join(self.vlm_save_dir, name), img)
            except Exception as e:  # noqa: BLE001
                ans, err = None, f'{type(e).__name__}: {e}'
            with self._vlm_lock:
                self._vlm_result = (f, view, reason, ans, err)

        threading.Thread(target=work, daemon=True).start()
        return True

    def _vlm_collect(self):
        """스레드가 넣은 답을 지금 Finding 에 반영 (다른 후보의 늦은 답은 버림)."""
        with self._vlm_lock:
            r, self._vlm_result = self._vlm_result, None
        if r is None:
            return
        f, view, reason, ans, err = r
        f.vlm_pending_since = None
        if ans is None:
            self.get_logger().info(f'[VLM] {reason} → 실패 ({err}) → 규칙 결과 사용')
            if view == 0:
                f.vlm_failed = True
            return
        stale = '' if f is self.finding else ' (지난 후보, 버림)'
        self.get_logger().info(f'[VLM] {reason} → {ans.short()} (지연 {ans.latency:.1f}s, 시점 {view}){stale}')
        if f is self.finding:
            f.add_vlm(ans.as_dict(), view=view)

    def _vlm_ask_after_approach(self, f, approached):
        """후보 멈춤(CAND_TRIGGER)이 멀어서 다가갔으면, 관찰을 시작할 때 바로 묻는다 (못 물으면 곧 지나감)."""
        if approached and f.trigger == CAND_TRIGGER and self.vlm_enabled and 0 not in f.vlm_asked:
            if not self._vlm_ask(f, CAND_TRIGGER, self._fresh_obs()):
                f.vlm_failed = True

    def _vlm_hold(self, f, d, o):
        """다시 보기·마지막 판단 직전이면 VLM 답을 기다리며 이 자리에 머문다 (최대 timeout + 1초).
        신고(report_emergency)는 절대 기다리지 않는다."""
        if not self.vlm_enabled:
            return False
        if not ((d.skill == 'reposition' and d.reason in VLM_REASONS) or
                (d.skill == 'dismiss' and d.reason in FINAL_CALL_WHY)):
            return False
        if f.vlm_pending_since is not None:
            if time.monotonic() - f.vlm_pending_since < self.vlm_timeout + 1.0:
                return True
            f.vlm_pending_since = None         # 스레드가 응답을 안 줌 → 규칙대로
            return False
        return self._vlm_ask(f, d.reason, o)

    def _on_person(self, msg):
        try:
            self.person_obs = json.loads(msg.data)
            self._person_mono = time.monotonic()
            self._note_capture_meta(self.person_obs)
        except ValueError:
            self.get_logger().warning('person_observation JSON 해석 실패', throttle_duration_sec=10.0)

    def _on_costmap(self, msg):
        self._costmap = msg

    def _cost(self, x, y):
        """map 좌표 → costmap 값 (0~100, 모르면 None)."""
        m = self._costmap
        if m is None:
            return None
        info = m.info
        i = int((x - info.origin.position.x) / info.resolution)
        j = int((y - info.origin.position.y) / info.resolution)
        if not (0 <= i < info.width and 0 <= j < info.height):
            return None
        return m.data[j * info.width + i]

    @staticmethod
    def _stamp_key(t):
        return round(float(t), 3)

    def _on_capture(self, msg):
        """비전 노드의 사진 후보 (사람 확정 검출 프레임 JPEG). 같은 영상 시각의 관찰(검출 정보)과 짝을 맞춘다."""
        k = self._stamp_key(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self._cap_imgs[k] = bytes(msg.data)
        self._pair_capture(k)

    def _note_capture_meta(self, o):
        if o.get('image_stamp') is None or (o.get('frame_conf') or 0.0) <= 0.0:
            return
        k = self._stamp_key(o['image_stamp'])
        self._cap_meta[k] = {'conf': o.get('frame_conf'), 'bbox': o.get('frame_box'),
                             'face_ok': bool(o.get('frame_face_ok')), 'image_size': o.get('image_size')}
        self._pair_capture(k)

    def _pair_capture(self, k):
        if k in self._cap_imgs and k in self._cap_meta:
            m = self._cap_meta.pop(k)
            self._cap_latest = dict(m, jpeg=self._cap_imgs.pop(k), stamp=k, detected=True, mono=time.monotonic())
        for d in (self._cap_imgs, self._cap_meta):        # 짝 못 찾은 오래된 것 정리
            while len(d) > 20:
                d.pop(next(iter(d)))

    def _capture_frame(self, max_age=1.0):
        c = self._cap_latest
        if c is None or time.monotonic() - c['mono'] > max_age:
            return None
        return c

    def _on_stream_image(self, msg):
        if isinstance(msg, CompressedImage):
            self.streamer.feed(msg.data, 'mjpeg')
        else:
            fmt = {'rgb8': 'rgb24', 'bgr8': 'bgr24'}.get(msg.encoding)
            if fmt is None:
                self.get_logger().warning(f'[영상] 지원 안 하는 encoding {msg.encoding}', throttle_duration_sec=10.0)
                return
            self.streamer.feed(msg.data, fmt, msg.width, msg.height)

    def _fresh_obs(self):
        o = self.person_obs
        if o is None or time.monotonic() - self._person_mono > self.person_stale_sec:
            return None
        return o

    def _ground(self, o, pose):
        """관찰의 사람 박스 → (surface, zone, (x, y), 박스 아래 잘림) 또는 None(박스 없음). 바닥 투영 (geometry.py)."""
        box = o.get('box') if o.get('detected') else o.get('frame_box')
        pose = self.nav.pose_at(o.get('image_stamp')) or pose   # 영상이 찍힌 순간의 로봇 위치
        if box is None or pose is None:
            return None
        pos, surface = self.proj.person_ground(box, o.get('image_size'), pose)
        zone = self.rooms.in_lying_zone(pos[0], pos[1], margin=self.zone_margin) if pos else None
        size = o.get('image_size') or [0, 0]
        cut = box[3] >= size[1] - 2
        if pos and zone is None and not cut:
            hit = self.rooms.bed_in_sight(pose[:2], pos)
            if hit is not None:                      # 낮은 침대 위: 바닥이 아니라 침대에 누움 (수면)
                (zone, pos), surface = hit, 'furniture'
        return surface, zone, pos, cut

    def _person(self):
        """heartbeat person 필드. 비전 노드가 없거나 관찰이 오래됐으면 관찰 불가(detected=null).
        person.room: 사람 박스 아래점을 바닥에 투영한 위치의 방. 투영이 안 되면(가구 위 등) 로봇이 있는 방.
        12/15 서버 회신 (interface_memo I절):
          - HOME 정차 중에는 카메라가 벽을 보므로 관찰 불가(detected=null, unavailable)
          - 응급 중 그 사고의 person_found 를 보내기 전에는 detected=true 를 false 로 낮춘다
            (관제의 사고 상세 '사람 없음'과 로봇 카드 '누워 있음'이 어긋나지 않게. 발견은 이벤트가 정본)"""
        if self.docked:
            return person_unavailable()
        o = self._fresh_obs()
        if o is None:
            return person_unavailable()
        if (self.mode == 'emergency' and o.get('detected')
                and self._person_found_eid != self.event_id):
            return {'detected': False, 'confidence': None, 'room': None, 'posture': 'unknown',
                    'activity': 'unknown', 'observation_quality': o.get('observation_quality', 'unavailable'),
                    'observed_at': o.get('observed_at')}
        pose = self.nav.pose()
        room = None
        if o.get('detected'):
            gr = self._ground(o, pose)
            if gr and gr[2]:
                room = self.rooms.room_of(*gr[2])
            if room is None and pose:
                room = self.rooms.room_of(pose[0], pose[1])
        return {'detected': o.get('detected'),
                'confidence': o.get('confidence'),
                'room': room,
                'posture': o.get('posture', 'unknown'),
                'activity': o.get('activity', 'unknown'),
                'observation_quality': o.get('observation_quality', 'unavailable'),
                'observed_at': o.get('observed_at')}

    def _log_level(self, level, msg):
        # rclpy: 같은 코드 줄에서 로그 수준을 바꾸면 ValueError → 줄을 나눔 (Step 2 에서 겪은 문제)
        if level == 'warn':
            self.get_logger().warning(msg)
        else:
            self.get_logger().info(msg)

    # ------------------------------------------------------------------ 주기 작업
    def _tick(self):
        nav_ok = self.nav._client.server_is_ready()
        now = time.monotonic()
        if self._recovery is not None:                       # 끼임 복구 동작 중이면 그것만
            self._recovery_tick(now)
            self._poll_commands()
            return
        if self._resume_plan and nav_ok and self.nav.pose() is not None:
            plan, self._resume_plan = self._resume_plan, None
            self._resume_incident(*plan)
        if self.mode in ('idle', 'error') and self._autostart and nav_ok and self.nav.pose() is not None:
            if self.error_reason in ('stuck', 'nav_failed_repeatedly'):
                if now >= self._error_retry_at:
                    self.get_logger().info(f'[끼임] error({self.error_reason}) 재시도: 복구 동작 후 순찰')
                    self.stuck_count = self.stuck_max - 1      # 한 번 더 끼면 바로 error
                    self.patrol.stats['consecutive_failures'] = 0
                    self._start_recovery(resume=self._resume_patrol_after_error)
            elif self._med_active():
                self.mode, self.error_reason = 'idle', None
            elif self.idle_behavior == 'dock':
                self.mode, self.error_reason = 'idle', None
                self._go_dock(now)
            else:
                self.mode, self.error_reason = 'patrol', None
                self.patrol.resume()
        if self.mode == 'patrol' and not nav_ok:
            self.get_logger().error('NAV2 액션 서버 없음 → mode=error, 순찰 중단')
            self.patrol.stop()
            self.mode, self.error_reason = 'error', 'nav2_unavailable'
        if self.mode == 'patrol':
            self._stuck_watch(now)
        if self._recovery is not None:
            self._poll_commands()
            return
        docking = self._dock_tick(now)                       # 독 진입·이탈로 직접 몰고 있으면 순찰·응급 흐름은 쉰다
        if not docking and now < self._zero_until and self.nav.state != 'moving':
            self.cmd_pub.publish(Twist())
        if docking:
            pass
        elif self.mode == 'patrol':
            if self.sub == 'patrolling':
                self.patrol.tick()
            if self.path_b:
                self._path_b()
        elif self.mode == 'emergency':
            self._emergency_tick()
        elif self._med_active():
            self._med_tick(now)
        self._publish_person_obstacle()
        self._update_lights()
        self._poll_commands()

    def _update_lights(self):
        em = self.mode == 'emergency'
        changes = self.lights.update(
            emergency=em, source=self.incident.source if (em and self.incident) else None, sending=em and self._streaming,
            night=is_night(datetime.now(self.tz).hour, *self.night_hours),
            dark=bool((self._fresh_obs() or {}).get('too_dark')))
        for which, on in changes:
            (self.light_pub if which == 'light' else self.rec_led_pub).publish(Bool(data=on))
            name = '조명' if which == 'light' else '촬영 LED'
            self.get_logger().info(f'[{name}] {"켬" if on else "끔"}'
                                   + (f' (응급 {self.event_id})' if em else ''))

    def _publish_person_obstacle(self):
        """관찰·다시 보기·응급 중엔 사람 추정 위치 둘레를 점구름으로 계속 보낸다 (costmap 이 매 갱신 다시 표시).
        대상이 없어지면 빈 점구름을 한 번 보낸다 — NAV2 관측 버퍼는 마지막 점구름을 계속 쓰기 때문."""
        if self.mode == 'emergency':
            c = self._last_target
        elif self.finding is not None and self.finding.phase != 'patrol':
            c = self.finding.position
        else:
            c = None
        if c is None and self._obst_sent is None:
            return
        c = None if c is None else (float(c[0]), float(c[1]))
        pts = disc_points(c, self.obst_radius) if c is not None else []
        hdr = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        self.obst_pub.publish(point_cloud2.create_cloud_xyz32(hdr, pts))
        if c is None:
            self.get_logger().info('[가상 장애물] 사람 표시 지움')
        elif self._obst_sent is None:
            self.get_logger().info(f'[가상 장애물] 사람 {self._fmt(c)} 둘레 {self.obst_radius:.2f}m 표시')
        self._obst_sent = c

    def _poll_commands(self):
        for seq, code, data in self.sender.poll():
            if code == 200 and data is not None:
                self.cmds.on_response(data)

    # ------------------------------------------------------------------ 끼임
    def _stuck_watch(self, now):
        """순찰·다시 보기 이동 중 끼임 감시. 응급 중(경로 A 접근)은 Step 6 에서 nav_failed 와 함께 다룬다."""
        if self.patrol.stats['arrived'] != self._arrived_seen:      # 순찰 지점 도착 = 잘 움직이고 있음
            self._arrived_seen = self.patrol.stats['arrived']
            self.stuck_count = 0
        v, w = self._odom_twist
        if self.stall.update(v, w, now):
            self.stuck_count += 1
            self.get_logger().warning(f'[끼임] 명령은 있는데 {self.stall.stall_sec:.0f}초 동안 안 움직임 '
                                      f'({self.stuck_count}/{self.stuck_max}회째) nav={self.nav.state}')
            if self.stuck_count >= self.stuck_max:
                self._enter_stuck_error('stuck')
            else:
                self._start_recovery(resume=self._resume_after_recovery())
        elif self.patrol.stats['consecutive_failures'] >= self.stuck_max:
            # 바퀴가 헛돌아 오도메트리로는 못 잡는 끼임·막힌 길 → 순찰 지점에 연속으로 못 감
            self.get_logger().warning(f'[끼임] 순찰 지점 연속 {self.stuck_max}회 실패')
            self._enter_stuck_error('nav_failed_repeatedly')

    def _enter_stuck_error(self, reason):
        self.get_logger().error(f'[끼임] mode=error ({reason}) → 순찰 멈춤, {self.stuck_retry_sec:.0f}초 뒤 재시도')
        self.patrol.stop()
        self.nav.cancel()
        self.finding, self.sub = None, 'patrolling'
        self.mode, self.error_reason = 'error', reason
        self._error_retry_at = time.monotonic() + self.stuck_retry_sec
        self.cmd_pub.publish(Twist())

    def _resume_after_recovery(self):
        """복구 뒤 하던 일로: 순찰이면 같은 지점부터, 다시 보기 중이면 다음 후보로."""
        if self.sub == 'repositioning' and self.finding is not None:
            f = self.finding
            return lambda: self._next_reposition_goal(f, time.monotonic())
        return self.patrol.resume

    def _resume_patrol_after_error(self):
        if self.idle_behavior == 'dock':                     # 독 대기 운영이면 순찰 대신 독으로 (다음 tick 의 _go_dock)
            self.mode, self.error_reason = 'idle', None
            return
        self.mode, self.error_reason = 'patrol', None
        self.patrol.resume()

    # ------------------------------------------------------------------ 독 대기 (12/14 컨셉)
    @property
    def docked(self):
        return self.dock_phase == 'docked'

    def _go_dock(self, now):
        """mode=idle(독 대기 운영)일 때 매 tick: 독에 없으면 독 앞 목표점으로 출발."""
        if self.dock_phase not in (None, 'failed') or (self.dock_phase == 'failed' and now < self._dock_retry_at):
            return
        x, y, yaw = self.rooms.dock_front
        pose = self.nav.pose()
        if pose is not None:
            # HOME 벽 앞에서 켜짐·재시작: 벽 쪽으로 진입해 있고 옆 오차도 작으면 정차로 보거나 후진부터
            along = (pose[0] - x) * math.cos(yaw) + (pose[1] - y) * math.sin(yaw)
            lat0 = abs(lateral_offset(pose[0], pose[1], x, y, yaw))
            if along >= self.dock.cfg.min_forward and lat0 <= 0.25:
                f = self._front()
                if f is not None and f <= self.dock.cfg.stop_dist + self.dock.cfg.stall_ok_margin:
                    self.dock_phase = 'docked'
                    self.get_logger().warning(f'[독] 시작 위치가 HOME 정차 자리 (정면 {f:.3f}m) → docked')
                else:
                    self.get_logger().warning(f'[독] 시작 위치가 HOME 벽 근처 (앞으로 {along:.2f}m) → 후진 이탈부터')
                    self._leave_dock(now)
                return
        self.get_logger().info(f'[독] 독 앞 ({x:.2f}, {y:.2f}) 으로 이동')
        self.dock_phase = 'to_front'
        self.nav.go_to((x, y), yaw=yaw)

    def _dock_fail(self, now, why):
        self._set_dock_camera(False)
        self.get_logger().warning(f'[독] 실패: {why} → {self.dock_retry_sec:.0f}초 뒤 다시')
        self.dock_phase, self._dock_retry_at = 'failed', now + self.dock_retry_sec

    def _front(self):
        sc = self._scan
        if sc is None:
            return None
        return front_min(sc.ranges, sc.angle_min, sc.angle_increment, self.dock.cfg.front_sector_deg)

    def _wall_angle(self, sector_deg=None):
        """정면 평평한 벽의 수직 방향 오차(rad). 스캔이 없거나 평평한 벽이 아니면 None."""
        sc = self._scan
        if sc is None:
            return None
        return front_wall_angle(
            sc.ranges, sc.angle_min, sc.angle_increment,
            sector_deg=sector_deg or self.dock_wall_sector_deg, min_range=max(0.08, float(sc.range_min)),
        )

    def _sides(self):
        """(왼쪽, 오른쪽) 라이다 최소 거리 (dock_side_deg 범위). 스캔 없으면 (None, None)."""
        sc = self._scan
        if sc is None:
            return None, None
        a, b = self.dock_side_deg
        rm = float(sc.range_min)
        return (sector_min(sc.ranges, sc.angle_min, sc.angle_increment, a, b, rm),
                sector_min(sc.ranges, sc.angle_min, sc.angle_increment, -b, -a, rm))

    def _dock_tick(self, now):
        """독 단계 진행. 이 노드가 cmd_vel 을 직접 내는 단계(align·entering·leaving)면 True."""
        ph = self.dock_phase
        if ph == 'docked':
            # 정차 뒤 사람이 밀거나 들어 옮기면 docked=true 가 남아 빈 자리에 약을 적재할 수 있다 → 정면 거리로 감시
            f = self._front()
            if f is not None and f > self.dock.cfg.stop_dist + self.dock.cfg.stall_ok_margin + self.dock_left_margin:
                self._dock_far_since = self._dock_far_since or now
                if now - self._dock_far_since >= 2.0:
                    self.get_logger().warning(f'[독] 정차 중 정면 {f:.2f}m → 독에서 벗어남 (docked 해제, 다시 들어감)')
                    self.dock_phase, self._dock_far_since = None, None
                    self.dock_hold.reset()
            else:
                self._dock_far_since = None
            # 정차 중 방향 유지: 앞범퍼가 벽에서 약 5cm 라 15° 만 돌아도 앞 모서리가 벽에 닿을 만큼 가까워진다
            # (시뮬 로봇은 정지 명령 뒤에도 천천히 돎, 실물은 사람이 건드린 경우). 라이다 벽 각도만 쓰고 카메라는 쓰지 않는다.
            # 수직 쪽으로 되돌리는 회전은 모서리를 벽에서 멀어지게 하는 방향이라 안전하다
            w_err = self._wall_angle(self.dock_hold_sector_deg)
            turn, e, ev = self.dock_hold.update(now, w_err, self._odom_yaw)
            if turn:
                t = Twist()
                t.angular.z = align_w(e, self.dock_align_gain, self.dock_align_max_w, self.dock_align_min_w)
                self.cmd_pub.publish(t)
                if ev == 'start':
                    self.get_logger().info(f'[독] 정차 중 벽 수직 오차 {w_err:+.3f}rad → 제자리 보정')
            elif ev == 'stop':
                self.cmd_pub.publish(Twist())
            return False
        if ph == 'to_front':
            pose = self.nav.pose() if self.dock_handoff_dist > 0 and self.nav.state == 'moving' else None
            near = pose is not None and math.hypot(pose[0] - self.rooms.dock_front[0],
                                                   pose[1] - self.rooms.dock_front[1]) <= self.dock_handoff_dist
            if near:
                # NAV2 는 도착 자리에서 방향을 맞추느라 좌우로 오감 (12/21 실물 약 15초). 방향은 align 이 마커로 다시 맞춘다
                self.nav.cancel()
                self.cmd_pub.publish(Twist())
                self.get_logger().info(f'[독] 독 앞 {self.dock_handoff_dist:.2f}m 안 → 방향 맞추기를 독 정렬로 넘김')
            if near or self.nav.state == 'arrived':
                self._aruco_obs = None
                self._set_dock_camera(True)
                self.dock_phase, self._dock_t0 = 'align', now
            elif self.nav.state in ('failed', 'idle'):
                self._dock_fail(now, f'독 앞까지 못 감 (nav={self.nav.state})')
            return False
        if ph == 'align':
            self._set_dock_camera(True)
            pose = self.nav.pose()
            map_err = None if pose is None else wrap(self.rooms.dock_front[2] - pose[2])
            ar = self._fresh_aruco(now)
            # ArUco 마커가 보이면 몸통 중심을 마커로 바로 향하게 맞추고, 아직 안 보이면 벽 방향(dock_front yaw)으로 먼저 돌린다
            if ar is not None:
                err = ar.bearing_rad
                src = f'aruco(d={ar.forward_m:.2f}m, left={ar.left_m:+.3f}m)'
            else:
                err = map_err
                src = 'map'
            t = Twist()
            elapsed = now - self._dock_t0
            timed_out = elapsed >= self.dock_align_timeout
            # 마커 탐색을 위해 카메라 첫 프레임이 들어올 최소 0.4초는 기다림
            waiting_first_aruco = (self.dock_aruco_enabled and ar is None and elapsed < 0.5)
            if not timed_out and (waiting_first_aruco or err is None or abs(err) > self.dock_align_tol):
                if err is not None and abs(err) > self.dock_align_tol:
                    t.angular.z = align_w(err, self.dock_align_gain, self.dock_align_max_w, self.dock_align_min_w)
                self.cmd_pub.publish(t)
                return True
            self.cmd_pub.publish(t)
            if err is None or abs(err) > self.dock_align_max_err:
                self._dock_fail(now, f'yaw 맞춤 못 함 ({src}, 오차 {err})')
                return True
            wall_err = self._wall_angle()
            if wall_err is not None and (map_err is None or abs(wrap(wall_err - map_err)) < 0.6):
                dock_yaw = wrap(self._odom_yaw + wall_err)
            elif map_err is not None:
                dock_yaw = wrap(self._odom_yaw + map_err)
            else:
                dock_yaw = wrap(self._odom_yaw + (ar.normal_yaw_rad if ar is not None else err))
            self.get_logger().info(f'[독] 정렬 끝 ({src}, 오차 {err:+.3f}rad, 벽각 '
                                   f'{"없음" if wall_err is None else f"{wall_err:+.3f}rad"}) → 저속 진입')
            self.dock.start_dock(now)
            self.dock_phase, self._dock_yaw, self._dock_center = 'entering', dock_yaw, False
            self._has_dock_yaw = True
            self._aruco_seen = ar is not None
            self._aruco_last_lat = None
            return True
        if ph in ('entering', 'leaving'):
            v, w = self.dock.step(now, self._front(), self._odom_twist[0], self._odom_xy)
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            if v != 0.0:                     # DockController 는 직진 속도만 내고, ArUco·벽 수직 조향은 노드가 맡는다
                t.angular.z = self._dock_steer(v)
            self.cmd_pub.publish(t)
            if not self.dock.done:
                return True
            if ph == 'entering':
                self._set_dock_camera(False)
                if self.dock.state == 'docked':
                    self.dock_phase = 'docked'
                    self.dock_hold.reset()
                    f = self._front()
                    w_err = self._wall_angle(self.dock_hold_sector_deg)
                    lat_note = '' if self._aruco_last_lat is None else f', 마커편차 {self._aruco_last_lat * 100:+.1f}cm'
                    self.get_logger().warning(
                        f'[독] HOME 정차 (docked, ArUco={"O" if self._aruco_seen else "X"}{lat_note}, '
                        f'재시도 {self.dock.retries}회, 정면 {"없음" if f is None else f"{f:.3f}m"}, '
                        f'벽 수직 오차 {"없음" if w_err is None else f"{w_err:+.3f}rad"})')
                else:
                    self.get_logger().warning(f'[독] 진입 실패 ({self.dock.reason}) → 후진 이탈')
                    self._leave_dock(now, after=lambda why=self.dock.reason: self._dock_fail(time.monotonic(),
                                                                                              f'진입 {why}'))
                return True
            ok = self.dock.state == 'undocked'
            if not ok and not self._undock_retry:
                self._undock_retry = True                    # 한 번 더 후진 (독 안에 남으면 NAV2 가 출발을 못 함)
                self.get_logger().warning(f'[독] 이탈 실패 ({self.dock.reason}) → 한 번 더 후진')
                self.dock.start_undock(now)
                return True
            self._undock_retry = False
            after, self._dock_after_leave = self._dock_after_leave, None
            if ok:
                self.get_logger().info('[독] 이탈 끝')
            else:
                self.get_logger().warning(f'[독] 이탈 2번 실패 ({self.dock.reason}) → 그대로 진행 (NAV2 가 막히면 그쪽 실패로 보고됨)')
            self.dock_phase = None
            if after is not None:
                after()
            elif not ok:                                     # 독 대기 운영이면 재시도 간격을 두고 다시 (바로 반복하지 않게)
                self._dock_fail(now, f'이탈 {self.dock.reason}')
            return False
        return False

    def _dock_steer(self, v):
        """직진 중 회전 명령.
        - 진입(v > 0): 정면 라이다로 평평한 벽의 수직 축(_dock_yaw)을 실시간 보정하고,
          ArUco 마커가 보이면(≥ dock_aruco_min_dist) 마커 수직 중심선 대비 옆 오차(lat)를 0 으로 수렴시킨다.
          초근접 구간(< dock_aruco_min_dist)에서는 맞춰 놓은 수직 축 그대로 직진해 정면 라이다 거리에서 멈춘다.
          (ArUco 미사용·미검출 시에는 기존 라이다 좌우 벽 / 맵 중심선 폴백)
        - 이탈(v < 0): 진입 때 맞춘 수직 축 오도메트리 방향을 그대로 유지해 직선 후진한다.
        """
        lat = 0.0
        if v > 0:
            wall_err = self._wall_angle()
            if wall_err is not None and abs(wrap(self._odom_yaw + wall_err - self._dock_yaw)) < 0.45:
                self._dock_yaw = wrap(self._odom_yaw + wall_err)
            heading_err = wrap(self._dock_yaw - self._odom_yaw)
            ar = self._fresh_aruco(time.monotonic())
            if ar is not None and ar.forward_m >= self.dock_aruco_min_dist:
                lat = marker_lateral_offset(ar.forward_m, ar.left_m, heading_err)
                self._aruco_seen = True
                self._aruco_last_lat = lat
            elif self._aruco_seen:
                lat = 0.0                                        # 초근접 마무리: 이미 맞춘 중심선·벽 수직 축으로 직진
            else:
                dl, dr = self._sides()
                if dl is not None and dr is not None and max(dl, dr) < self.dock_center_zone:
                    self._dock_center = True
                if self._dock_center:
                    if dl is not None and dr is not None:
                        lat = (dr - dl) / 2.0
                else:
                    pose = self.nav.pose()
                    if pose is not None:
                        lat = lateral_offset(pose[0], pose[1], *self.rooms.dock_front)
            return steer_w(lat, heading_err, self.dock_line_gain, self.dock_line_max_turn,
                           self.dock_heading_gain, self.dock_heading_max_w)
        return steer_w(0.0, self._dock_yaw - self._odom_yaw, self.dock_line_gain, self.dock_line_max_turn,
                       self.dock_heading_gain, self.dock_heading_max_w)

    def _leave_dock(self, now, after=None):
        """HOME 벽 앞에서 직선 후진 이탈. 끝나면 after()."""
        self._set_dock_camera(False)
        self.dock.start_undock(now)
        self.dock_phase, self._dock_after_leave = 'leaving', after
        if not self._has_dock_yaw:
            self._dock_yaw = self._odom_yaw

    def _leave_dock_for_task(self):
        """출동 명령: HOME 으로 가던 중이면 그만두고, 벽 앞에 있으면 후진 이탈부터 (그동안 응급 흐름은 쉼)."""
        ph = self.dock_phase
        self._set_dock_camera(False)
        if ph == 'to_front':
            self.nav.cancel()
            self.dock_phase = None
        elif ph == 'align':
            self.cmd_pub.publish(Twist())
            self.dock_phase = None
        elif ph in ('entering', 'docked'):
            self.get_logger().info(f'[독] 출동 → 후진 이탈 ({ph})')
            self._leave_dock(time.monotonic())
        elif ph == 'leaving':
            self._dock_after_leave = None                    # 진입 실패로 나오던 중 → 재시도 대기 대신 출동
        elif ph == 'failed':
            self.dock_phase = None

    # ------------------------------------------------------------------ 복약 배달 (interface G절)
    def _med_active(self):
        return self.med is not None and not self.med.done

    def _on_med_undocked(self, med):
        if med is not self.med or med.done:
            return
        med.on_undocked()
        self.get_logger().info(f'[복약 {med.command_id}] 독 이탈 끝 → 할머니 자리 {self._fmt(med.target)} 접근')

    def _abort_medication(self, reason='emergency'):
        if self.med is None:
            return
        was_active = not self.med.done
        prev = self.med.state
        acts = self.med.abort(reason)
        if self._med_spinning or any(a[0] == 'stop' for a in acts):
            self._med_spinning = False
            self.cmd_pub.publish(Twist())
        if was_active:
            self.get_logger().warning(f'[복약 {self.med.command_id}] 중단 ({reason}) → state={self.med.state} '
                                      f'(이전 {prev})')

    def _med_tick(self, now):
        if not self._med_active():
            return
        pose = self.nav.pose()
        o = self._fresh_obs()
        before = (self.med.phase, self.med.state)
        acts = self.med.step(now, nav_state=self.nav.state, obs=o, pose=pose, pick=self._pick)
        if (self.med.phase, self.med.state) != before:
            self.get_logger().info(f'[복약 {self.med.command_id}] {before[0]}/{before[1]} → '
                                   f'{self.med.phase}/{self.med.state}')
        self._run_med_actions(acts)
        if self._med_active() and not self.med.spun and self.med.phase in ('looking', 'waiting') and not self._med_spinning:
            self._face_point(self.med.target, pose)          # 정차 중 시뮬 드리프트로 시야가 벗어나는 것 방지

    def _run_med_actions(self, acts):
        cid = self.med.command_id if self.med else '?'
        for a in acts:
            kind = a[0]
            if kind == 'go_to':
                self._med_spinning = False
                self.get_logger().info(f'[복약 {cid}] 이동 ({a[1]:.2f}, {a[2]:.2f})')
                self.nav.go_to((a[1], a[2]), yaw=a[3])
            elif kind == 'spin':
                if not self._med_spinning:
                    self.get_logger().info(f'[복약 {cid}] 정면에 사람 안 보임 → 제자리 360° 탐색')
                self._med_spinning = True
                t = Twist()
                t.angular.z = float(a[1])
                self.cmd_pub.publish(t)
            elif kind == 'stop':
                self._med_spinning = False
                self.cmd_pub.publish(Twist())
                self._hold_still(0.6)
            elif kind == 'say':
                self._med_spinning = False
                self.speech_pub.publish(String(data=a[1]))
                self.get_logger().warning(f'[복약 {cid}] 음성 클립 발행: {a[1]} → state=delivered 확정, '
                                          f'{self.med.cfg.wait_sec:.0f}초 대기')
            elif kind == 'done':
                self._med_spinning = False
                self.get_logger().warning(f'[복약 {cid}] 배달 흐름 종료 (state={self.med.state}'
                                          + (f', reason={self.med.reason}' if self.med.reason else '')
                                          + ') → 독 복귀')

    def _start_recovery(self, resume):
        """이동 취소 → 뒤가 비었으면 후진, 아니면 제자리 회전 (recover_sec) → resume()."""
        self.patrol.stop()
        self.nav.cancel()
        t = Twist()
        sc = self._scan
        rm = rear_min(sc.ranges, sc.angle_min, sc.angle_increment) if sc is not None else None
        if sc is not None and rear_clear(sc.ranges, sc.angle_min, sc.angle_increment):
            t.linear.x = -self.recover_back
            how = f'뒤 {rm:.2f}m 비어 있음 → 후진 {self.recover_back * self.recover_sec * 100:.0f}cm'
        else:
            t.angular.z = self.recover_turn
            how = f'뒤 {"모름" if rm is None else f"{rm:.2f}m"} → 제자리 회전'
        self.get_logger().info(f'[끼임] 복구: {how}')
        self._recovery = {'until': time.monotonic() + self.recover_sec, 'twist': t, 'resume': resume}

    def _recovery_tick(self, now):
        r = self._recovery
        if now < r['until']:
            self.cmd_pub.publish(r['twist'])
            return
        self.cmd_pub.publish(Twist())
        self._recovery = None
        self.stall.reset()
        self.get_logger().info('[끼임] 복구 동작 끝 → 하던 일 계속')
        r['resume']()

    # ------------------------------------------------------------------ 경로 B: 순찰 중 발견
    def _ignore(self, pos, sec, kind='dismiss'):
        self.spots.ignore(pos, sec, time.monotonic(), kind)

    def _path_b(self):
        now = time.monotonic()
        o = self._fresh_obs()
        pose = self.nav.pose()
        if self.sub == 'patrolling':
            if o is None:
                return
            gr = self._ground(o, pose)
            if gr is not None and o.get('detected') and o.get('posture') in ('sitting', 'standing'):
                self.spots.saw_upright(gr[2], now)      # 그 자리에 사람이 앉거나 서 있음 → 다시 누우면 새 낙상
            if gr is not None and self.spots.is_ignored(gr[2], now, lying_sure=bool(o.get('lying_confirmed'))):
                self.get_logger().info(f'[경로 B] 해제·무시한 자리 {self._fmt(gr[2])} → 신고 안 함 '
                                       f'(ignore_after_end_sec={self.ignore_after_end_sec:.0f}s)',
                                       throttle_duration_sec=15.0)
                return
            if gr is not None and gr[2] is not None and self.rooms.room_of(gr[2][0], gr[2][1]) is None:
                # 바닥 투영이 방 밖(벽 너머)으로 나옴 = 오검출이거나 투영이 틀림 (12/12: (−0.82, 2.39) 로 17초 헛관찰)
                self.get_logger().info(f'[경로 B] 사람 추정 위치 {self._fmt(gr[2])} 가 방 밖 → 무시',
                                       throttle_duration_sec=5.0)
                return
            f = Finding(self.pcfg)
            f.update(o, now, gr)
            if f.position is not None and pose is not None:
                f.distance = math.hypot(f.position[0] - pose[0], f.position[1] - pose[1])
            d = decide(f.summary(now), self.pcfg)
            # 멈춘 이유 (접근은 '_far' 를 뗀 이유). 후보 멈춤을 VLM 답으로 거둘 때 정책이 본다
            f.trigger = d.reason[:-4] if d.reason.endswith('_far') else d.reason
            if d.skill == 'approach':
                ax, ay, yaw = point_toward(f.position, pose[:2], self.observe_dist)
                if self._spot_ok(ax, ay):
                    self._approach_to_observe(f, (ax, ay, yaw), d.reason, o, now)
                    return
                d = type(d)('stop_and_observe', d.reason)       # 접근점이 벽·구역에 걸리면 이 자리에서
            if d.skill == 'stop_and_observe' and pose is not None and f.position is not None:
                # 지금 자리가 벽에 붙은 곳(costmap 팽창 영역)이거나 문 통로(몸이 두 방에 걸침)면 거기 서서 관찰하지 않는다 —
                # 응급 내내 그 자리에 머물러 문틀에 낀 것처럼 보임 (12/13 데모 리허설). 사람 둘레 빈 관찰점으로 옮긴다.
                # 문 통로 한가운데는 양쪽 문틀에서 멀어 costmap 비용이 0 이라 방 걸침을 따로 본다
                c = self._cost(pose[0], pose[1])
                why = (f'좁은 자리(cost {c})' if c is not None and c > self.approach_max_cost
                       else '문 통로' if self._straddles(pose) else None)
                if why:
                    cand = [g for g in self._pick(f.position, self.observe_dist, 3) if self._spot_ok(g[0], g[1])]
                    if cand:
                        self._approach_to_observe(f, cand[0], f'{d.reason}, {why}', o, now)
                        return
            if d.skill == 'stop_and_observe':
                self.patrol.stop()
                self._hold_still()
                self.finding = f
                f.start_observing(now)
                self._note_view(f)
                self.sub = 'observing'
                pos = f.position
                self.get_logger().info(f'[경로 B] {d.reason}: {o.get("frame_posture")} conf={o.get("frame_conf")} '
                                       f'surface={f.surface} 위치={self._fmt(pos)} → 정지·관찰')
                if d.reason in VLM_REASONS:
                    asked = self._vlm_ask(f, d.reason, o)   # 답은 관찰하는 동안 들어옴 (기다리지 않음)
                    if not asked and d.reason == CAND_TRIGGER:
                        f.vlm_failed = True            # 못 물음 → 규칙만일 때처럼 곧 지나감
            return
        f = self.finding
        self._vlm_collect()
        if self.sub == 'repositioning':
            if self.nav.state == ARRIVED:
                approached = f.phase == 'approaching'
                if approached:
                    self.get_logger().info('[경로 B] 접근 도착 → 관찰')
                else:
                    f.repositions += 1
                    self.get_logger().info(f'[경로 B] 다시 보기 지점 도착 ({f.repositions}회째) → 관찰')
                self._hold_still()
                f.start_observing(now)
                self._note_view(f)
                self.sub = 'observing'
                self._vlm_ask_after_approach(f, approached)
            elif self.nav.state == NAV_FAILED or self.nav.state == 'idle':
                self._next_reposition_goal(f, now)
            return
        # observing
        self._face_person(f, pose)
        if self.robot_moving:
            f.restart_settle(now)          # 아직 미끄러지듯 돌고 있음 → 정지 확인될 때까지 판단 보류
            v, w = self._odom_twist
            self.get_logger().info(f'[경로 B] 관찰 중 로봇 움직임 v={v:.3f} w={w:.3f} nav={self.nav.state} → 대기 다시',
                                   throttle_duration_sec=1.0)
        f.update(o or {}, now, self._ground(o, pose) if o else None)
        if o and o.get('others_near'):
            self._others_posture = o.get('others_posture')
        s = f.summary(now)
        d = decide(s, self.pcfg)
        if d.skill == 'keep_observing' and ask_vlm_early(s, self.pcfg):
            self._vlm_ask(f, 'lying_candidate_early', o)      # 못 물었으면(영상 끊김) 다음 tick 에 다시
        if (d.skill, d.reason) != self._last_decision:
            self._last_decision = (d.skill, d.reason)
            self.get_logger().info(f'[정책] {d.skill} ({d.reason}) {self._summary_line(f.summary(now))}')
            if d.reason == 'lying_allowed_zone':
                self.get_logger().info(f'[수면] {f.zone or "가구"} 위에 누움 → 수면으로 보고 신고하지 않음')
        if self._vlm_hold(f, d, o):
            self.get_logger().info(f'[VLM] {d.skill}({d.reason}) 전에 답 기다림', throttle_duration_sec=2.0)
            return
        if d.skill == 'dismiss' and d.reason in UNCERTAIN_DISMISS:
            # 같은 자리에서 판단 못 하고 지나간 게 반복되면 관제에 넘긴다 (12/13 결정 13번)
            spot = f.position or f.first_position
            n = self.spots.note_dismiss(spot, now)
            self.get_logger().info(f'[경로 B] {self._fmt(spot)} 판단 못 함({d.reason}) {n}번째')
            if self.spots.repeated(n):
                self.spots.forget_dismisses(spot)
                d = type(d)('report_emergency', f'repeated_unconfirmed({d.reason}, {n}회)', severity='suspected')
        if d.skill == 'report_emergency':
            s = f.summary(now)
            if s['others_near']:
                # 곁 사람 정보는 합의 전이라 로그에만 (interface_memo F절 7번)
                self.get_logger().warning(f'[경로 B] 누운 사람 곁에 다른 사람 있음 (자세 {self._others_posture})')
            self._start_emergency(
                source='robot_camera', severity=d.severity, target=f.position or f.first_position,
                # 약한 후보만으로 신고(lying_candidate_multi_view)하면 누움 확정이 없으니 posture unknown
                evidence={'posture': 'lying' if s['lying_floor_total'] > 0 or s['lying_confirmed'] else 'unknown',
                          'surface': s['surface'],
                          'activity': ('stationary' if d.severity == 'emergency' else
                                       'moving' if d.reason == 'lying_on_floor_cannot_get_up' else 'unknown'),
                          'voice_response': 'unknown'},
                why=f'{d.reason} still={s["still_sec"]}s')
        elif d.skill == 'dismiss':
            # 처음 본 위치와 마지막 추정 위치 둘 다 (보는 각도마다 추정이 달라 한쪽만 등록하면 바로 다시 걸림)
            self._ignore(f.position, self.ignore_sec)
            if f.first_position is not None and f.first_position != f.position:
                self._ignore(f.first_position, self.ignore_sec)
            self.finding = None
            self.sub = 'patrolling'
            self.patrol.resume()
        elif d.skill == 'reposition':
            if f.position is None or pose is None:
                self.get_logger().info('[경로 B] 사람 위치 추정 불가 → 다시 보기 생략, 순찰 재개')
                self.finding, self.sub = None, 'patrolling'
                self.patrol.resume()
                return
            # 사람 둘레 여러 각도·거리 후보 → 벽·누워도 되는 구역에서 떨어진 곳만 → 각도를 많이 바꾸는 순, 가까운 순
            # (가구·장애물은 여기서 모름 → NAV2 가 실패하면 다음 후보)
            # 이미 본 방향들과 45° 이상 다른 곳만 (12/12: 옆에서 본 뒤 다시 보기가 처음 정면 방향으로 되돌아감)
            # → 본 방향들과 가장 많이 다른 순(90° 이상은 같게), 가까운 순
            goals = []
            seen = f.view_dirs or [math.atan2(pose[1] - f.position[1], pose[0] - f.position[0])]
            for a in self.repo_angles:
                for d in self.repo_dists:
                    gl = side_views(f.position, pose[:2], d, angles=(a,))[0]
                    th = math.atan2(gl[1] - f.position[1], gl[0] - f.position[0])
                    diff = min(abs(math.atan2(math.sin(th - v), math.cos(th - v))) for v in seen)
                    if diff >= math.radians(45) and self._spot_ok(gl[0], gl[1]):
                        goals.append((-round(min(diff, math.pi / 2), 1), math.hypot(gl[0] - pose[0], gl[1] - pose[1]), gl))
            v = f.vlm if f.vlm_view == f.repositions else None
            look = v.get('look_from') if v else 'none'
            # VLM look_from 은 후보 '순서'만 바꾼다 (지점 자체와 안전은 costmap·_spot_ok 가 정함)
            goals.sort(key=lambda t: (look_from_rank(t[2], f.position, pose[:2], look), t[0], t[1]))
            if look in ('left', 'right', 'closer'):
                self.get_logger().info(f'[VLM] 다시 보기 후보를 look_from={look} 쪽 먼저')
            self._repo_goals = [gl for _, _, gl in goals[:4]]
            self.get_logger().info(f'[경로 B] 다시 보기 후보 {len(goals)}곳 (시도 최대 {len(self._repo_goals)})')
            f.phase = 'repositioning'
            self.sub = 'repositioning'
            self._next_reposition_goal(f, now)

    def _next_reposition_goal(self, f, now):
        if not self._repo_goals:
            # 갈 곳이 없으면 이 자리에서 관찰 (다시 보기였다면 한 번 본 것으로 쳐서 정책이 횟수를 보고 포기)
            self.get_logger().info('[경로 B] 목표 지점에 갈 수 없음 → 이 자리에서 관찰')
            approached = f.phase == 'approaching'
            if not approached:
                f.repositions += 1
            f.start_observing(now)
            self._note_view(f)
            self.sub = 'observing'
            self._vlm_ask_after_approach(f, approached)
            return
        x, y, yaw = self._repo_goals.pop(0)
        self.get_logger().info(f'[경로 B] 다시 보기: ({x:.2f}, {y:.2f}) 에서 사람 {self._fmt(f.position)} 쪽 바라봄')
        self.nav.go_to((x, y), yaw=yaw)

    def _approach_to_observe(self, f, goal, reason, o, now):
        self.patrol.stop()
        self.finding = f
        f.approached = True
        f.phase = 'approaching'
        self._repo_goals = [goal]
        self.sub = 'repositioning'
        self.get_logger().info(
            f'[경로 B] {reason}: {o.get("frame_posture")} conf={o.get("frame_conf")} 거리 '
            f'{f.distance:.2f}m 위치={self._fmt(f.position)} → 다가가서 관찰 ({goal[0]:.2f}, {goal[1]:.2f})')
        self._next_reposition_goal(f, now)

    def _straddles(self, pose, r=0.25):
        """로봇 몸(중심에서 r)이 다른 방이나 벽 밖에 걸치는지 = 문 통로·벽 앞."""
        r0 = self.rooms.room_of(pose[0], pose[1])
        return any(self.rooms.room_of(pose[0] + dx, pose[1] + dy) != r0
                   for dx, dy in ((r, 0), (-r, 0), (0, r), (0, -r)))

    def _spot_ok(self, x, y):
        m = self.wall_clearance
        if any(self.rooms.room_of(x + dx, y + dy) is None for dx, dy in ((m, 0), (-m, 0), (0, m), (0, -m))):
            return False
        if self._straddles((x, y)):                  # 문 통로에 걸친 자리 (12/14: 경로 A 접근점도 '벽에 낀' 연출 방지)
            return False
        return self.rooms.in_lying_zone(x, y, margin=m) is None

    @staticmethod
    def _fmt(p):
        return 'null' if p is None else f'({p[0]:.2f}, {p[1]:.2f})'

    @staticmethod
    def _summary_line(s):
        return (f'posture={s["posture"]} lying={s["lying_confirmed"]} act={s["activity"]} surface={s["surface"]} '
                f'zone={s["zone"]} still={s["still_sec"]}s not_lying={s["not_lying_sec"]}s repos={s["repositions"]} '
                f'moved={s["moved"]} floor_lying={s["lying_floor_total"]}s/{s["floor_lying_elapsed"]}s upright={s["upright_sec"]}s '
                f'others={s["others_near"]}' +
                (f' vlm={s["vlm"]["person"]}/{s["vlm"]["posture"]}/{s["vlm"]["surface"]}/{s["vlm"]["occluded_by"]}'
                 if s.get('vlm') else ''))

    # ------------------------------------------------------------------ 응급
    @staticmethod
    def _abnormal(source):
        """활동 미감지 출동은 '낙상 의심'이 아니라 '응답 없음'으로 (interface G절)."""
        return 'unresponsive' if source == 'activity_alarm' else 'fall_suspected'

    def _start_emergency(self, source, severity, target, evidence, why, rooms_plan=None):
        t0 = time.monotonic()
        self.patrol.stop()
        self._abort_medication('emergency')
        self._leave_dock_for_task()
        self.finding, self.sub = None, 'patrolling'
        self.event_id = self.ids.new()
        self.incident = Incident(self.event_id, source, self.robot_id, self.map_id, tz=self.tz_name)
        self.mode = 'emergency'
        self.severity = severity
        pose = self.nav.pose()
        # 영상은 아직 켜지 않는다 (interface H절, 12/14 사생활 송출 규칙): 탐색 중 집 안 영상이 관제로 나가지 않게.
        # 바닥 person_found / 경로 A arrived 때 켜고, 그 이벤트 detail 에 stream_id 를 싣는다 (_event)
        self._streaming = False
        body = self.incident.event(
            'emergency_started', severity=severity, abnormal_type=self._abnormal(source), mode='emergency',
            pose=pose, room=self.rooms.room_of(pose[0], pose[1]) if pose else None,
            target=target, evidence=evidence, detail=None)
        self.events.enqueue(body)             # 사진·영상 준비를 기다리지 않고 즉시
        self.start_mid = body['message_id']
        self._emerg_nav_reported = None
        self._last_target = target
        # 경로 B 는 이미 사람을 보고 있음 → 바로 person_found. 경로 A 는 좌표 둘레 접근점부터
        self.flow = EmergencyFlow(target, known_person=(source == 'robot_camera'), cfg=self.ecfg,
                                  known_evidence=evidence, rooms_plan=rooms_plan)
        self.photo, self.capture_seq, self._spinning = None, 0, False
        self.photo_done, self._incident_started = False, time.time()
        self._save_incident()
        clip = dispatch_clip_for(source, self.dispatch_notice_sources, self.dispatch_notice_clip)
        if clip:
            self.speech_pub.publish(String(data=clip))
            self.get_logger().info(f'[응급 {self.event_id}] 출동 음성 고지 클립 발행: {clip} (source={source})')
        self.get_logger().warning(f'*** 응급 시작 {self.event_id} source={source} severity={severity} '
                                  f'target={self._fmt(target)} ({why}) — 이벤트 대기열까지 '
                                  f'{(time.monotonic() - t0) * 1000:.0f}ms')
        return body

    def _start_stream(self):
        if not (self.stream_enabled and self.streamer.start(self.event_id)):
            return False
        if self._stream_sub is None:
            typ = CompressedImage if self.stream_msg_type == 'compressed' else Image
            self._stream_sub = self.create_subscription(typ, self.stream_topic, self._on_stream_image,
                                                        qos_profile_sensor_data)
        return True

    # ------------------------------------------------------------------ 응급 중 재시작 (12/13 결정 10번)
    def _save_incident(self):
        if self.incident is None:
            return
        t = self._last_target
        self.incident_store.save({
            'event_id': self.event_id, 'source': self.incident.source, 'severity': self.severity,
            'target': None if t is None else [float(t[0]), float(t[1])], 'nn': self.incident.nn,
            'start_mid': self.start_mid, 'capture_seq': self.capture_seq, 'photo_done': self.photo_done,
            'started': self._incident_started, 'streaming': self._streaming})

    def _resume_incident(self, plan, snap):
        inc = Incident(snap['event_id'], snap['source'], self.robot_id, self.map_id, tz=self.tz_name)
        inc.nn = int(snap.get('nn') or 0)
        pose = self.nav.pose()
        room = self.rooms.room_of(pose[0], pose[1]) if pose else None
        target = tuple(snap['target']) if snap.get('target') else None
        if plan == 'stale' or target is None:
            # 너무 오래된 응급(또는 목표 좌표 없음)은 이어 가지 않는다 → 그 사실을 알리고 닫는다 (합의 메모 F절)
            body = inc.event('emergency_ended', severity=snap.get('severity') or 'suspected',
                             abnormal_type=self._abnormal(snap['source']), mode='patrol', pose=pose, room=room,
                             detail={'reason': 'robot_restarted_stale'})
            self.events.enqueue(body)
            self.incident_store.clear()
            self.get_logger().warning(f'*** 저장된 응급 {snap["event_id"]} 은 이어 가지 않음 ({plan}) → '
                                      f'emergency_ended(robot_restarted_stale), 순찰')
            return
        self.patrol.stop()
        self.finding, self.sub = None, 'patrolling'
        self.event_id, self.incident = snap['event_id'], inc
        self.mode, self.severity = 'emergency', snap.get('severity') or 'suspected'
        self.start_mid = snap.get('start_mid')
        self.capture_seq = int(snap.get('capture_seq') or 0)
        self.photo_done = bool(snap.get('photo_done'))
        self._incident_started = snap.get('started')
        self._last_target = target
        self._emerg_nav_reported = None
        # 재시작 전에 송출 중이었으면 다시 켠다 (H절). 새 송출 시작이므로 이 이벤트 detail 에 stream_id
        self._streaming = False
        streaming = bool(snap.get('streaming')) and self._start_stream()
        self._streaming = streaming
        # 사람 위치(또는 명령 좌표)로 다시 접근해서 다시 확인한다 (로봇은 재시작 동안 사람을 놓쳤음)
        self.flow = EmergencyFlow(target, known_person=False, cfg=self.ecfg)
        self.photo, self._spinning = None, False
        detail = {'reason': 'robot_restarted'}
        if streaming:
            detail['stream_id'] = self.event_id
        # 서버는 assessment_updated 에 evidence 를 필수로 요구한다(없으면 400). 재시작 직후라 관찰이 없으므로 unknown
        unknown = {'posture': 'unknown', 'surface': 'unknown', 'activity': 'unknown', 'voice_response': 'unknown'}
        self._event('assessment_updated', {'target': target, 'evidence': unknown, 'detail': detail}, pose)
        self.get_logger().warning(f'*** 응급 {self.event_id} 이어 감 (재시작, severity={self.severity}, '
                                  f'다음 message {inc.nn + 1:02d}, 사진 {"끝남" if self.photo_done else "다시"}, '
                                  f'영상 {"송출" if streaming else "없음"}) → {self._fmt(target)} 로 다시 접근')

    def _emergency_tick(self):
        if self.flow is None:
            return
        now = time.monotonic()
        pose = self.nav.pose()
        o = self._fresh_obs()
        ground, zone = None, None
        if o is not None and o.get('detected'):
            gr = self._ground(o, pose)
            if gr is not None:
                ground, zone = (gr[0], gr[2]), gr[1]
        # 격상 조건: 바닥(누워도 되는 구역 밖) 누움 확정 + 키포인트 정지 + 로봇 정지 (이동·회전 중 영상은 판단 안 함)
        still_floor_lying = bool(o and o.get('lying_confirmed') and o.get('activity') == 'stationary'
                                 and ground is not None and ground[0] != 'furniture' and not zone
                                 and self.nav.state != 'moving' and not self._spinning and not self.robot_moving)
        if self.flow.phase == 'found' and self.severity == 'suspected' and now - self._upgrade_log_t >= 2.0:
            self._upgrade_log_t = now           # 격상(바닥 누움 + 10초 정지)이 안 될 때 무엇이 막는지
            self.get_logger().info(
                f'[격상 판단 {self.event_id}] 누움확정={bool(o and o.get("lying_confirmed"))} '
                f'activity={o and o.get("activity")} surface={ground[0] if ground else None} 구역={zone} '
                f'주행={self.nav.state} 회전={self._spinning} 로봇이동={self.robot_moving} '
                f'누적={self.flow.still_lying_sec:.1f}s')
        before = self.flow.phase
        acts = self.flow.step(now, nav_state=self.nav.state, obs=o, pose=pose, pick=self._pick, ground=ground,
                              still_floor_lying=still_floor_lying)
        if self.flow.phase != before:
            self.get_logger().info(f'[응급 {self.event_id}] {before} → {self.flow.phase}'
                                   + (f' ({self.flow.room})' if self.flow.room_mode else ''))
        if self._last_target is None and self.flow.target is not None:
            # 활동 미감지 탐색 중 사람을 봄 → 그 위치가 목표 (가상 장애물·재시작 이어 가기·종료 후 무시 기준)
            self._last_target = tuple(self.flow.target)
            self._save_incident()
        self._run_actions(acts, pose)
        if self.photo is not None:
            self._run_actions(self.photo.step(now, nav_state=self.nav.state, frame=self._capture_frame(),
                                              pick_at=self._pick_at, pose=pose, severity=self.severity), pose)
        if self.flow.phase == 'found' and not self._spinning:
            self._face_point(self.flow.person_pos, pose)     # 사람을 화면 가운데에 (영상·사진)

    def _pick(self, target, dist, n, avoid=()):
        """대상 둘레 dist 원의 빈 접근점 n 곳 (가까운 순). costmap 이 아직 없으면 빈 목록 → 흐름이 좌표로 직접."""
        pose = self.nav.pose()
        for max_cost in (self.approach_max_cost, 98):
            c = approach_candidates(target, pose[:2] if pose else None, dist, n, self._cost,
                                    ok_fn=self._spot_ok, max_cost=max_cost, avoid=avoid)
            if c:
                return c
        return []

    def _pick_at(self, person, theta, dists):
        """사진 추가 각도: 사람에서 theta 방향, dists 순으로 costmap 상 안전한 점 (없으면 None = 그 각도 포기)."""
        # 1차: 넉넉한 곳(비용 ≤ approach_max_cost), 2차: 로봇이 벽에 닿지 않는 곳(99 내접 미만). 좁은 아레나에서 벽 쪽 사람
        for max_cost in (self.approach_max_cost, 98):
            for d in dists:
                x, y = person[0] + d * math.cos(theta), person[1] + d * math.sin(theta)
                c = self._cost(x, y)
                if c is not None and 0 <= c <= max_cost and self._spot_ok(x, y):
                    return x, y, math.atan2(person[1] - y, person[0] - x)
        tried = [(round(person[0] + d * math.cos(theta), 2), round(person[1] + d * math.sin(theta), 2)) for d in dists]
        self.get_logger().info(f'[사진] {math.degrees(theta):.0f}° 자리 없음: '
                               + ', '.join(f'({x}, {y}) cost={self._cost(x, y)} ok={self._spot_ok(x, y)}' for x, y in tried))
        return None

    def _stream_trigger(self, type_, fields):
        """interface H절: 집 안 원본 영상은 바닥에 쓰러진 사람을 확인했을 때(또는 경로 A 좌표 도착)부터만 송출.
        가구 위·누워도 되는 구역(침대·요 자리)·사진 금지 방(욕실)에서 발견하면 송출하지 않는다."""
        if self._streaming or self.incident is None:
            return False
        if type_ == 'arrived':
            return self.incident.source in ('simulation', 'mmwave')     # 경로 A: 낙상 신호가 직접적 → 도착하면 송출
        if type_ == 'assessment_updated':
            return self.severity == 'emergency'                         # 격상 = 바닥 누움 + 정지 확인
        if type_ != 'person_found':
            return False
        if (fields.get('evidence') or {}).get('surface') == 'furniture':
            return False
        t = fields.get('target')
        if t is not None:
            if self.rooms.in_lying_zone(t[0], t[1], margin=self.zone_margin):
                return False
            if self.rooms.room_of(t[0], t[1]) in self.rooms.no_photo:
                return False                                            # 욕실 골격 영상은 미구현 → 원본은 안 보냄
        return True

    def _event(self, type_, fields, pose):
        detail = fields.get('detail')
        if self._stream_trigger(type_, fields) and self._start_stream():
            # ffmpeg 가 없으면 stream_id 를 싣지 않는다 (관제가 빈 화면을 열지 않게)
            self._streaming = True
            detail = dict(detail or {}, stream_id=self.event_id)
            self.get_logger().warning(f'[응급 {self.event_id}] 영상 송출 시작 ({type_})')
        body = self.incident.event(
            type_, severity=self.severity, abnormal_type=self._abnormal(self.incident.source), mode='emergency', pose=pose,
            room=self.rooms.room_of(pose[0], pose[1]) if pose else None,
            target=fields.get('target', self._last_target), evidence=fields.get('evidence'),
            detail=detail)
        self.events.enqueue(body)
        if type_ == 'capture_done':
            self.photo_done = True
        if type_ == 'person_found':
            self._person_found_eid = self.event_id   # 이 사고에서 사람 확인 → heartbeat detected 를 그대로 보냄
        self._save_incident()
        self.get_logger().info(f'[응급 {self.event_id}] 이벤트 {type_} {body["message_id"]} '
                               f'{json.dumps(fields.get("detail") or fields.get("evidence"), ensure_ascii=False)}')

    def _run_actions(self, acts, pose):
        for a in acts:
            kind = a[0]
            if kind == 'go_to':
                self._spinning = False
                self.get_logger().info(f'[응급 {self.event_id}] 이동 ({a[1]:.2f}, {a[2]:.2f})')
                self.nav.go_to((a[1], a[2]), yaw=a[3])
            elif kind == 'spin':
                if not self._spinning:
                    self.get_logger().info(f'[응급 {self.event_id}] 사람 안 보임 → 제자리 360° 탐색')
                self._spinning = True
                t = Twist()
                t.angular.z = float(a[1])
                self.cmd_pub.publish(t)
            elif kind == 'stop':
                self._spinning = False
                self.cmd_pub.publish(Twist())
                self._hold_still(0.6)
            elif kind == 'event':
                self._event(a[1], a[2], pose)
                if a[1] == 'person_not_found':
                    self.get_logger().info(f'[응급 {self.event_id}] 찾아본 자리 {self.flow.visited} '
                                           f'360° 회전 {"함" if self.flow.spun else "못 함"}')
            elif kind == 'found':
                if a[1] is None:                                 # 사람 위치를 모름 → 사진 없이 영상만 (노드가 죽지 않게)
                    self.get_logger().warning(f'[응급 {self.event_id}] 사람 확인했지만 위치 모름 → 사진 생략')
                    if not self.photo_done:
                        self._event('capture_done', {'detail': {'total': 0, 'reason': 'person_not_visible'}}, pose)
                    continue
                self._last_target = a[1]                         # 가상 장애물·종료 후 무시 위치도 사람 위치로
                self._save_incident()
                if self.photo_done:
                    # 재시작 전에 이미 촬영을 끝냄 → 다시 찍지 않고 영상만 유지
                    self.get_logger().info(f'[응급 {self.event_id}] 사람 다시 확인 {self._fmt(a[1])} (촬영은 이미 끝남)')
                    continue
                room = self.rooms.room_of(*a[1][:2])
                if room in self.rooms.no_photo:
                    # 12/13 결정 4번 + H절: 사진 금지 방(욕실) → 사진 없음, 원본 영상도 없음(골격 영상은 미구현). 이유를 남겨 관제가 '실패'로 오해하지 않게
                    self.photo_done = True
                    self._event('capture_done', {'detail': {'total': 0, 'reason': 'privacy_zone'}}, pose)
                    self._save_incident()
                    self.get_logger().info(f'[응급 {self.event_id}] 사람 확인 {self._fmt(a[1])} — {room} 은 사진 금지 '
                                           f'→ 사진·원본 영상 없음 (H절)')
                    continue
                on_furniture = (self.flow.reported or {}).get('surface') == 'furniture'
                # interface G절: 침대·가구 위에서 발견하면 자는 사람 둘레를 돌지 않는다 → 지금 자리 사진만
                if on_furniture:
                    cfg = replace(self.phcfg, extra_max=0)
                elif self.severity == 'suspected':
                    # 바닥(또는 모름) + 아직 suspected → 움직이기 전에 격상 판단(10초 정지)부터
                    cfg = replace(self.phcfg, hold_sec=self.ecfg.upgrade_sec + 3.0)
                else:
                    cfg = self.phcfg
                self.photo = PhotoSession(a[1], pose[:2] if pose else None, time.monotonic(), cfg=cfg)
                self.get_logger().info(f'[응급 {self.event_id}] 사람 확인 {self._fmt(a[1])} → 촬영 시작'
                                       + (' (가구 위: 시점 바꾸기 없음)' if on_furniture else ''))
            elif kind == 'upload':
                self._upload(a[1], pose)
            elif kind == 'upgrade':
                if self.severity == 'suspected':
                    # 12/13 결정: 로봇이 바닥 누움 + 10초 정지를 직접 확인 → emergency (관제 경고음)
                    self.severity = 'emergency'
                    self.get_logger().warning(f'*** [응급 {self.event_id}] 바닥 누움 + 10초 정지 확인 → emergency 격상')
                    self._event('assessment_updated', {'evidence': a[1]}, pose)
            elif kind == 'done':
                self.get_logger().info(f'[응급 {self.event_id}] 촬영·시점 바꾸기 끝: {self.photo.uploaded}장 '
                                       f'(얼굴 {self.photo.face_photos}) reason={self.photo.reason} '
                                       f'막힌 각도 {self.photo.skipped}')

    @staticmethod
    def _cap_bbox(fr, size=(640, 480)):
        """검출 박스(원본 영상 픽셀) → 사진(640x480) 픽셀. 원본이 이미 640x480 이면 그대로."""
        box, src = fr.get('bbox'), fr.get('image_size') or list(size)
        if not box:
            return None
        sx, sy = size[0] / src[0], size[1] / src[1]
        return [int(round(box[0] * sx)), int(round(box[1] * sy)), int(round(box[2] * sx)), int(round(box[3] * sy))]

    def _upload(self, fr, pose):
        self.capture_seq += 1
        meta = {'event_id': self.event_id, 'capture_id': str(uuid.uuid4()), 'robot_id': self.robot_id,
                'ts': datetime.now(self.tz).isoformat(timespec='milliseconds'),
                'seq': self.capture_seq, 'total': None,
                'pose': None if pose is None else
                {'x': round(pose[0], 3), 'y': round(pose[1], 3), 'yaw': round(pose[2], 3)},
                'room': self.rooms.room_of(pose[0], pose[1]) if pose else None,
                'detection': {'detected': bool(fr.get('detected')), 'confidence': fr.get('conf'),
                              'bbox': self._cap_bbox(fr)}}
        self.uploader.enqueue(meta, fr['jpeg'], self.start_mid)
        self._save_incident()
        self.get_logger().info(f'[응급 {self.event_id}] 사진 seq={self.capture_seq} 대기열 '
                               f'(conf {fr.get("conf")}, 얼굴 {"O" if fr.get("face_ok") else "X"})')

    def _command_guard(self, command):
        if self.mode == 'emergency' and command != 'end_emergency':
            return 'busy_emergency'
        return None

    def _cmd_simulate_mmwave(self, resp):
        """경로 A (데모 버튼): 순찰 중단 → emergency_started(source=simulation) → 좌표 접근점으로 출발."""
        prm = resp.get('parameters') or {}
        try:
            tx, ty = float(prm['x']), float(prm['y'])
        except (KeyError, TypeError, ValueError):
            return FAILED, 'invalid_parameters'
        if self.rooms.room_of(tx, ty) is None:
            return FAILED, 'target_out_of_map'
        if not self.nav._client.server_is_ready():
            return FAILED, 'nav2_unavailable'
        self.nav.cancel()
        self._start_emergency(source='simulation', severity='suspected', target=(tx, ty), evidence=None,
                              why=f'명령 {resp.get("command_id")}')
        # 접근점 고르기·이동은 다음 tick 의 EmergencyFlow 가 (costmap 상 빈 점, 좌표에서 approach_dist)
        return COMPLETED, None

    def _cmd_check_resident(self, resp):
        """활동 미감지 출동 (interface G절): 순찰 중단 → emergency_started(source=activity_alarm, unresponsive,
        suspected, target=null) → check_rooms 순서로 방마다 둘러봄. 이후는 경로 A 와 같음."""
        plan = [(r, self.rooms.goal_of(r)) for r in self.check_rooms if self.rooms.goal_of(r) is not None]
        if not plan:
            return FAILED, 'no_rooms_to_check'
        if not self.nav._client.server_is_ready():
            return FAILED, 'nav2_unavailable'
        self.nav.cancel()
        self._start_emergency(source='activity_alarm', severity='suspected', target=None, evidence=None,
                              why=f'명령 {resp.get("command_id")}, 둘러볼 방 {[r for r, _ in plan]}', rooms_plan=plan)
        return COMPLETED, None

    def _cmd_deliver_medication(self, resp):
        """복약 배달 (interface G절): 독 정차(docked) 상태에서만 접수하고 즉시 completed 를 돌려준다.
        배달 중 mode 는 idle 유지, 진행·결과는 heartbeat medication 필드로 보고한다."""
        if not self.docked:
            return FAILED, 'not_docked'
        if self.rooms.med_spot is None:
            return FAILED, 'no_med_spot'
        if not self.nav._client.server_is_ready():
            return FAILED, 'nav2_unavailable'
        cid = resp.get('command_id')
        prm = resp.get('parameters') or {}
        if prm:   # 서버 medication_reminder 의 job_id·medication_name 등. 로봇은 설정된 할머니 자리로 가므로 기록만
            self.get_logger().info(f'[복약 {cid}] {resp.get("command")} parameters {json.dumps(prm, ensure_ascii=False)}')
        self.mode = 'idle'
        self.med = MedicationFlow(cid, self.rooms.med_spot, cfg=self.mcfg, wait_undock=True)
        self._med_spinning = False
        self.get_logger().info(f'[복약 {cid}] 배달 접수 → 독 후진 이탈 후 {self._fmt(self.rooms.med_spot)} 0.7m 앞으로 이동')
        self._leave_dock(time.monotonic(), after=lambda m=self.med: self._on_med_undocked(m))
        return COMPLETED, None

    def _cmd_end_emergency(self, resp):
        """응급 모드 종료 (Step 7 에서 스트림 정리·재전송 큐 확인 등 보강). 사고 해결과는 별개."""
        if self.mode != 'emergency':
            return FAILED, 'not_in_emergency'
        if resp.get('event_id') and resp.get('event_id') != self.event_id:
            return FAILED, 'event_mismatch'
        pose = self.nav.pose()
        if self.photo is not None:
            self._run_actions(self.photo.abort('emergency_ended'), pose)
        elif self.flow is not None and not self.photo_done:   # 사람 확인 전에 끝남 → 촬영 0장
            why = 'person_not_found' if self.flow.phase == 'not_found' else 'emergency_ended'
            self._event('capture_done', {'detail': {'total': 0, 'reason': why}}, pose)
        if self._spinning:
            self.cmd_pub.publish(Twist())
        self.flow, self.photo, self._spinning = None, None, False
        self.streamer.stop()
        self._streaming = False
        if self._stream_sub is not None:
            self.destroy_subscription(self._stream_sub)
            self._stream_sub = None
        start = self.incident
        home = 'idle' if self.idle_behavior == 'dock' else 'patrol'
        body = start.event('emergency_ended', severity=self.severity,   # 그 사고의 마지막 severity (합의 메모 A9)
                           abnormal_type=self._abnormal(start.source), mode=home, pose=pose,
                           room=self.rooms.room_of(pose[0], pose[1]) if pose else None)
        self.events.enqueue(body)
        self.incident_store.clear()
        self.get_logger().warning(f'*** 응급 종료 {self.event_id} → {"독으로 복귀" if home == "idle" else "순찰 재개"}')
        # 같은 사람(마네킹)을 바로 다시 신고하지 않게 목표 좌표 둘레를 한동안 무시
        self._ignore(self._last_target, self.ignore_after_end_sec, kind='ended')
        self.nav.cancel()
        self.mode, self.event_id, self.incident = home, None, None
        self.sub = 'patrolling'
        if self.dock_phase == 'leaving':                     # 이탈 중에 끝남 → 이탈은 마저 하고 다시 독으로
            self._dock_after_leave = None
        if home == 'patrol':
            self.patrol.resume()
        return COMPLETED, None

    def _modules(self):
        cam = 'unknown'
        if self._camera_last is not None:
            cam = 'ok' if time.monotonic() - self._camera_last < self.camera_stale_sec else 'error'
        # 어두워서 못 보는 것은 고장이 아니다 (observation_quality=unavailable 로 이미 알림)
        nav = 'ok' if self.nav._client.server_is_ready() and self.error_reason is None else 'error'
        return {'camera': cam,
                'navigation': nav,
                'pose_detection': self._pose_detection_state(),
                'microphone': 'unknown', 'speaker': 'unknown'}

    def _pose_detection_state(self):
        if self._person_mono is None:
            return 'unknown'
        fresh = time.monotonic() - self._person_mono < self.person_stale_sec
        if fresh and self.person_obs.get('too_dark'):
            return 'ok'
        return 'ok' if fresh and self.person_obs.get('observation_quality') != 'unavailable' else 'error'

    def _send_heartbeat(self):
        pose = self.nav.pose()
        body = self.hb.build(
            mode=self.mode, pose=pose, room=self.rooms.room_of(pose[0], pose[1]) if pose else None,
            nav_state=self.nav.state, battery=self.battery, person=self._person(), modules=self._modules(),
            event_id=self.event_id, command_result=self.cmds.result_to_report(), docked=self.docked,
            medication=self.med.to_heartbeat() if self.med is not None else None)
        self.sender.submit(body)
        if body['seq'] % 30 == 0:
            s, ps = self.sender.stats, self.patrol.stats
            self.get_logger().info(
                f'hb seq={body["seq"]} 전송 ok {s["ok"]} 실패 {s["fail"]} 버림 {s["dropped"]} | '
                f'큐 이벤트 {self.events.pending()} 사진 {self.uploader.pending()} | '
                f'mode={self.mode} {self.nav.state} room={body["room"]} | 순찰 도착 {ps["arrived"]} '
                f'실패 {ps["failed"]} {ps["laps"]}바퀴')

    def destroy_node(self):
        self._set_dock_camera(False)
        self.streamer.stop()
        self.uploader.close()
        self.sender.close()
        self.events.close()
        self.outbox.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.patrol.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
