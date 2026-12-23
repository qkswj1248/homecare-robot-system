"""go_to: 방 이름 또는 좌표를 받아 NAV2 NavigateToPose 액션으로 이동시키고 nav_state 를 관리한다.

순찰(Step 3), 경로 A 접근(Step 5), 접근 정차(Step 6)가 모두 이 클래스를 쓴다.
노드를 따로 만들지 않고 '이미 있는 노드에 붙여 쓰는 부품'으로 만든 이유는, 상태기계·리포터가
한 노드 안에서 go_to 상태(nav_state)와 위치(pose, room)를 바로 읽어 heartbeat 를 채우기 위해서다.

    node = rclpy.create_node('robot')
    nav = GoTo(node, RoomMap.load(path))
    nav.go_to('bedroom')          # 또는 nav.go_to((1.2, -0.5)), nav.go_to((1.2, -0.5), yaw=1.57)
    ...                           # node 를 spin 하는 동안 nav.state 가 moving → arrived / failed 로 바뀜
    nav.cancel()                  # 응급 전환 때 순찰 이동 취소 → idle

액션 흐름 (ROS 2 action = 목표 보내기 + 진행 피드백 + 최종 결과, 모두 비동기)
    send_goal_async ──▶ (수락/거절) _on_goal_response ──▶ get_result_async ──▶ _on_result
                         └ 피드백(남은 거리)은 _on_feedback 으로 계속 들어옴
비동기 콜백은 node 를 spin 해야 불린다. 콜백이 늦게 도착해도 '지금 목표'의 것인지 _seq 로 확인한다.
"""
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

# heartbeat nav_state 값 (인터페이스 정의표)
IDLE = 'idle'
MOVING = 'moving'
ARRIVED = 'arrived'
FAILED = 'failed'

# failed 일 때 error 값 (command_result.error / nav_failed 이벤트 detail 에 그대로 쓸 수 있게 짧은 영문 코드)
ERR_UNKNOWN_ROOM = 'unknown_room'        # 설정에 없는 방 이름
ERR_NAV2_UNAVAILABLE = 'nav2_unavailable'  # NAV2 액션 서버가 안 떠 있음
ERR_REJECTED = 'rejected'                # NAV2 가 목표를 거절
ERR_ABORTED = 'aborted'                  # 경로 없음·막힘 등으로 NAV2 가 포기 (복구 동작까지 실패)
ERR_TIMEOUT = 'timeout'                  # 제한 시간 안에 도착 못 함 → 우리가 취소
ERR_CANCELED = 'canceled_externally'     # 우리가 부르지 않았는데 취소됨 (다른 노드·RViz 가 취소)


def yaw_to_quaternion(yaw):
    """평면 회전(yaw)만 있는 쿼터니언: z = sin(yaw/2), w = cos(yaw/2)."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GoTo:
    def __init__(self, node, rooms, timeout_sec=120.0, action_name='navigate_to_pose',
                 map_frame='map', base_frame='base_footprint', on_done=None):
        """on_done(state, error) 는 목표가 arrived / failed 로 끝났을 때 한 번 불린다 (cancel 로 끝난 경우 제외)."""
        self.node = node
        self.rooms = rooms
        self.timeout_sec = timeout_sec
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.on_done = on_done

        self._client = ActionClient(node, NavigateToPose, action_name)
        # TF: map → base_footprint 변환 = 지도 위 로봇 위치 (AMCL 또는 slam_toolbox 가 map→odom 을 채움)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)

        self.state = IDLE
        self.error = None
        self.target = None            # 마지막 목표: {'room': 이름 또는 None, 'x', 'y', 'yaw'}
        self.distance_remaining = None
        self.started_at = None
        self.finished_at = None

        self._seq = 0                 # 목표마다 1씩 증가. 오래된 콜백 무시용
        self._goal_handle = None
        self._cancel_reason = None    # None / 'user' / 'timeout'
        self._timer = node.create_timer(0.5, self._check_timeout)

    # ------------------------------------------------------------------ 위치
    def pose(self):
        """지도 위 로봇 위치 (x, y, yaw). TF 가 없으면(위치 추정 전) None → heartbeat pose = null."""
        try:
            t = self._tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, quaternion_to_yaw(t.transform.rotation))

    def pose_at(self, stamp_sec):
        """stamp_sec(ROS 시간, 초) 시각의 로봇 위치. 영상이 찍힌 순간 위치로 사람 위치를 계산할 때 씀
        (순찰 중 회전하면서 추론 지연 0.2초만 어긋나도 1m 앞 사람이 0.2m 넘게 빗나감). TF 에 없으면 최신 위치."""
        if stamp_sec:
            try:
                t = self._tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time(seconds=stamp_sec))
                tr = t.transform.translation
                return (tr.x, tr.y, quaternion_to_yaw(t.transform.rotation))
            except TransformException:
                pass
        return self.pose()

    def room(self):
        p = self.pose()
        return self.rooms.room_of(p[0], p[1]) if p else None

    # ------------------------------------------------------------------ 명령
    def go_to(self, target, yaw=None):
        """target: 방 이름(str) 또는 (x, y). 받아들였으면 True, 바로 실패면 False(state=failed).

        이동 중에 새 목표를 주면 이전 목표를 대신한다(NAV2 선점). yaw 를 안 주면 방 이름은 설정의 yaw,
        설정에도 없거나 좌표면 '현재 위치에서 목표를 바라보는 방향'으로 정해 도착 후 제자리 회전을 줄인다.
        """
        self._seq += 1
        seq = self._seq
        self._goal_handle = None
        self._cancel_reason = None
        self.distance_remaining = None
        self.started_at = time.monotonic()
        self.finished_at = None

        room = None
        if isinstance(target, str):
            room = target
            goal = self.rooms.goal_of(room)
            if goal is None:
                self.target = {'room': room, 'x': None, 'y': None, 'yaw': None}
                return self._finish(seq, FAILED, ERR_UNKNOWN_ROOM)
            x, y, room_yaw = goal
            if yaw is None:
                yaw = room_yaw          # 설정에 yaw 가 없으면 None → 아래에서 '온 방향'
        else:
            x, y = float(target[0]), float(target[1])
        if yaw is None:
            # 현재 위치 → 목표 방향을 도착 yaw 로: 도착 후 제자리 회전(느림)을 줄인다
            p = self.pose()
            yaw = math.atan2(y - p[1], x - p[0]) if p else 0.0
        self.target = {'room': room, 'x': x, 'y': y, 'yaw': yaw}

        if not self._client.wait_for_server(timeout_sec=1.0):
            return self._finish(seq, FAILED, ERR_NAV2_UNAVAILABLE)

        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.map_frame
        msg.pose.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = yaw_to_quaternion(yaw)

        self.state = MOVING
        self.error = None
        self.node.get_logger().info(
            f'go_to #{seq} {room or "좌표"} → ({x:.2f}, {y:.2f}, yaw {yaw:.2f})')
        fut = self._client.send_goal_async(msg, feedback_callback=lambda fb: self._on_feedback(seq, fb))
        fut.add_done_callback(lambda f: self._on_goal_response(seq, f))
        return True

    def cancel(self):
        """진행 중 이동 취소 → state = idle. 이동 중이 아니면 아무 일도 안 함."""
        if self.state != MOVING:
            return False
        self._cancel_reason = 'user'
        self._request_cancel()
        self._finish(self._seq, IDLE, None)
        return True

    # ------------------------------------------------------------------ 내부
    def _request_cancel(self):
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        # 아직 수락 응답 전이면 _on_goal_response 에서 수락되는 즉시 취소한다

    def _finish(self, seq, state, error):
        if seq != self._seq:
            return False
        self.state = state
        self.error = error
        self.finished_at = time.monotonic()
        took = self.finished_at - (self.started_at or self.finished_at)
        msg = f'go_to #{seq} → {state}{" (" + error + ")" if error else ""} {took:.1f}s'
        # rclpy 는 '같은 코드 줄'에서 로그 수준을 바꿔 부르면 ValueError 를 낸다 → 줄을 나눠 호출
        if state == FAILED:
            self.node.get_logger().warning(msg)
        else:
            self.node.get_logger().info(msg)
        if state in (ARRIVED, FAILED) and self.on_done:
            self.on_done(state, error)
        return state != FAILED

    def _on_goal_response(self, seq, fut):
        handle = fut.result()
        if seq != self._seq:              # 그새 다른 목표가 들어왔음 → 이 목표는 버린다
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._finish(seq, FAILED, ERR_REJECTED)
            return
        self._goal_handle = handle
        if self._cancel_reason is not None:   # 수락 전에 cancel()/timeout 이 이미 불렸음
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(lambda f: self._on_result(seq, f))

    def _on_feedback(self, seq, fb):
        if seq == self._seq:
            self.distance_remaining = fb.feedback.distance_remaining

    def _on_result(self, seq, fut):
        if seq != self._seq or self.state != MOVING:
            return      # cancel()(idle) 또는 timeout(failed)으로 이미 끝낸 목표
        status = fut.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._finish(seq, ARRIVED, None)
        elif status == GoalStatus.STATUS_CANCELED:
            self._finish(seq, FAILED, ERR_CANCELED)
        else:                                  # ABORTED 등
            self._finish(seq, FAILED, ERR_ABORTED)

    def _check_timeout(self):
        if self.state == MOVING and self._cancel_reason is None and \
                time.monotonic() - self.started_at > self.timeout_sec:
            self._cancel_reason = 'timeout'
            self._request_cancel()
            # NAV2 의 취소 결과를 기다리지 않고 바로 failed 로 바꾼다 (늦게 오는 결과는 _on_result 가 무시)
            self._finish(self._seq, FAILED, ERR_TIMEOUT)
