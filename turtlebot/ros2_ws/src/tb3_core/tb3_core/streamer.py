"""응급 영상 송출 (Step 6): 카메라 프레임 → ffmpeg(H.264) → MediaMTX → 관제 화면 WebRTC.

    카메라 토픽 ─(robot_node 콜백)─▶ feed(bytes) ─▶ [1칸 대기열, 밀리면 오래된 것 버림] ─▶ ffmpeg stdin
    ffmpeg: H.264 ultrafast/zerolatency, 0.5초마다 키프레임 ─▶ rtsp://<mediamtx>:8554/<stream_id> (publish)
    MediaMTX: 같은 경로를 WebRTC(WHEP, :8889/<stream_id>)로 내보냄 → 관제 화면이 재생. 시청 주소는 서버가 만든다

입력 형식:
  - 'mjpeg' : CompressedImage(jpeg) 를 그대로 이어 붙임 (실물 Pi 카메라 압축 토픽)
  - 'bgr24' / 'rgb24' : raw Image 바이트 (Gazebo 카메라), width·height 필요
타임스탬프는 들어온 시각(wallclock)으로 → 프레임 간격이 들쭉날쭉해도(Pi 약 5fps) 재생 속도가 맞다.
ffmpeg 가 없거나 죽으면 로그만 남기고 응급 흐름은 계속한다 (영상은 부가 수단, 이벤트·사진이 우선).
"""
import os
import queue
import shutil
import subprocess
import threading
import time


class Streamer:
    def __init__(self, ffmpeg='ffmpeg', rtsp_base='rtsp://127.0.0.1:8554', fps=10, bitrate='800k',
                 logger=None):
        self.ffmpeg = os.path.expanduser(ffmpeg)
        self.rtsp_base = rtsp_base.rstrip('/')
        self.fps = fps
        self.bitrate = bitrate
        self.log = logger or (lambda level, msg: None)
        self.stream_id = None
        self._proc = None
        self._q = None
        self._thread = None
        self._fmt = None
        self.frames = 0
        self.started_mono = None

    @property
    def active(self):
        return self._proc is not None and self._proc.poll() is None

    def available(self):
        return os.path.isfile(self.ffmpeg) or shutil.which(self.ffmpeg) is not None

    def cmd(self, fmt, width=None, height=None):
        url = f'{self.rtsp_base}/{self.stream_id}'
        if fmt == 'mjpeg':
            src = ['-f', 'mjpeg']
        else:
            src = ['-f', 'rawvideo', '-pix_fmt', fmt, '-s', f'{width}x{height}']
        return ([self.ffmpeg, '-hide_banner', '-loglevel', 'error', '-use_wallclock_as_timestamps', '1']
                + src + ['-i', '-',
                         '-an', '-c:v', 'libx264', '-preset', 'ultrafast', '-tune', 'zerolatency',
                         '-pix_fmt', 'yuv420p', '-b:v', self.bitrate, '-g', str(max(1, self.fps // 2)),
                         '-bf', '0', '-fps_mode', 'passthrough',
                         '-f', 'rtsp', '-rtsp_transport', 'tcp', url])

    def start(self, stream_id):
        """송출 준비. ffmpeg 는 첫 프레임이 들어올 때 형식을 보고 띄운다."""
        self.stop()
        if not self.available():
            self.log('warn', f'[영상] ffmpeg 없음({self.ffmpeg}) → 송출 안 함 (tools/sim/install_stream_tools.sh)')
            return False
        self.stream_id = stream_id
        self.frames, self.started_mono = 0, time.monotonic()
        return True

    def feed(self, data, fmt, width=None, height=None):
        """프레임 한 장. 송출 중이 아니면 무시. ROS 콜백에서 부르므로 절대 기다리지 않는다."""
        if self.stream_id is None:
            return
        if self._proc is None or (self._fmt != (fmt, width, height)):
            self._spawn(fmt, width, height)
        if self._q is None:
            return
        try:
            self._q.put_nowait(bytes(data))
        except queue.Full:
            try:
                self._q.get_nowait()                 # 밀렸으면 오래된 프레임 버림 (지연 누적 방지)
            except queue.Empty:
                pass
            self._q.put_nowait(bytes(data))

    def _spawn(self, fmt, width, height):
        self._kill()
        self._fmt = (fmt, width, height)
        try:
            self._proc = subprocess.Popen(self.cmd(fmt, width, height), stdin=subprocess.PIPE,
                                          stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        except OSError as e:
            self.log('error', f'[영상] ffmpeg 실행 실패: {e}')
            self._proc, self.stream_id = None, None
            return
        self._q = queue.Queue(maxsize=2)
        self._thread = threading.Thread(target=self._pump, args=(self._proc, self._q), name='streamer', daemon=True)
        self._thread.start()
        self.log('info', f'[영상] 송출 시작 {self.rtsp_base}/{self.stream_id} ({fmt} {width or ""}x{height or ""})')

    def _pump(self, proc, q):
        while proc.poll() is None:
            try:
                data = q.get(timeout=0.5)
            except queue.Empty:
                continue
            if data is None:
                break
            try:
                proc.stdin.write(data)
                proc.stdin.flush()
                self.frames += 1
            except (BrokenPipeError, OSError):
                break
        if proc.poll() is not None and proc.returncode not in (0, None) and self.stream_id is not None:
            err = proc.stderr.read().decode(errors='replace')[-300:] if proc.stderr else ''
            self.log('error', f'[영상] ffmpeg 종료 code={proc.returncode}: {err.strip()}')

    def _kill(self):
        p, q = self._proc, self._q
        self._proc, self._q = None, None
        if q is not None:
            try:
                q.put_nowait(None)
            except queue.Full:
                pass
        if p is not None and p.poll() is None:
            try:
                p.stdin.close()
            except OSError:
                pass
            try:
                p.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                p.kill()

    def stop(self):
        if self.stream_id is not None:
            dur = time.monotonic() - (self.started_mono or time.monotonic())
            self.log('info', f'[영상] 송출 끝 {self.stream_id} ({self.frames}프레임, {dur:.0f}초)')
        sid, self.stream_id = self.stream_id, None
        self._kill()
        return sid
