# 응급 영상 송출 도구 설치 (WSL / 실물 노트북 Ubuntu 22.04, sudo 불필요): bash tools/sim/install_stream_tools.sh
#   ~/tb3_tools/mediamtx      MediaMTX (RTSP 로 받아 WebRTC 로 내보내는 미디어 서버, GitHub 릴리스 바이너리)
#   ~/tb3_tools/mediamtx.yml  MediaMTX 기본 설정 (API :9997 켬)
#   ~/tb3_tools/ffmpeg        정적 빌드 ffmpeg (pip imageio-ffmpeg 에 들어 있는 것, libx264 포함) 링크
# apt 의 ffmpeg 4.4 도 되지만 sudo 가 필요하고, robot.yaml 의 ffmpeg 경로만 바꾸면 된다.
# 실행: ~/tb3_tools/mediamtx ~/tb3_tools/mediamtx.yml  → 관제 WebRTC 시청 http://<노트북>:8889/<stream_id>
set -e
D=${TB3_TOOLS:-$HOME/tb3_tools}
MTX_VERSION=${MTX_VERSION:-latest}
mkdir -p "$D" && cd "$D"
if [ ! -x mediamtx ]; then
  if [ "$MTX_VERSION" = latest ]; then
    MTX_VERSION=$(curl -sL https://api.github.com/repos/bluenviron/mediamtx/releases/latest \
      | python3 -c "import sys, json; print(json.load(sys.stdin)['tag_name'])")
  fi
  echo "MediaMTX $MTX_VERSION 내려받기"
  curl -sL -o mtx.tar.gz \
    "https://github.com/bluenviron/mediamtx/releases/download/$MTX_VERSION/mediamtx_${MTX_VERSION}_linux_amd64.tar.gz"
  tar xzf mtx.tar.gz mediamtx mediamtx.yml && rm mtx.tar.gz
fi
# 관리 API 켜기 (시험 스크립트가 경로에 송출자가 붙었는지 확인). v1.x 설정은 'api: false', 예전 설정은 'api: no'
sed -i -E 's/^api: (no|false)$/api: yes/' mediamtx.yml
./mediamtx --version 2>/dev/null || true
if [ ! -x ffmpeg ]; then
  python3 -m pip install --user -q imageio-ffmpeg
  ln -sf "$(python3 -c 'import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())')" ffmpeg
fi
./ffmpeg -hide_banner -version | head -1
./ffmpeg -hide_banner -encoders 2>/dev/null | grep -q libx264 && echo "libx264 OK" || echo "libx264 없음: apt ffmpeg 를 쓰고 robot.yaml ffmpeg: ffmpeg"
