#!/bin/bash
# VLM 서버(llama-server, Qwen3-VL-4B) 켜기·끄기. 로봇 노드는 vlm_url(기본 http://127.0.0.1:8090)로 묻는다.
#   bash tools/vlm/serve.sh start      # 백그라운드로 켜고 준비될 때까지 기다림 (로그 ~/tb3_real_out/ros_logs/vlm.log)
#   bash tools/vlm/serve.sh status     # 살아 있는지 + VRAM
#   bash tools/vlm/serve.sh stop
#   bash tools/vlm/serve.sh fg         # 앞에서 실행 (로그 바로 보기)
# VRAM 이 모자라면 (계획서 4절 순서): CTX=2048 → MMPROJ_CPU=1 → MODEL=<2B gguf> → 관제 PC 에서 실행(HOST=0.0.0.0)
T=$HOME/tb3_tools; R=$T/cuda13/nvidia/cu13; M=$HOME/tb3_models/vlm
BIN=$T/llama.cpp/build/bin/llama-server
MODEL=${MODEL:-$M/Qwen3VL-4B-Instruct-Q4_K_M.gguf}
MMPROJ=${MMPROJ:-$M/mmproj-Qwen3VL-4B-Instruct-Q8_0.gguf}
HOST=${HOST:-127.0.0.1}; PORT=${PORT:-8090}; CTX=${CTX:-4096}
L=${TB3_REAL_OUT:-$HOME/tb3_real_out}/ros_logs; mkdir -p $L
export LD_LIBRARY_PATH=$R/lib:$LD_LIBRARY_PATH
ARGS=(-m "$MODEL" --mmproj "$MMPROJ" -ngl 99 -c "$CTX" --host "$HOST" --port "$PORT" -np 1 --no-webui)
[ "${MMPROJ_CPU:-0}" = 1 ] && ARGS+=(--no-mmproj-offload)

vram() { nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader 2>/dev/null; }
up() { curl -s -m 2 "http://127.0.0.1:$PORT/health" | grep -q '"ok"'; }

case "$1" in
  start)
    if up; then echo "이미 실행 중 (:$PORT)"; exit 0; fi
    setsid nohup "$BIN" "${ARGS[@]}" > $L/vlm.log 2>&1 < /dev/null & echo $! > $L/vlm.pid
    for i in $(seq 1 60); do up && break; sleep 1; kill -0 $(cat $L/vlm.pid) 2>/dev/null || break; done
    if up; then echo "VLM 준비 (:$PORT, ctx $CTX). VRAM $(vram)"; else echo "실패 → tail $L/vlm.log"; tail -5 $L/vlm.log; exit 1; fi ;;
  fg)     exec "$BIN" "${ARGS[@]}" ;;
  status) up && echo "실행 중 (:$PORT). VRAM $(vram)" || { echo "꺼져 있음"; exit 1; } ;;
  stop)   [ -f $L/vlm.pid ] && kill $(cat $L/vlm.pid) 2>/dev/null; rm -f $L/vlm.pid; echo "정지" ;;
  *)      sed -n '2,8p' "$0" ;;
esac
