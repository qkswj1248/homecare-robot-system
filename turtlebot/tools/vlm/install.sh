#!/bin/bash
# llama.cpp(CUDA) 를 sudo 없이 빌드하고 Qwen3-VL-4B 를 받는다 (Ubuntu 22.04, 시연 노트북 기준).
#   bash tools/vlm/install.sh
# - 공식 미리 빌드 파일은 glibc 2.38(Ubuntu 24.04) 이 필요해 22.04 에서 안 돈다 → 소스 빌드
# - apt CUDA 툴킷은 sudo 필요 → NVIDIA 공식 pip 휠(CUDA 13.0: nvcc·런타임·cuBLAS·CCCL)을 ~/tb3_tools/cuda13 에 모아 씀
#   (CUDA 12 pip 휠에는 nvcc 본체가 없음. 드라이버 580 이상이면 CUDA 13.0 실행 가능)
set -e
LLAMA_TAG=${LLAMA_TAG:-b13494}
T=$HOME/tb3_tools; R=$T/cuda13/nvidia/cu13; M=$HOME/tb3_models/vlm
if [ ! -x $R/bin/nvcc ]; then
  pip install -q --target $T/cuda13 "nvidia-cuda-nvcc==13.0.88" "nvidia-cuda-runtime==13.0.96" "nvidia-cublas==13.0.2.14" \
      "nvidia-cuda-cccl==13.0.85" "nvidia-cuda-crt==13.0.*" "nvidia-nvvm==13.0.*" "nvidia-nvml-dev==13.0.87"
  (cd $R && ln -sfn lib lib64 && cd lib && for f in libcudart.so.13 libcublas.so.13 libcublasLt.so.13; do ln -sfn $f ${f%.13}; done)
  mkdir -p $R/targets/x86_64-linux && ln -sfn ../../include $R/targets/x86_64-linux/include && ln -sfn ../../lib $R/targets/x86_64-linux/lib
fi
$R/bin/nvcc --version | tail -1
if [ ! -x $T/llama.cpp/build/bin/llama-server ]; then
  rm -rf $T/llama.cpp
  git clone -q --depth 1 --branch $LLAMA_TAG https://github.com/ggml-org/llama.cpp $T/llama.cpp
  cd $T/llama.cpp
  PATH=$R/bin:$PATH cmake -B build -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=89 -DCMAKE_CUDA_COMPILER=$R/bin/nvcc \
      -DCUDAToolkit_ROOT=$R -DLLAMA_CURL=OFF -DLLAMA_BUILD_TESTS=OFF -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_EXE_LINKER_FLAGS="-Wl,-rpath-link,$R/lib -Wl,-rpath,$R/lib" \
      -DCMAKE_SHARED_LINKER_FLAGS="-Wl,-rpath-link,$R/lib -Wl,-rpath,$R/lib"
  PATH=$R/bin:$PATH cmake --build build -j"$(nproc)" --config Release --target llama-server llama-mtmd-cli
fi
mkdir -p $M
U=https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF/resolve/main
for f in Qwen3VL-4B-Instruct-Q4_K_M.gguf mmproj-Qwen3VL-4B-Instruct-Q8_0.gguf; do
  [ -s $M/$f ] || curl -fSL -o $M/$f "$U/$f"
done
ls -la $M
echo "설치 끝. 서버: bash tools/vlm/serve.sh start"
