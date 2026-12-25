#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
source "$HOME/.venvs/robot-stt/bin/activate"
libs=$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')/nvidia
export LD_LIBRARY_PATH="$libs/cublas/lib:$libs/cudnn/lib:$libs/cuda_nvrtc/lib:${LD_LIBRARY_PATH:-}"
if [[ -f "$HOME/.cache/robot-stt/turbo/model.bin" ]]; then
    export WHISPER_MODEL="${WHISPER_MODEL:-$HOME/.cache/robot-stt/turbo}"
fi
exec python -m uvicorn app.speech:app --host 127.0.0.1 --port 8001
