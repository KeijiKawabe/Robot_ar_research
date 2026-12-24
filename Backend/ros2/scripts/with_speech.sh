#!/usr/bin/env bash
# WSL 側の GPU を使う。既に起動している場合はそのまま利用する。
set -eu
echo "音声テスト  http://localhost:8000/static/speech.html"
if [[ ${SPEECH:-auto} == 0 ]] || curl -fs --max-time 2 http://127.0.0.1:8001/health >/dev/null; then
    exec "$@"
fi
if [[ ! -x "$HOME/.venvs/robot-stt/bin/python" ]]; then
    echo "音声認識は未設定です。Backend/server/README.md を参照してください。"
    exec "$@"
fi
bash ../server/speech.sh &
speech_pid=$!
trap 'kill "$speech_pid" 2>/dev/null || true' EXIT
"$@"
