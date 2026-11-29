#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [[ $DOWNLOAD_MODEL == true ]]; then
    nice -n 19 ./fetch-model.sh
fi
export TMPDIR="$HOME/voice_data/tts/current/cache"
export XDG_CACHE_HOME="$TMPDIR"
export HF_HOME="$TMPDIR/huggingface"
while ! awk '{exit !($1 < 3)}' /proc/loadavg; do sleep 5; done
if [[ $TTS_DEVICE == GPU && ! -f $HOME/voice_data/tts/current/model-gpu.onnx ]]; then
    nice -n 19 .venv/bin/python prepare_gpu.py "$HOME/voice_data/tts/current"
fi
exec .venv/bin/uvicorn server:create_app --factory --host 127.0.0.1 --port 8880
