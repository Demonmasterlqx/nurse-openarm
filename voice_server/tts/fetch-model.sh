#!/usr/bin/env bash
set -euo pipefail

project=$(cd "$(dirname "$0")" && pwd)
revision=1939ad2a8e416c0acfeecc08a694d14ef25f2231
mirror_revision=6874c86e40d508f7527fa512b263b054a6b81aa8
root="$HOME/voice_data/tts"
release="$root/$revision"
url="https://modelscope.cn/models/onnx-community/Kokoro-82M-v1.0-ONNX/resolve/$mirror_revision"
mkdir -p "$release/cache"
cd "$release"
wait_for_load() {
    while ! awk '{exit !($1 < 3)}' /proc/loadavg; do sleep 5; done
}
while read -r digest file; do
    name=${file##*/}
    wait_for_load
    if [[ -f $name ]] && sha256sum -c --status <<< "$digest  $name"; then continue; fi
    curl -fLsS --retry 3 "$url/$file" -o "$name.part"
    sha256sum -c <<< "$digest  $name.part"
    mv "$name.part" "$name"
done < "$project/assets.sha256"
ln -sfnT "$revision" "$root/current"
