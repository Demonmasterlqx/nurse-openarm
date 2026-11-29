#!/usr/bin/env bash
set -euo pipefail

manifest="$(dirname "$0")/models.lock"
store="$HOME/voice_data/stt"
export UV_CONCURRENT_BUILDS=1 UV_CONCURRENT_DOWNLOADS=2
mkdir -p "$store/releases"
exec 9>"$store/.prefetch.lock"
flock 9

stage=$(mktemp -d "$store/.prefetch.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
mkdir "$stage/snapshot"
cp "$manifest" "$stage/snapshot/models.lock"
version=$(sha256sum < "$stage/snapshot/models.lock" | cut -d ' ' -f 1)
release="releases/$version"
if [[ ! -d "$store/$release" ]]; then
    while read -r directory repo revision; do
        while ! awk '$1 < 3 { ok=1 } END { exit !ok }' /proc/loadavg; do sleep 10; done
        nice -n 19 uvx --from modelscope-hub==0.7.2 modelscope download "$repo" \
            --max-workers 1 --revision "$revision" --local-dir "$stage/snapshot/$directory"
    done < "$stage/snapshot/models.lock"
    mv "$stage/snapshot" "$store/$release"
fi

ln -s "$release" "$stage/models"
mv -Tf "$stage/models" "$store/models"
echo "$store/models -> $release"
