#!/usr/bin/env bash
set -euo pipefail

version=26.27.39122.11
root="$HOME/voice_data/tts/opencl-$version"
base=https://github.com/intel
mkdir -p "$root/debs" "$root/vendors"
cd "$root/debs"
lib="$root/usr/lib/x86_64-linux-gnu"
if [[ ! -f $root/vendors/intel.icd ]]; then
    while read -r digest path; do
        deb=${path##*/}
        if [[ ! -f $deb ]] || ! sha256sum -c --status <<< "$digest  $deb"; then
            curl -fLsS --retry 3 "$base/$path" -o "$deb.part"
            sha256sum -c <<< "$digest  $deb.part"
            mv "$deb.part" "$deb"
        fi
        dpkg-deb -x "$deb" "$root"
    done <<'PACKAGES'
6e447a783c99fb5634df298c135a81165be07db98672df96cdf413d22f3e6ac4 compute-runtime/releases/download/26.27.39122.11/intel-opencl-icd_26.27.39122.11-0_amd64.deb
6031a63d6e8a12ce61c14efc15f2c8e727061286e3820b8594e6d00615e04d54 compute-runtime/releases/download/26.27.39122.11/libigdgmm12_22.10.0_amd64.deb
3dbcbe4e716d62e9bd43a4a476d724cf772b4581dbcdd096d70df382e7ccad7e intel-graphics-compiler/releases/download/v2.38.2/intel-igc-core-2_2.38.2+22051_amd64.deb
e265d191590efd5491bfbbd148c144fdd40aea51e0b57f8651130d2da20b8186 intel-graphics-compiler/releases/download/v2.38.2/intel-igc-opencl-2_2.38.2+22051_amd64.deb
PACKAGES
    printf '%s\n' "$lib/intel-opencl/libigdrcl.so" > "$root/vendors/intel.icd"
fi
printf 'LD_LIBRARY_PATH=%s:%s\nOCL_ICD_VENDORS=%s\n' \
    "$lib" "$root/usr/local/lib" "$root/vendors" > "$HOME/voice_data/tts/opencl.env"
