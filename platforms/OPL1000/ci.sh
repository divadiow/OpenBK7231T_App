#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export SOURCE_DATE_EPOCH=$(git log -1 --format=%ct)
export PYTHONDONTWRITEBYTECODE=1
sdk=sdk/OpenOPL1000
platform=platforms/OPL1000
out="$PWD/output/opl1000"
mkdir -p "$out"
git submodule update --init --depth=1 "$sdk"
test "$(git -C "$sdk" rev-parse HEAD)" = 8bd279476e628874894b6d810bfce13ab5761420
export OPL1000_SDK="$PWD/$sdk"
bash "$platform/tests/run.sh" 2>&1 | tee "$out/tests.txt"
make -sB -C "$platform" -j4 APP_VERSION=opl1000 BUILD_ID="$(git rev-parse --short=10 HEAD)"
base=OpenOPL1000_opl1000
elf="$platform/build/$base.elf"
export OPL1000_IMAGE="$platform/build/$base.ptch"
export OPL1000_WIRED="$out/${base}_WIRED.bin" OPL1000_OTA="$out/${base}_OTA.ota"
bash "$platform/tests/run.sh" --slot-only 2>&1 | tee -a "$out/tests.txt"
export OPL1000_ROM_AXF="$sdk/SDK/APS/targets/opl1000/Output/Objects/opl1000_rom_m3.axf"
OPL1000_ELF="$elf" /usr/bin/python3 -m unittest discover -s "$platform/tests/arm" -v 2>&1 | tee -a "$out/tests.txt"
python3 "$platform/verify.py" "$OPL1000_IMAGE" "$elf" "$sdk" "$OPL1000_WIRED" "$OPL1000_OTA" | tee "$out/manifest.json"
# Check reproducibility under an absolute SDK path and a new object directory.
make -sB -C "$platform" -j4 APP_VERSION=opl1000 BUILD_ID="$(git rev-parse --short=10 HEAD)" SDK_ROOT="$PWD/$sdk" \
    BUILD_DIR=build/repro OUTPUT_DIR=build/repro/out
for suffix in _WIRED.bin _OTA.ota; do
    cmp "$out/$base$suffix" "$platform/build/repro/out/$base$suffix"
done
echo "Two independent object directories and SDK paths produced identical firmware" >> "$out/tests.txt"
cp "$elf" "$platform/build/$base.map" "$platform/README.md" "$platform/OTA.md" "$out"
cat "$platform"/build/*.su | sort -k2,2nr > "$out/stack-frames.txt"
arm-none-eabi-size -A "$elf" > "$out/sections.txt"
arm-none-eabi-nm -S --size-sort "$elf" > "$out/symbols.txt"
{
    git rev-parse HEAD
    git -C "$sdk" rev-parse HEAD
    arm-none-eabi-gcc --version
    dpkg-query -W gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi
} > "$out/build.txt"
(cd "$out" && sha256sum ./*.ota ./*.bin ./*.elf ./*.map ./*.txt ./*.md ./*.json > SHA256SUMS)
