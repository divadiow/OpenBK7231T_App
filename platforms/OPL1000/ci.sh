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
bash "$platform/tests/run.sh" 2>&1 | tee "$out/tests.txt"
make -s -C "$platform" -j4 APP_VERSION=opl1000
base=OpenOPL1000_opl1000
elf="$platform/build/$base.elf"
OPL1000_ELF="$elf" /usr/bin/python3 -m unittest discover -s "$platform/tests/arm" -v 2>&1 | tee -a "$out/tests.txt"
python3 "$platform/verify.py" "$out/$base.bin" "$elf" "$sdk" | tee "$out/manifest.json"
# Check reproducibility under an absolute SDK path and a new object directory.
make -s -C "$platform" -j4 APP_VERSION=opl1000 SDK_ROOT="$PWD/$sdk" \
    BUILD_DIR=build/repro OUTPUT_DIR=build/repro/out
cmp "$out/$base.bin" "$platform/build/repro/out/$base.bin"
echo "Two independent object directories and SDK paths produced identical firmware" >> "$out/tests.txt"
cp "$elf" "$platform/build/$base.map" "$out"
arm-none-eabi-size -A "$elf" > "$out/sections.txt"
arm-none-eabi-nm -S --size-sort "$elf" > "$out/symbols.txt"
{
    git rev-parse HEAD
    git -C "$sdk" rev-parse HEAD
    arm-none-eabi-gcc --version
    dpkg-query -W gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi
} > "$out/build.txt"
(cd "$out" && sha256sum ./* > SHA256SUMS)
