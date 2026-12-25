#!/usr/bin/env bash
set -euo pipefail
repo_root="$(cd "$(dirname "$0")/../../../.." && pwd)"
scratch_dir="${TMPDIR:-/tmp}/opl1000-fim-test"
mkdir -p "$scratch_dir"
"${CC:-cc}" -std=c99 -Wall -Wextra -Werror \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$repo_root/platforms/OPL1000/tests/storage/stubs" \
    "$repo_root/platforms/OPL1000/tests/storage/test_fim_config.c" \
    -o "$scratch_dir/test_fim_config"
ASAN_OPTIONS=detect_leaks=1 "$scratch_dir/test_fim_config"

sdk_fim_dir="${OPL1000_SDK_FIM_DIR:-${OPL1000_SDK:-$repo_root/sdk/OpenOPL1000}/SDK/APS/middleware/netlink/mw_fim}"
if [[ -f "$sdk_fim_dir/mw_fim.c" ]]; then
    "${CC:-cc}" -std=c99 -Wall -Wextra -Werror \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$repo_root/platforms/OPL1000/tests/storage/sdk_stubs" \
        -I"$sdk_fim_dir" \
        "$repo_root/platforms/OPL1000/tests/storage/test_sdk_fim.c" \
        -o "$scratch_dir/test_sdk_fim"
    ASAN_OPTIONS=detect_leaks=1 "$scratch_dir/test_sdk_fim"
else
    echo "Missing pinned SDK mw_fim directory" >&2
    exit 1
fi

patch_dir="${OPL1000_SDK:-$repo_root/sdk/OpenOPL1000}/SDK/APS_PATCH/middleware/netlink/mw_fim"
"${CC:-cc}" -std=c99 -Wall -Wextra -Werror -DTEST_APS_PATCH -no-pie \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$repo_root/platforms/OPL1000/tests/storage/sdk_stubs" \
    -I"$sdk_fim_dir" -I"$patch_dir" \
    "$repo_root/platforms/OPL1000/tests/storage/test_sdk_fim.c" \
    -o "$scratch_dir/test_sdk_patch"
ASAN_OPTIONS=detect_leaks=1 "$scratch_dir/test_sdk_patch"
