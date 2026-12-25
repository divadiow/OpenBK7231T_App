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
