#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
work=$(mktemp -d)
export TMPDIR="$work"
trap 'rm -rf -- "$work"' EXIT
for test in provision http_transport routes session opl1000_libc; do
    extra=()
    if [[ "$test" == opl1000_libc ]]; then
        extra=(-DOPENOPL1000_LIBC_HOST_TEST -I. opl1000_libc.c)
    fi
    cc -std=c11 -Wall -Wextra -Werror -g -no-pie -fsanitize=address,undefined \
        -fno-sanitize-recover=all -fno-omit-frame-pointer "${extra[@]}" "tests/test_$test.c" -o "$work/$test"
    ASAN_OPTIONS=detect_leaks=1 "$work/$test"
    echo "$test passed"
done
python3 tests/test_rx.py
bash tests/storage/run.sh
python3 -m unittest discover -s tests -p test_pack.py -v
python3 -m unittest discover -s tests -p 'test_ota*.py' -v
PYTHONPATH="../.." python3 -m unittest discover -s tests -p test_mqtt_patch.py -v
