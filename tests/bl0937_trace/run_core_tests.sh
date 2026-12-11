#!/bin/sh
set -eu
trace_root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
trace_tmp=$(mktemp -d)
trap 'rm -rf "$trace_tmp"' EXIT HUP INT TERM
"${CC:-cc}" -std=c99 -Wall -Wextra -Werror -pedantic -O2 \
	"$trace_root/src/driver/drv_bl0937_trace_core.c" \
	"$trace_root/tests/bl0937_trace/test_core.c" -lm -o "$trace_tmp/test_core"
"$trace_tmp/test_core"
