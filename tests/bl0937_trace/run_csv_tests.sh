#!/bin/sh
set -eu
trace_root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
trace_tmp=$(mktemp -d)
trap 'rm -rf "$trace_tmp"' EXIT HUP INT TERM
cc -std=c11 -Wall -Wextra -Werror -O2 -I"$trace_root/src/driver" \
	"$trace_root/src/driver/drv_bl0937_trace_csv.c" \
	"$trace_root/tests/bl0937_trace/test_csv.c" -o "$trace_tmp/test_csv"
"$trace_tmp/test_csv"
