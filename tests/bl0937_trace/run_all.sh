#!/bin/sh
set -eu
trace_tests=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
sh "$trace_tests/run_core_tests.sh"
sh "$trace_tests/run_csv_tests.sh"
python3 "$trace_tests/run_http_tests.py"
python3 "$trace_tests/driver_parity.py"
python3 "$trace_tests/../bl0937_fix/run_tests.py"
