#!/usr/bin/env python3
"""Compile the real endpoint with host substitutes for SDK and HTTP boundaries."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
wrapper = (root / "src/driver/drv_bl0937_trace.c").read_text()
wrapper = re.sub(r'^\s*#include\s+"[^"]+"\s*$', '', wrapper, flags=re.M)
fixture = (Path(__file__).parent / "http_fixture.c").read_text()
with tempfile.TemporaryDirectory(prefix="bl0937-http-") as temp:
    source = Path(temp) / "test_http.c"
    binary = Path(temp) / "test_http"
    source.write_text(fixture.replace("/* INSERT_PRODUCTION_WRAPPER */", wrapper))
    subprocess.run([
        "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-O2",
        "-I" + str(root / "src/driver"), "-I" + str(root / "src/httpserver"),
        str(source), str(root / "src/driver/drv_bl0937_trace_core.c"),
        str(root / "src/driver/drv_bl0937_trace_csv.c"), "-lm", "-o", str(binary),
    ], check=True)
    subprocess.run([str(binary)], check=True)
