#!/usr/bin/env python3
"""Retain the original driver's independently calculated reproduction cases.

The current driver intentionally corrects those arithmetic bugs. Tests for its
behavior, trace-enabled/disabled parity and calibration are in bl0937_fix.
This historical reference still compiles the real pinned original functions;
it does not require the corrected working tree to reproduce the old errors.
"""
import hashlib
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile
import unittest

BASE = "323b861736eca4326628555fddfc488725346cc4"
BASE_DRIVER_SHA256 = "df96753b6ecbddb1427e57f348d5aa25dba14adc8844a8926c6341e707936bd4"
ROOT = Path(__file__).resolve().parents[2]
FIXTURE = Path(__file__).with_name("driver_parity_fixture.c")
DRIVER_PATH = "src/driver/drv_bl0937.c"
CALIBRATION_PATH = "src/driver/drv_pwrCal.c"


def extract_function(source, marker):
    start = source.index(marker)
    pos = source.index("{", start)
    depth = 0
    state = "code"
    while pos < len(source):
        ch = source[pos]
        nxt = source[pos + 1] if pos + 1 < len(source) else ""
        if state == "line":
            if ch == "\n":
                state = "code"
        elif state == "block":
            if ch == "*" and nxt == "/":
                state = "code"
                pos += 1
        elif state in ("string", "character"):
            if ch == "\\":
                pos += 1
            elif (state == "string" and ch == '"') or (state == "character" and ch == "'"):
                state = "code"
        elif ch == "/" and nxt == "/":
            state = "line"
            pos += 1
        elif ch == "/" and nxt == "*":
            state = "block"
            pos += 1
        elif ch == '"':
            state = "string"
        elif ch == "'":
            state = "character"
        elif ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return source[start:pos + 1]
        pos += 1
    raise ValueError("Unclosed function: " + marker)


def from_git(path):
    return subprocess.check_output(["git", "show", BASE + ":" + path], cwd=ROOT).decode("utf-8")


class OriginalDriverReproduction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory(prefix="bl0937_driver_parity_")
        cls.addClassCleanup(cls.temporary.cleanup)
        directory = Path(cls.temporary.name)
        compiler = shlex.split(os.environ.get("CC", "cc"))
        if not compiler or shutil.which(compiler[0]) is None:
            raise RuntimeError("Install a host C compiler or set CC; no tests were run")
        base_driver = from_git(DRIVER_PATH)
        if hashlib.sha256(base_driver.encode()).hexdigest() != BASE_DRIVER_SHA256:
            raise RuntimeError("Pinned baseline driver does not match expected source")
        base_calibration = from_git(CALIBRATION_PATH)
        fixture = FIXTURE.read_text()
        cls.executables = {}
        for name, driver, calibration, enabled, newer_beken in (
                ("base", base_driver, base_calibration, 1, 1),):
            driver_functions = "\n\n".join(extract_function(driver, marker) for marker in (
                "void HlwCf1Interrupt(", "void HlwCfInterrupt(", "void BL0937_Shutdown_Pins(",
                "void BL0937_Init_Pins(", "void BL0937_Init(", "void BL0937_RunEverySecond("))
            calibration_functions = "\n\n".join(extract_function(calibration, marker) for marker in (
                "static float Scale(", "void PwrCal_Scale("))
            source = fixture.replace("/* DRIVER_FUNCTIONS */", driver_functions).replace(
                "/* CALIBRATION_FUNCTIONS */", calibration_functions)
            c_file = directory / (name + ".c")
            c_file.write_text(source)
            executable = directory / (name + (".exe" if os.name == "nt" else ""))
            command = [*compiler, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                       "-Wno-unused-parameter", "-DENABLE_BL0937_TRACE=" + str(enabled),
                       "-DPLATFORM_BEKEN_NEW=" + str(newer_beken),
                       "-I", str(ROOT / "src/driver"), str(c_file), "-lm", "-o", str(executable)]
            subprocess.run(command, check=True)
            cls.executables[name] = executable

    def run_fixture(self, executable, mode):
        result = subprocess.run([str(self.executables[executable]), mode], text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        return result.stdout

    def test_original_matches_hand_derived_fixtures(self):
        self.run_fixture("base", "values")


if __name__ == "__main__":
    unittest.main(verbosity=2)
