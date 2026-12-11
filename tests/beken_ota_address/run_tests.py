#!/usr/bin/env python3
"""Regression checks for the outgoing OTA slot and the default N bootloader.

Compile the unchanged function text from the production C source; substitute
only the embedded SDK table lookup. No firmware or device is written.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import runpy
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SDK_PACK = ROOT / "sdk/beken_freertos_sdk/tools/beken_packager"


def actual_function() -> str:
    source = (ROOT / "src/hal/bk7231/hal_ota_bk7231.c").read_text()
    start = source.index("unsigned int HAL_Beken_OTAPartitionStart(void) {")
    # The following column-zero brace closes this top-level C function.
    end = source.index("\n}", start) + 2
    return source[start:end] + "\n"


def selected_default_n_bootloader() -> Path:
    """Run the actual wrapper's argument/default selection without packing.

    Stop at the external packager boundary after it writes its chosen config.
    All wrapper file writes happen in an isolated temporary directory.
    """
    wrapper = SDK_PACK / "beken_packager_wrapper"
    if not wrapper.exists():
        raise unittest.SkipTest("pinned Beken SDK is required for bootloader check")

    class PackagingBoundary(Exception):
        pass

    previous_cwd = Path.cwd()
    with tempfile.TemporaryDirectory(prefix="obk-packager-address-") as tmp:
        try:
            os.chdir(tmp)
            with patch.object(sys, "argv", [str(wrapper), "-i", "5", "-s", "0x200000"]), \
                    patch("os.system", side_effect=PackagingBoundary):
                try:
                    runpy.run_path(str(wrapper), run_name="__main__")
                except PackagingBoundary:
                    pass
            config = json.loads(Path("tmp.json").read_text())
        finally:
            os.chdir(previous_cwd)
    boots = [item["firmware"] for item in config["section"]
             if item["partition"] == "bootloader"]
    if len(boots) != 1:
        raise AssertionError(f"Expected one selected bootloader, got {boots}")
    return SDK_PACK / boots[0]


def bootloader_download_start(path: Path) -> int:
    """Read the bootloader's own FAL64 download record, not an SDK constant."""
    data = path.read_bytes()
    magic = struct.pack("<I", 0x45503130)
    offsets = []
    for pos in range(len(data) - 63):
        if data[pos:pos + 4] != magic:
            continue
        name = data[pos + 4:pos + 28].split(b"\0", 1)[0]
        flash = data[pos + 28:pos + 52].split(b"\0", 1)[0]
        if name == b"download" and flash == b"beken_onchip":
            offset, length, _ = struct.unpack_from("<III", data, pos + 52)
            if offset < 0x200000 and 0 < length <= 0x200000 - offset:
                offsets.append(offset)
    if len(offsets) != 1:
        raise AssertionError(f"Expected one valid FAL64 download record in {path.name}: {offsets}")
    return offsets[0]


class OTAAddressTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="obk-ota-address-")
        cls.addClassCleanup(cls.tmp.cleanup)
        build = Path(cls.tmp.name)
        (build / "production_function.inc").write_text(actual_function())
        cls.executables = {}
        for chip, macros in {
            "N_ALT": ["PLATFORM_BK7231N=1", "PLATFORM_BEKEN_NEW=1"],
            "N": ["PLATFORM_BK7231N=1", "PLATFORM_BEKEN_NEW=0"],
            "T_ALT": ["PLATFORM_BK7231N=0", "PLATFORM_BK7231T=1", "PLATFORM_BEKEN_NEW=1"],
            "BK7238": ["PLATFORM_BK7231N=0", "PLATFORM_BK7238=1", "PLATFORM_BEKEN_NEW=1"],
        }.items():
            exe = build / chip
            subprocess.run([os.environ.get("CC", "cc"), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                            *["-D" + macro for macro in macros], "-I", str(build),
                            str(HERE / "fixture.c"), "-o", str(exe)], check=True)
            cls.executables[chip] = exe

    def address(self, chip, start, length=0xA6000, missing=False):
        result = subprocess.run([str(self.executables[chip]), hex(start), hex(length),
                                 "missing" if missing else "present"],
                                check=True, capture_output=True, text=True)
        return int(result.stdout.strip(), 16)

    def test_default_n_upload_matches_packaged_bootloader(self):
        boot = selected_default_n_bootloader()
        boot_start = bootloader_download_start(boot)
        actual = self.address("N_ALT", 0x132000)
        self.assertEqual(actual, boot_start,
                         f"OTA upload {actual:#x} differs from {boot.name} download {boot_start:#x}")

    def test_n_alt_preserves_existing_default_bootloader_slot(self):
        self.assertEqual(self.address("N_ALT", 0x132000), 0x12A000)

    def test_n_standard_keeps_its_existing_slot(self):
        self.assertEqual(self.address("N", 0x12A000), 0x12A000)

    def test_n_missing_table_keeps_existing_default_bootloader_slot(self):
        self.assertEqual(self.address("N_ALT", 0, missing=True), 0x12A000)

    def test_n_empty_table_keeps_existing_default_bootloader_slot(self):
        self.assertEqual(self.address("N_ALT", 0x132000, length=0), 0x12A000)

    def test_t_keeps_its_sdk_ota_slot(self):
        self.assertEqual(self.address("T_ALT", 0x132000), 0x132000)

    def test_bk7238_2m_uses_its_sdk_ota_slot(self):
        self.assertEqual(self.address("BK7238", 0x132000, 0xAE000), 0x132000)

    def test_bk7238_4m_uses_its_sdk_ota_slot(self):
        self.assertEqual(self.address("BK7238", 0x286000, 0x15A000), 0x286000)

    def test_other_chip_missing_table_retains_2m_fallback(self):
        self.assertEqual(self.address("BK7238", 0, missing=True), 0x132000)

    def test_other_chip_empty_table_retains_2m_fallback(self):
        self.assertEqual(self.address("BK7238", 0x286000, length=0), 0x132000)


if __name__ == "__main__":
    unittest.main(verbosity=2)
