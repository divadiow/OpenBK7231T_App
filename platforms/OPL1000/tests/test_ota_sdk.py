"""Compile the pinned SDK selector against synthetic flash when cc is available."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_ota import ota_model

SDK_DEFAULT = Path(__file__).resolve().parents[3] / "sdk/OpenOPL1000"
SDK_SOURCE = Path(os.environ.get("OPL1000_SDK", SDK_DEFAULT)) / \
    "SDK/APS/middleware/netlink/mw_ota/mw_ota.c"


def extract_function(source, signature):
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 0
    for pos in range(opening, len(source)):
        if source[pos] == "{":
            depth += 1
        elif source[pos] == "}":
            depth -= 1
            if depth == 0:
                return source[start:pos + 1]
    raise AssertionError(f"unterminated SDK function {signature}")


class PinnedSdkSelectorTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("cc") and SDK_SOURCE.is_file(),
                         "requires cc and pinned OPL1000_SDK source (run from WSL)")
    def test_actual_sdk_header_sequence_and_slot_selection(self):
        source = SDK_SOURCE.read_text(encoding="utf-8")
        header_seq = extract_function(source, "uint16_t MwOta_HeaderSeqNumGet_impl(")
        boot_addr = extract_function(source, "uint8_t MwOta_BootAddrGet_impl(")
        harness = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define MW_OTA_OK 1
#define MW_OTA_FAIL 0
#define MW_OTA_SEQ_INVALID 0
#define MW_OTA_SEQ_START 1
#define MW_OTA_SEQ_END 0xfffe
#define MW_OTA_SIGNATURE 0x4f544173
#define SPI_IDX_0 0
typedef struct { uint32_t ulSignature; uint16_t uwProjectId, uwChipId, uwFirmwareId, uwSeqNum; uint32_t ulImageSize, ulImageSum, ulHeaderSum; } T_MwOtaFlashHeader;
typedef struct { uint32_t ulaHeaderAddr[2], ulaImageAddr[2], ulImageSize; } T_MwOtaLayoutInfo;
typedef int (*ReadFn)(int, uint32_t, uint32_t, uint32_t, uint8_t *);
static uint8_t flash[0x100000];
T_MwOtaLayoutInfo g_tMwOtaLayoutInfo = {{0x3000,0x4000},{0x5000,0x3e000},0x39000};
ReadFn g_tMwOtaReadFunc;
uint16_t (*MwOta_HeaderSeqNumGet)(T_MwOtaFlashHeader *);
static int read_flash(int spi, uint32_t addr, uint32_t off, uint32_t size, uint8_t *out) {
  (void)spi; if ((uint64_t)addr + off + size > sizeof(flash)) return 1;
  memcpy(out, flash + addr + off, size); return 0;
}
''' + header_seq + "\n" + boot_addr + r'''
int main(int argc, char **argv) {
  FILE *f; uint32_t address = 0;
  if (argc != 2 || !(f = fopen(argv[1], "rb"))) return 3;
  if (fread(flash, 1, sizeof(flash), f) != sizeof(flash)) return 4;
  fclose(f); g_tMwOtaReadFunc = read_flash;
  MwOta_HeaderSeqNumGet = MwOta_HeaderSeqNumGet_impl;
  if (MwOta_BootAddrGet_impl(&address) != MW_OTA_OK) return 5;
  printf("%x\n", address); return 0;
}
'''
        with tempfile.TemporaryDirectory() as work:
            work = Path(work)
            cfile, exe, dump = work / "selector.c", work / "selector", work / "flash.bin"
            cfile.write_text(harness, encoding="ascii")
            dump.write_bytes(ota_model.paired_fixture())
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            str(cfile), "-o", str(exe)], check=True)
            selected = subprocess.check_output([str(exe), str(dump)], text=True).strip()
            self.assertEqual(int(selected, 16), 0x3e000)
            wrapped = ota_model.apply_update(ota_model.paired_fixture(), b"WRAPPED" * 60,
                                             firmware=3)
            dump.write_bytes(wrapped)
            selected = subprocess.check_output([str(exe), str(dump)], text=True).strip()
            self.assertEqual(int(selected, 16), 0x5000)


if __name__ == "__main__":
    unittest.main()
