#!/usr/bin/env python3
"""Execute the actual OPL1000 patch entry point and inspect its SDK hooks."""
import os
import struct
import unittest

from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_SP)

from test_target_pins import ELF, elf_sections, symbols

RETURN = 0x1000F000


class TargetRuntimeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not ELF or not os.path.isfile(ELF):
            raise RuntimeError("set OPL1000_ELF to the linked target ELF")
        cls.data, cls.sections = elf_sections(ELF)
        cls.sym = symbols(ELF)
        for name, value in list(cls.sym.items()):
            cls.sym.setdefault(name.split(".")[0], value)

    def setUp(self):
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        self.uc.mem_map(0x00400000, 0x00100000)
        self.uc.mem_map(0x80000000, 0x00010000)
        self.uc.mem_map(0x10000000, 0x00010000)
        self.uc.mem_map(0x20000000, 0x00010000)
        self.uc.mem_map(0, 0xc0000)
        self.uc.mem_write(self.sym["Boot_CheckWarmBoot"] & ~1, b"\x00\x20\x70\x47")
        for _name, addr, size, off, kind in self.sections:
            if kind != 8:  # SHT_NOBITS sections are already zero-filled.
                self.uc.mem_write(addr, self.data[off:off + size])
        self.uc.mem_write(RETURN, b"\x00\xbe")
        self.events = []

        # Mock only vendor initialization and SRAM-bound functions. These
        # addresses are inside the target ELF and are replaced by Thumb bx lr.
        for name in ("SysInit_EntryPoint", "Sys_SetUnsuedSramEndBound"):
            self.uc.mem_write(self.sym[name], b"\x70\x47")

        def hook(uc, address, _size, _user):
            if address == self.sym["SysInit_EntryPoint"]:
                self.events.append(("sys_init",))
            elif address == self.sym["Sys_SetUnsuedSramEndBound"]:
                self.events.append(("sram_bound", uc.reg_read(UC_ARM_REG_R0)))
            elif address == RETURN:
                uc.emu_stop()

        self.uc.hook_add(UC_HOOK_CODE, hook)

    def run_entry(self):
        self.uc.reg_write(UC_ARM_REG_SP, 0x2000FFF0)
        self.uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
        self.uc.emu_start(self.sym["__Patch_EntryPoint"] | 1, RETURN + 2, count=30000)

    def read_pointer(self, name):
        return struct.unpack("<I", self.uc.mem_read(self.sym[name], 4))[0]

    def test_shm_clear_preserves_ipc_and_loaded_code(self):
        base = 0x80000000
        start = self.sym["__shm_zero_start__"]
        end = self.sym["__shm_region_end__"]
        self.assertGreaterEqual(start, base + 1024)
        self.assertLessEqual(end, base + 16384)
        self.uc.mem_write(base, bytes([0x5a]) * 1024)
        self.uc.mem_write(start, bytes([0xa5]) * (end - start + 4))
        before = bytes(self.uc.mem_read(base, start - base))
        self.run_entry()
        self.assertEqual(self.uc.reg_read(UC_ARM_REG_PC), RETURN)
        self.assertEqual(bytes(self.uc.mem_read(base, start - base)), before)
        self.assertEqual(bytes(self.uc.mem_read(start, end - start)), bytes(end - start))
        self.assertEqual(bytes(self.uc.mem_read(end, 4)), bytes([0xa5]) * 4)

    def test_entry_installs_expected_callbacks_and_sram_limit(self):
        self.run_entry()
        self.assertEqual(self.uc.reg_read(UC_ARM_REG_PC), RETURN)
        self.assertEqual(self.events, [("sys_init",), ("sram_bound", 0x00440000)])
        callback_pairs = (
            ("Hal_SysPinMuxAppInit", "Main_PinMuxUpdate"),
            ("MwFim_FlashLayoutUpdate", "Main_FlashLayoutUpdate"),
            ("Sys_MiscModulesInit", "Main_MiscModulesInit"),
            ("Sys_MiscDriverConfigSetup", "Main_MiscDriverConfigSetup"),
            ("Sys_ServiceInit", "Main_ServiceInitNoBle"),
            ("at_cmd_switch_uart1_dbguart", "Main_AtUartDbgUartSwitch"),
            ("Sys_AppInit", "Main_AppInit_patch"),
        )
        for pointer, function in callback_pairs:
            with self.subTest(pointer=pointer):
                self.assertEqual(self.read_pointer(pointer), self.sym[function] | 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
