#!/usr/bin/env python3
"""Execute real linked OPL1000 pin HAL code in Unicorn with SDK call hooks."""
import os
import hashlib
import shutil
import struct
import subprocess
import unittest

from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
                               UC_ARM_REG_SP)

ELF = os.environ.get("OPL1000_ELF")
ROM = os.environ.get("OPL1000_ROM") or os.environ.get("OPL1000_ROM_AXF")


def rom_bytes(path):
    """Read an A2 dump or the identical ROM load segment in the pinned SDK."""
    with open(path, "rb") as stream:
        image = stream.read()
    if image.startswith(b"\x7fELF\x01\x01"):
        phoff, = struct.unpack_from("<I", image, 28)
        stride, count = struct.unpack_from("<HH", image, 42)
        for i in range(count):
            kind, offset, vaddr, paddr, size = struct.unpack_from("<5I", image, phoff + i*stride)
            if kind == 1 and vaddr == paddr == 0 and size == 784696:
                image = image[offset:offset+size].ljust(0xc0000, b"\xff")
                break
    expected = "9558283ac5d1a794183e4be94e8e8ce9bd5f7b5398eaf02704f955ed0878007f"
    if hashlib.sha256(image).hexdigest() != expected:
        raise ValueError("unexpected OPL1000 A2 r3447 ROM")
    return image

NM = os.environ.get("ARM_NONE_EABI_NM", shutil.which("arm-none-eabi-nm"))
RETURN = 0x1000F000
STUBS = {"Hal_Pin_ConfigSet": 0x10000100,
         "Hal_Vic_GpioOutput": 0x10000200,
         "Hal_Vic_GpioInput": 0x10000300,
         "Hal_Pwm_Init": 0x10000400,
         "Hal_Pwm_ClockSourceSet": 0x10000500,
         "Hal_Pwm_SimpleConfigSet": 0x10000600,
         "Hal_Pwm_Enable": 0x10000700,
         "Hal_Pwm_Disable": 0x10000800}


def elf_sections(path):
    with open(path, "rb") as stream:
        data = stream.read()
    if data[:4] != b"\x7fELF" or data[4:6] != b"\x01\x01":
        raise AssertionError("expected little-endian ELF32")
    shoff = struct.unpack_from("<I", data, 32)[0]
    entsize, count, names_idx = struct.unpack_from("<HHH", data, 46)
    names_hdr = struct.unpack_from("<IIIIIIIIII", data, shoff + names_idx * entsize)
    names = data[names_hdr[4]:names_hdr[4] + names_hdr[5]]
    sections = []
    for i in range(count):
        h = struct.unpack_from("<IIIIIIIIII", data, shoff + i * entsize)
        name = names[h[0]:].split(b"\0", 1)[0].decode()
        if h[2] & 2 and h[3] and h[5]:
            sections.append((name, h[3], h[5], h[4], h[1]))
    return data, sections


def symbols(path):
    if not NM:
        raise RuntimeError("set ARM_NONE_EABI_NM or add arm-none-eabi-nm to PATH")
    out = subprocess.check_output([NM, path], text=True)
    return {name: int(addr, 16) for addr, _kind, name in
            (line.split(maxsplit=2) for line in out.splitlines() if len(line.split(maxsplit=2)) == 3)}


class TargetImage(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not ELF:
            raise RuntimeError("set OPL1000_ELF to the linked target ELF")
        cls.data, cls.sections = elf_sections(ELF)
        cls.sym = symbols(ELF)
        cls.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        if ROM:
            cls.uc.mem_map(0, 0x000C0000)
            cls.uc.mem_write(0, rom_bytes(ROM))
        cls.uc.mem_map(0x00400000, 0x00100000)
        cls.uc.mem_map(0x80000000, 0x00010000)
        cls.uc.mem_map(0x10000000, 0x00010000)
        cls.uc.mem_map(0x20000000, 0x00010000)
        for name, addr, size, off, kind in cls.sections:
            if kind != 8:  # SHT_NOBITS is zero-initialised by mem_map.
                cls.uc.mem_write(addr, cls.data[off:off + size])
        cls.calls = []
        cls.by_addr = {addr: name for name, addr in STUBS.items()}
        cls.uc.hook_add(UC_HOOK_CODE, cls.on_code)
        cls.uc.mem_write(RETURN, b"\x00\xbe")  # Thumb BKPT return sentinel.
        for name, addr in STUBS.items():
            cls.uc.mem_write(addr, b"\x70\x47")  # bx lr
            cell = cls.sym.get(name)
            if cell is None:
                raise AssertionError("ELF lacks SDK function pointer " + name)
            cls.uc.mem_write(cell, struct.pack("<I", addr | 1))
        cls.uc.mem_write(cls.sym["Hal_Pwm_Init"], struct.pack("<I", STUBS["Hal_Pwm_Init"] | 1))

    @classmethod
    def on_code(cls, uc, address, size, _):
        if address == RETURN:
            uc.emu_stop()
            return
        name = cls.by_addr.get(address)
        if name:
            cls.calls.append((name, *(uc.reg_read(r) for r in
                                      (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3))))

    def call(self, name, *args):
        self.calls.clear()
        for i, reg in enumerate((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)):
            self.uc.reg_write(reg, args[i] if i < len(args) else 0)
        self.uc.reg_write(UC_ARM_REG_SP, 0x2000FFF0)
        self.uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
        try:
            self.uc.emu_start(self.sym[name] | 1, RETURN + 2, count=1000000)
        except UcError as exc:
            raise AssertionError("{} trapped pc=0x{:08x} lr=0x{:08x}: {}".format(
                name, self.uc.reg_read(UC_ARM_REG_PC),
                self.uc.reg_read(UC_ARM_REG_LR), exc) +
                " pinptr=0x{:08x} pwm_init=0x{:08x}".format(
                    struct.unpack("<I", self.uc.mem_read(self.sym["Hal_Pin_ConfigSet"], 4))[0],
                    struct.unpack("<I", self.uc.mem_read(self.sym["Hal_Pwm_Init"], 4))[0])) from exc
        self.assertEqual(self.uc.reg_read(UC_ARM_REG_PC), RETURN)
        return list(self.calls)


class TargetPinTest(TargetImage):
    def test_initial_output_valid_pins_and_exclusions(self):
        fn = "HAL_PIN_Setup_Output_Initial"
        for pin in [2, 11, 16, 23]:
            for value, pin_type in [(0, 50), (1, 51)]:
                calls = self.call(fn, pin, value)
                self.assertEqual(calls[0][:4], ("Hal_Pin_ConfigSet", pin, pin_type, 0))
                self.assertEqual(len(calls), 1)
        for pin in [-1, 0, 1, 12, 15, 24, 32]:
            self.assertEqual(self.call(fn, pin, 1), [])

    def test_output_initial_level_then_runtime_toggle(self):
        self.call("HAL_PIN_Setup_Output_Initial", 4, 1)
        self.assertEqual(self.call("HAL_PIN_SetOutputValue", 4, 0)[0][:3],
                         ("Hal_Vic_GpioOutput", 4, 0))
        self.assertEqual(self.call("HAL_PIN_SetOutputValue", 4, 1)[0][:3],
                         ("Hal_Vic_GpioOutput", 4, 1))
        self.assertEqual(self.call("HAL_PIN_SetOutputValue", 14, 1), [])

    def test_pwm_dispatches_only_pwm_capable_pins(self):
        self.assertEqual(self.call("HAL_PIN_PWM_Update", 17, 50), [])

    @unittest.skipUnless(ROM, "OPL1000_ROM is needed to execute compiler arithmetic in the ROM")
    def test_pwm_duty_update_executes_real_rom_helpers(self):
        for percent, expected in [(-5, 0), (0, 0), (50, 50), (100, 100), (120, 100)]:
            value = struct.unpack("<I", struct.pack("<f", percent))[0]
            calls = self.call("HAL_PIN_PWM_Update", 23, value)
            config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
            self.assertEqual(config[1:4], (1, expected, 1000))


if __name__ == "__main__":
    unittest.main(verbosity=2)
