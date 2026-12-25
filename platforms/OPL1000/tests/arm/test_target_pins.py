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
    pwm_result = 1  # HAL_PWM_RET_PASS in the pinned SDK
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
        cls.log_addr = cls.sym.get("addLogAdv")
        if cls.log_addr is not None:
            cls.uc.mem_write(cls.log_addr, b"\x70\x47")  # Keep the logger boundary inert in this fixture.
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
        cls.pin_roles = []
        role_table = cls.sym["htmlPinRoleNames"]
        for i in range(128):
            ptr, = struct.unpack("<I", cls.uc.mem_read(role_table + 4 * i, 4))
            if not ptr:
                break
            value = bytearray()
            for offset in range(64):
                char = cls.uc.mem_read(ptr + offset, 1)[0]
                if not char:
                    break
                value.append(char)
            role_name = bytes(value).decode("ascii")
            cls.pin_roles.append(role_name)
            if role_name == "error":
                break

    @classmethod
    def on_code(cls, uc, address, size, _):
        if address == RETURN:
            uc.emu_stop()
            return
        if address == cls.log_addr:
            cls.calls.append(("addLogAdv", *(uc.reg_read(r) for r in
                                              (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3))))
            return
        name = cls.by_addr.get(address)
        if name:
            cls.calls.append((name, *(uc.reg_read(r) for r in
                                      (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3))))
            if name == "Hal_Pwm_SimpleConfigSet":
                uc.reg_write(UC_ARM_REG_R0, cls.pwm_result)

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
        self.result = self.uc.reg_read(UC_ARM_REG_R0)
        return list(self.calls)


class PwmRegisters(TargetImage):
    def test_rom_pwm_registers_and_endpoints(self):
        # Literal addresses in A2 r3447 Hal_Pwm_SimpleConfigSet_impl.
        clock, pwm = struct.unpack("<II", self.uc.mem_read(0x6a4c, 8))
        self.assertEqual((clock, pwm), (0x40ab64, 0x3000f000))
        self.uc.mem_map(pwm, 4096)
        self.uc.mem_write(clock, struct.pack("<I", 22000000))
        for hz in (500, 1000):
            ticks = 22000000 // hz
            period = (ticks+510)//511
            total = ticks//period
            for i, duty in enumerate((0, 1, 50, 99, 100, 0)):
                self.call("Hal_Pwm_SimpleConfigSet_impl", 1 << i, duty, hz)
                self.assertEqual(self.result, 1)
                def reg(off):
                    return struct.unpack("<I", self.uc.mem_read(pwm + off + 4*i, 4))[0]
                bright = (total*duty+50)//100
                self.assertEqual(reg(4) >> 16, period)
                self.assertEqual(reg(28), ((total-bright) << 16) | bright)
                self.assertEqual(reg(52), period)
        before = bytes(self.uc.mem_read(pwm, 80))
        for duty, hz in [(101, 500), (50, 0), (50, 1)]:
            self.call("Hal_Pwm_SimpleConfigSet_impl", 1, duty, hz)
            self.assertEqual(self.result, 0)
            self.assertEqual(self.uc.mem_read(pwm, 80), before)


class TargetPinTest(TargetImage):
    def test_initial_output_valid_pins_and_exclusions(self):
        fn = "HAL_PIN_Setup_Output_Initial"
        for pin in [2, 11, 18, 19, 22, 23]:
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

    def f32(self, value):
        return struct.unpack("<I", struct.pack("<f", value))[0]

    def pin_role_index(self, name):
        for index, role_name in enumerate(self.pin_roles):
            if role_name.casefold() == name.casefold():
                return index
        if name == "NoSuchRole" or name == "Total_Options":
            return self.pin_roles.index("error")
        raise AssertionError("role is absent from htmlPinRoleNames: " + name)

    def cstring(self, address, limit=200):
        value = bytearray()
        for offset in range(limit):
            char = self.uc.mem_read(address + offset, 1)[0]
            if not char:
                break
            value.append(char)
        return value.decode("ascii", errors="replace")

    def set_pwm_result(self, value):
        type(self).pwm_result = value

    def test_opl_pwm_mapping_and_initial_physical_duty(self):
        for pin, index in [(23, 0), (22, 1), (21, 2), (20, 3), (19, 4), (18, 5)]:
            self.call("PIN_GetPWMIndexForPinIndex", pin)
            self.assertEqual(self.result, index)

        for pin, mask, pin_type in [(23, 1, 39), (22, 2, 40), (19, 16, 43), (18, 32, 44)]:
            for percent in (0, 1, 50, 99, 100):
                calls = self.call("HAL_PIN_PWM_StartInitial", pin, 1000,
                                  self.f32(percent), 1)
                config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
                self.assertEqual(config[1:4], (mask, percent, 1000))
                if percent == 0:
                    mux = next(c for c in calls if c[:3] == ("Hal_Pin_ConfigSet", pin, pin_type))
                    enable = next(c for c in calls if c[:2] == ("Hal_Pwm_Enable", mask))
                    self.assertLess(calls.index(config), calls.index(mux))
                    self.assertLess(calls.index(mux), calls.index(enable))

    def test_pwm_failure_stays_safe_and_update_retries_requested_frequency(self):
        self.set_pwm_result(0)
        calls = self.call("HAL_PIN_PWM_StartInitial", 23, 500, self.f32(100), 1)
        self.assertEqual([c[0] for c in calls].count("Hal_Pwm_Enable"), 0)
        self.assertEqual([c[0] for c in calls if c[0] == "Hal_Pin_ConfigSet"],
                         ["Hal_Pin_ConfigSet"])
        gpio = next(c for c in calls if c[0] == "Hal_Pin_ConfigSet")
        self.assertEqual(gpio[1:3], (23, 51))  # GPIO output high
        calls = self.call("HAL_PIN_PWM_Update", 23, self.f32(40))
        config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
        self.assertEqual(config[3], 500)  # Retry keeps the requested frequency.
        self.assertEqual([c[0] for c in calls].count("Hal_Pwm_Enable"), 0)
        output = self.call("HAL_PIN_SetOutputValue", 23, 0)
        self.assertEqual(output[0][0:3], ("Hal_Vic_GpioOutput", 23, 0))
        self.set_pwm_result(1)
        calls = self.call("HAL_PIN_PWM_Update", 23, self.f32(40))
        config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
        self.assertEqual(config[3], 500)
        self.assertIn("Hal_Pwm_Enable", [c[0] for c in calls])

    def test_release_relay(self):
        self.uc.mem_write(self.sym["g_enable_pins"], b"\x01")
        for name, off in (("Rel", 0), ("Rel_n", 1)):
            self.call("PIN_SetPinRoleForPinIndex", 4, self.pin_role_index(name))
            self.call("HAL_PIN_SetOutputValue", 4, 1-off)
            calls = self.call("PIN_SetPinRoleForPinIndex", 4, 0)
            self.assertEqual(calls[0][:3], ("Hal_Vic_GpioOutput", 4, off))

    def test_core_role_setter_uses_safe_inverted_pwm_start(self):
        inverted_pwm = self.pin_role_index("PWM_n")
        enable = self.sym.get("g_enable_pins")
        self.assertIsNotNone(enable)
        self.uc.mem_write(enable, b"\x01")
        frequency = self.sym.get("g_pwmFrequency")
        self.assertIsNotNone(frequency)
        self.uc.mem_write(frequency, struct.pack("<I", 500))
        self.call("PIN_OPLRoleAllowed", 23, inverted_pwm)
        self.assertEqual(self.result, 1)
        self.set_pwm_result(0)
        calls = self.call("PIN_SetPinRoleForPinIndex", 23, inverted_pwm)
        self.assertEqual([c[0] for c in calls].count("Hal_Pwm_Enable"), 0)
        self.assertTrue(any(c[0] == "addLogAdv" and
                            "pin held high" in self.cstring(c[3]) for c in calls))
        config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
        self.assertEqual(config[2:4], (100, 500))  # logical off and requested frequency
        safe = next(c for c in calls if c[:3] == ("Hal_Pin_ConfigSet", 23, 51))
        self.assertLess(calls.index(safe), calls.index(config))
        self.set_pwm_result(1)
        calls = self.call("HAL_PIN_PWM_Update", 23, self.f32(100))
        config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
        self.assertEqual(config[3], 500)
        self.assertIn("Hal_Pwm_Enable", [c[0] for c in calls])

        regular_pwm = self.pin_role_index("PWM")
        calls = self.call("PIN_SetPinRoleForPinIndex", 23, regular_pwm)
        self.assertEqual(calls[0][0], "Hal_Pwm_Disable")
        gpio_levels = [c[2] for c in calls if c[0] == "Hal_Pin_ConfigSet" and c[1] == 23]
        self.assertEqual(gpio_levels[:2], [51, 50])  # inverted safe high, then regular safe low

        digital_input = self.pin_role_index("dInput")
        calls = self.call("PIN_SetPinRoleForPinIndex", 23, digital_input)
        self.assertEqual(calls[0][0], "Hal_Pwm_Disable")
        self.assertIn(("Hal_Pin_ConfigSet", 23, 50), [c[:3] for c in calls])
        self.assertTrue(any(c[:3] == ("Hal_Pin_ConfigSet", 23, 49) for c in calls))

        counter = self.pin_role_index("Counter_f")
        calls = self.call("PIN_SetPinRoleForPinIndex", 23, counter)
        self.assertEqual([c[0] for c in calls], ["addLogAdv"])
        self.assertIn("keeping current role", self.cstring(calls[0][3]))
        self.call("PIN_GetPinRoleForPinIndex", 23)
        self.assertEqual(self.result, digital_input)

        self.set_pwm_result(1)
        self.call("PIN_SetPinRoleForPinIndex", 22, inverted_pwm)
        calls = self.call("PIN_SetPinRoleForPinIndex", 22, self.pin_role_index("Rel"))
        self.assertEqual(calls[0][0], "Hal_Pwm_Disable")
        levels = [c[2] for c in calls if c[0] == "Hal_Pin_ConfigSet" and c[1] == 22]
        self.assertEqual(levels[:2], [51, 50])  # safe high on stop, relay then low

        self.call("PIN_SetPinRoleForPinIndex", 19, inverted_pwm)
        calls = self.call("PIN_SetPinRoleForPinIndex", 19, 0)  # IOR_None disables PWM
        self.assertEqual(calls[0][0], "Hal_Pwm_Disable")
        self.assertTrue(any(c[:3] == ("Hal_Pin_ConfigSet", 19, 51) for c in calls))

    def test_opl_gpio_capability_and_role_rejection(self):
        general_role = self.pin_role_index("Rel")
        pwm_role = self.pin_role_index("PWM")
        for pin in range(24):
            self.call("PIN_OPLRoleAllowed", pin, general_role)
            self.assertEqual(self.result, int(2 <= pin <= 11 or pin in (18, 19, 22, 23)))
            self.call("PIN_OPLRoleAllowed", pin, pwm_role)
            self.assertEqual(self.result, int(pin in (18, 19, 22, 23)))
        enable = self.sym.get("g_enable_pins")
        self.assertIsNotNone(enable)
        self.uc.mem_write(enable, b"\x00")
        for role_name, pin in (("Rel", 12), ("Rel", 16), ("Rel", 20),
                               ("PWM", 17), ("Counter_f", 4), ("PWM", 4),
                               ("Total_Options", 4), ("NoSuchRole", 4)):
            role = self.pin_role_index(role_name)
            self.call("PIN_OPLRoleAllowed", pin, role)
            if role_name in ("Rel", "PWM", "Counter_f", "Total_Options", "NoSuchRole"):
                self.assertEqual(self.result, 0)
            self.call("PIN_SetPinRoleForPinIndex", pin, role)
            self.call("PIN_GetPinRoleForPinIndex", pin)
            actual = self.result
            if role_name in ("Rel", "PWM", "Counter_f", "Total_Options", "NoSuchRole"):
                self.assertEqual(actual, 0)  # IOR_None

    def test_pin_setup_sanitizes_invalid_stored_role(self):
        cfg = self.sym.get("g_cfg")
        enable = self.sym.get("g_enable_pins")
        self.assertIsNotNone(cfg)
        self.assertIsNotNone(enable)
        counter = self.pin_role_index("Counter_f")
        # mainConfig_t::pins.roles starts at the documented OPL1000 config offset 0x33e.
        self.uc.mem_write(cfg + 0x33E + 4, bytes((counter,)))
        self.uc.mem_write(enable, b"\x01")
        calls = self.call("PIN_SetupPins")
        self.assertTrue(any(c[0] == "addLogAdv" and
                            "restoring None" in self.cstring(c[3]) for c in calls))
        self.assertTrue(any(c[:3] == ("Hal_Pin_ConfigSet", 4, 49) for c in calls))
        self.call("PIN_GetPinRoleForPinIndex", 4)
        self.assertEqual(self.result, 0)

    @unittest.skipUnless(ROM, "OPL1000_ROM is needed to execute compiler arithmetic in the ROM")
    def test_pwm_duty_update_executes_real_rom_helpers(self):
        for percent, expected in [(-5, 0), (0, 0), (50, 50), (100, 100), (120, 100)]:
            value = struct.unpack("<I", struct.pack("<f", percent))[0]
            self.call("HAL_PIN_PWM_StartInitial", 23, 1000, self.f32(0), 0)
            calls = self.call("HAL_PIN_PWM_Update", 23, value)
            config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
            self.assertEqual(config[1:4], (1, expected, 1000))


if __name__ == "__main__":
    unittest.main(verbosity=2)
