"""A2 r3447 cold patch and SDK loader execution, with read-only SPI fixtures."""
import os
import struct
import sys
import unittest
from pathlib import Path
from unicorn import Uc, UcError, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                               UC_ARM_REG_R3, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP)
from test_target_pins import ROM, ELF, rom_bytes, symbols, elf_sections

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_pack import decode_records
from ota_model import make_header, apply_update

SDK = Path(os.environ.get("OPL1000_SDK", "sdk/OpenOPL1000"))
IMAGE = os.environ.get("OPL1000_IMAGE")
REGS = (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)
END = 0x1000f000


class Boot(unittest.TestCase):
    def word(self, addr):
        return struct.unpack("<I", self.uc.mem_read(addr, 4))[0]

    def write(self, addr, n):
        self.uc.mem_write(addr, struct.pack("<I", n))

    def call(self, addr, *args, end=END):
        for reg, n in zip(REGS, args):
            self.uc.reg_write(reg, n)
        self.uc.reg_write(UC_ARM_REG_LR, END | 1)
        self.uc.reg_write(UC_ARM_REG_SP, 0x2000fff0)
        try:
            self.uc.emu_start(addr | 1, end, count=12000000)
        except UcError as exc:
            self.fail(f"{addr:x} PC={self.uc.reg_read(UC_ARM_REG_PC):x} "
                      f"LR={self.uc.reg_read(UC_ARM_REG_LR):x} {exc}")
        self.assertEqual(self.uc.reg_read(UC_ARM_REG_PC), end)

    def setUp(self):
        self.image = Path(IMAGE).read_bytes()
        self.flash = bytearray(self.image.ljust(0x100000, b"\xff"))
        self.pages = []
        self.headers = []
        u = self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
        for address, size in [(0,0xc0000),(0x400000,0x50000),(0x80000000,0x10000),
                              (0x10000000,0x10000),(0x20000000,0x10000),(0x20600000,0x20000),(0x3000e000,0x1000)]:
            u.mem_map(address,size)
        u.mem_write(0,rom_bytes(ROM))
        self.call(0xee8, end=0xf00)  # __scatterload before main
        self.assertEqual(self.word(0x40ab88),0x4931)
        for addr in (0x1450,0x38428,0x37dc8,0x8ec8,0x3aa8c,0x9f3f0,0xa13e0,0x9e12c,symbols(ELF)["MwFim_PreInitCold"]):
            self.call(addr)
        # No physical reset, UART download request, tracer or flash access.
        for addr in (0x3b5e4,0x37c38,0x10000100,0x10000200,0x10000300):
            u.mem_write(addr,b"\x00\x20\x70\x47")
        self.warm = 0
        u.mem_write(0x135c,b"\x70\x47")
        def reset_cause(uc, pc, size, user):
            uc.reg_write(UC_ARM_REG_R0, self.warm)
        u.hook_add(UC_HOOK_CODE,reset_cause,begin=0x135c,end=0x135c)
        u.mem_write(0x10000400,b"\x01\x20\x70\x47")
        for cell, fn in ((0x400824,0x10000101),(0x40082c,0x10000201),
                         (0x400f08,0x10000301),(0x400858,0x10000401)):
            self.write(cell,fn)

        def spi(uc, pc, size, user):
            addr = uc.reg_read(UC_ARM_REG_R1)
            if pc == 0x10000100:
                dest, length = uc.reg_read(UC_ARM_REG_R3), 256
                self.pages.append(addr)
            else:
                dest = self.word(uc.reg_read(UC_ARM_REG_SP))
                length = uc.reg_read(UC_ARM_REG_R3)
                self.headers.append(addr)
            self.assertLessEqual(addr+length,len(self.flash))
            uc.mem_write(dest,bytes(self.flash[addr:addr+length]))
        for pc in (0x10000100,0x10000200):
            u.hook_add(UC_HOOK_CODE,spi,begin=pc,end=pc)

    def verify_payload(self):
        records = decode_records(self.image)
        for kind, payload in records[2:]:
            dest, = struct.unpack_from(">I",payload)
            self.assertEqual(bytes(self.uc.mem_read(dest,len(payload)-4)),payload[4:])
        self.assertEqual(self.word(0x400430),2)
        self.assertEqual(self.word(0x20600424),13)
        self.assertEqual(self.word(0x400200),0x8000)
        self.assertEqual(self.word(0x400000),0xb24ef00e)

    def run_application(self):
        sym = symbols(ELF)
        data, sections = elf_sections(ELF)
        for name, addr, size, off, kind in sections:
            if kind != 8 and name != "RET_REGION":
                self.assertEqual(bytes(self.uc.mem_read(addr,size)),data[off:off+size],name)
        bss, limit = sym["__bss_start__"], sym["__bss_end__"]
        shm, top = sym["__shm_zero_start__"], sym["__shm_region_end__"]
        self.uc.mem_write(bss,b"\xa5"*(limit-bss))
        self.uc.mem_write(shm,b"\xa5"*(top-shm))
        # Model the M3 remap comparator. The branch itself comes from flash.
        self.write(self.word(0x400200),self.word(0x400000))
        self.call(0x8000)
        self.assertEqual(self.word(sym["Sys_AppInit"]),sym["Main_AppInit_patch"]|1)
        self.assertEqual(bytes(self.uc.mem_read(shm,top-shm)),bytes(top-shm))
        self.assertEqual(bytes(self.uc.mem_read(sym["mqtt_rx_buffer"],4096)),bytes(4096))
        self.assertNotIn(0xa5, self.uc.mem_read(bss,16))
        for cell, fn in (("MwFim_FileWriteDo","MwFim_FileWriteDo_patch"),
                         ("MwFim_FileWrite","MwFim_FileWrite_patch")):
            self.assertEqual(self.word(sym[cell]), sym[fn] | 1)
        table = sym["g_OpenOPL1000FimGroupTable11"]
        self.assertEqual(self.word(table+4) >> 16,3584)
        self.assertEqual(self.word(table+20) >> 16,80)
        # Warm wake uses the same loaded code but must retain runtime data.
        self.uc.mem_write(sym["oplFimState"], b"\x02")
        self.warm = 1
        self.uc.mem_write(shm,b"\x5a"*4)
        self.uc.mem_write(bss,b"\x5a"*4)
        self.call(0x8000)
        self.assertEqual(self.uc.mem_read(sym["oplFimState"], 1), b"\x02")
        for start in (shm,bss):
            self.assertEqual(self.word(start),0x5a5a5a5a)

    def test_cold(self):
        self.call(0x168c,0,0x100000,0)
        self.verify_payload()
        self.run_application()

    def upgraded(self):
        # Both slots contain real OpenBeken patches. Use distinct metadata.
        loader = (SDK/"FW_Pack/opl1000_ota_loader.bin").read_bytes()
        self.assertLessEqual(len(loader),0x3000)
        initial = bytearray(loader.ljust(0x100000,b"\xff"))
        initial[0x3000:0x3018] = make_header(1000,2,1,1,self.image)
        initial[0x5000:0x5000+len(self.image)] = self.image
        initial[0xb0000:0xb3000] = b"C"*0x3000
        self.flash[:] = apply_update(bytes(initial),self.image,firmware=2)
        self.assertEqual(initial[0x77000:],self.flash[0x77000:])

    def test_torn_header_returns_to_openbeken_a(self):
        self.upgraded()
        self.flash[0x4014] ^= 1
        self.call(0x168c,0,0x100000,0)
        self.call(0x440000)
        self.assertIn(0x5000,self.pages)
        self.assertNotIn(0x3e000,self.pages)
        self.verify_payload()
        self.run_application()

    def test_corrupt_slot_no_fallback(self):
        self.upgraded()
        self.flash[0x3e000] ^= 1
        self.call(0x168c,0,0x100000,0)
        self.call(0x440000)
        self.assertIn(0x3e000,self.pages)
        self.assertNotIn(0x5000,self.pages)
        self.assertNotEqual(self.word(0x400000),0xb24ef00e)

    def test_loader(self):
        sample = (SDK/"Demo/OTA_WIFI/opl1000_ota.bin").read_bytes()
        self.assertTrue(sample.startswith((SDK/"FW_Pack/opl1000_ota_loader.bin").read_bytes()))
        self.upgraded()
        self.flash[0x4000:0x4018] = make_header(1000,2,4,2,self.image)
        self.flash[0x3e000:0x3e000+len(self.image)] = self.image
        self.call(0x168c,0,0x100000,0)
        self.assertEqual(self.word(0x400438),0x440001)
        self.call(0x440000)
        self.assertIn(0x3e000,self.pages)
        self.assertNotIn(0x5000,self.pages)
        self.verify_payload()
        self.run_application()


if __name__ == "__main__":
    unittest.main()
