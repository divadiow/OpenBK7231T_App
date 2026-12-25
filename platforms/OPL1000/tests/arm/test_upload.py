"""Linked REST upload, simulated NOR, real A2 loader. No radio or physical flash."""
import os
import struct
import unittest
from pathlib import Path

import test_boot as boot
import test_target_pins as arm


class Upload(unittest.TestCase):
    def setUp(self):
        self.wired = Path(os.environ["OPL1000_WIRED"]).read_bytes()
        self.package = Path(os.environ["OPL1000_OTA"]).read_bytes()
        self.flash = bytearray(self.wired.ljust(0x77000, b"\xff") + b"D"*0x89000)
        self.sym = arm.symbols(arm.ELF)
        for name, addr in list(self.sym.items()):
            self.sym.setdefault(name.split(".")[0], addr)

    def cold(self, active):
        b = boot.Boot("test_loader")
        b.setUp()
        b.flash = self.flash
        b.call(0x168c, 0, 0x100000, 0)
        b.call(0x440000)
        self.assertIn((0x5000, 0x3e000)[active], b.pages)
        self.assertNotIn((0x3e000, 0x5000)[active], b.pages)
        b.verify_payload()
        b.run_application()

    def upload(self, active, data, fault=None):
        sym = self.sym
        rom = boot.Boot("test_loader")
        rom.setUp()
        u = rom.uc
        elf, sections = arm.elf_sections(arm.ELF)
        for name, addr, size, off, kind in sections:
            if kind != 8:
                u.mem_write(addr, elf[off:off+size])

        def put(addr, *values):
            u.mem_write(addr, struct.pack("<%dI" % len(values), *values))

        def word(addr):
            return struct.unpack("<I", u.mem_read(addr, 4))[0]

        hdr = 0x3000 + active * 4096
        for name in ("addLogAdv", "xTaskGetTickCount", "vTaskDelay"):
            u.mem_write(sym[name] & ~1, b"\x00\x20\x70\x47")
        out = bytearray()
        stream = (b"POST /api/ota HTTP/1.1\r\nHost: bench\r\nContent-Length: %d\r\n\r\n"
                  % (len(data) if fault == "wired" else len(self.package))) + data
        offset = 0
        actions = []
        initial_state = {"busy": 1, "storage": 2}.get(fault, 0)
        u.mem_write(sym["oplFimState"], bytes([initial_state]))
        base = (0x3e000, 0x5000)[active]
        target = (0x4000, 0x3000)[active]

        def boundary(uc, pc, size, name):
            nonlocal offset
            _, addr, n, length = [uc.reg_read(reg) for reg in boot.REGS]
            ret = 0
            if name == "lwip_recv":
                part = stream[offset:offset+min(n, 19 if offset < 50 else 149)]
                uc.mem_write(addr, part)
                ret = len(part)
                offset += ret
            elif name == "lwip_send":
                out.extend(uc.mem_read(addr, n))
                ret = n
            elif name == "Hal_Flash_AddrRead":
                dest = word(uc.reg_read(arm.UC_ARM_REG_SP))
                uc.mem_write(dest, bytes(self.flash[addr:addr+length]))
            else:
                erase = name.endswith("Erase")
                length = 4096 if erase else length
                self.assertTrue(target <= addr <= target+4096-length or
                                base <= addr <= base+0x39000-length)
                actions.append((addr,length))
                if erase:
                    self.assertEqual(addr % 4096, 0)
                    self.flash[addr:addr+length] = b"\xff"*length
                elif fault == "write" and addr == base+512:
                    ret = 1
                else:
                    self.assertLessEqual(addr%256+length, 256)
                    src = word(uc.reg_read(arm.UC_ARM_REG_SP))
                    chunk = uc.mem_read(src, length)
                    for i, v in enumerate(chunk):
                        self.flash[addr+i] &= v
                    if fault == "lost_ack" and addr == target:
                        ret = 1
            uc.reg_write(arm.UC_ARM_REG_R0, ret)

        for i, name in enumerate(("lwip_recv", "lwip_send", "Hal_Flash_AddrRead",
                                  "Hal_Flash_AddrProgram", "Hal_Flash_4KSectorAddrErase")):
            addr = sym[name] & ~1
            if i >= 2:
                addr = 0x10000100+i*16
                put(sym[name], addr | 1)
            u.mem_write(addr, b"\x70\x47")
            u.hook_add(arm.UC_HOOK_CODE, boundary, name, begin=addr, end=addr)
        # Run the SDK application-mode selector against both actual headers.
        put(0x20000080, 0x3000, 0x4000, 0x5000, 0x3e000, 0x39000)
        rom.call(sym["MwOta_Init_impl"], 0x20000080, 0)
        self.assertEqual(u.mem_read(sym["g_bMwOtaImageIdx"], 1), bytes([active]))
        self.assertEqual(u.mem_read(sym["g_tMwOtaCurrentHeaderInfo"], 24),
                         self.flash[hdr:hdr+24])
        # Register all three production routes using a bounded allocator stub.
        allocations = []
        def allocate(uc, pc, size, user):
            n = uc.reg_read(arm.UC_ARM_REG_R0)
            self.assertLessEqual(n, 64)
            allocations.append(n)
            uc.reg_write(arm.UC_ARM_REG_R0, 0x20000200+64*len(allocations))

        alloc = sym["__wrap_malloc"] & ~1
        u.mem_write(alloc, b"\x70\x47")
        u.hook_add(arm.UC_HOOK_CODE, allocate, begin=alloc, end=alloc)
        rom.call(sym["init_rest"])
        self.assertEqual(len(allocations), 6)
        for name in ("OPL_ReportMemory", "lwip_close"):
            u.mem_write(sym[name] & ~1, b"\x00\x20\x70\x47")
        put(sym["sock"], 3, 0, 0)
        u.reg_write(arm.UC_ARM_REG_R0, sym["sock"])
        u.reg_write(arm.UC_ARM_REG_LR, arm.RETURN|1)
        u.reg_write(arm.UC_ARM_REG_SP, 0x2000fff0)
        stack = 0x2000fff0-4096
        u.mem_write(stack, b"\xa5"*4096)
        try:
            u.emu_start(sym["tcp_client_process_sync"]|1, arm.RETURN, timeout=30000000)
        except arm.UcError as exc:
            self.fail(f"PC={u.reg_read(arm.UC_ARM_REG_PC):x} "
                      f"LR={u.reg_read(arm.UC_ARM_REG_LR):x} {exc}")
        self.assertEqual(u.reg_read(arm.UC_ARM_REG_PC), arm.RETURN)
        self.assertEqual(len(allocations), 6)
        self.frame = len(bytes(u.mem_read(stack,4096)).lstrip(b"\xa5"))
        self.assertLess(self.frame, 2048, "socket path stack use before SDK/RTOS overhead")
        self.assertEqual(word(sym["sock"]), 0xffffffff)
        self.assertEqual(self.flash[0x77000:], b"D"*0x89000)
        self.assertEqual(u.mem_read(sym["oplFimState"],1), bytes([initial_state]))
        self.assertEqual(word(sym["ota_status"]), 0xffffffff)
        self.assertEqual(word(sym["g_reset"]), 3 if fault is None else 0)
        if fault is None:
            self.assertIn(b"200 OK", out)
            self.assertEqual(actions[-1], (target,4))
        else:
            self.assertIn(b"400 OTA", out)
            if fault == "lost_ack":
                self.assertEqual(actions[-1], (target,4))
                self.assertIn(b"Restart", out)
            else:
                self.assertNotIn((target,4), actions)
            if initial_state or fault == "wired":
                self.assertFalse(actions)

    def test_metadata_and_storage(self):
        for fault in ("busy","storage","wired"):
            self.upload(0, self.wired if fault == "wired" else self.package, fault)
        self.upload(0, self.package, "lost_ack")
        self.cold(1)

    def test_alternating(self):
        self.cold(0)
        for active in (0,1,0):
            self.upload(active, self.package)
            self.cold(1-active)
        for at, seq in [(0x3000,0xfffd), (0x4000,0xfffe)]:
            struct.pack_into("<H", self.flash, at+10, seq)
            struct.pack_into("<I", self.flash, at+20, sum(self.flash[at:at+20]))
        self.cold(1)
        self.upload(1, self.package)
        self.assertEqual(self.flash[0x300a:0x300c], b"\x01\x00")
        self.cold(0)

    def test_failures(self):
        bad = bytearray(self.package)
        bad[-42] ^= 1
        for fault, data in [("interrupt",self.package[:9300]), ("write",self.package),
                            ("corrupt",bytes(bad))]:
            self.upload(0, data, fault)
            self.cold(0)
        self.upload(0, self.package)
        self.cold(1)

    def test_sector_boundary(self):
        from dual_slot import packages
        raw = bytearray(self.package[32:])
        n, = struct.unpack_from(">I", raw, 168)
        extra = 4096-len(raw)%4096
        raw[176+n:176+n] = bytes(extra)
        struct.pack_into(">I", raw, 168, n+extra)
        struct.pack_into(">I", raw, 172, sum(raw[160:172]))
        wired, self.package = packages(raw, self.wired[:132])
        self.assertEqual(wired[0x5000+len(raw):], b"\xff"*4096)
        end = 0x3e000 + len(raw)
        self.flash[end:end+160] = raw[:160]
        self.upload(0, self.package)
        self.assertEqual(self.flash[end:end+4], b"\xff"*4)
        b = boot.Boot("test_loader")
        b.setUp()
        b.flash, b.image = self.flash, raw
        b.call(0x168c, 0, 0x100000, 0)
        b.call(0x440000)
        b.verify_payload()

    def test_no_automatic_rollback(self):
        # A correctly checksummed test image whose Thumb entry loops forever.
        # It is constructed in RAM only and never exported as an artifact.
        from dual_slot import packages
        raw = bytearray(self.package[32:])
        n, = struct.unpack_from(">I", raw, 168)
        raw[180:182] = b"\xfe\xe7"
        struct.pack_into(">I", raw, 176+n, sum(raw[176:176+n]))
        _, stalled = packages(raw, self.wired[:132])
        self.upload(0, stalled)
        for _ in range(2):
            b = boot.Boot("test_loader")
            b.setUp()
            b.flash = self.flash
            b.call(0x168c, 0, 0x100000, 0)
            b.call(0x440000)
            self.assertIn(0x3e000, b.pages)
            b.write(b.word(0x400200), b.word(0x400000))
            b.uc.emu_start(0x8001, arm.RETURN, count=64)
            self.assertEqual(b.uc.reg_read(arm.UC_ARM_REG_PC), 0x4164a0)
