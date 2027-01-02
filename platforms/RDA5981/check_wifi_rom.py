"""Local only. Supply the measured ROM dump and the directory from wifi_size.py."""
import hashlib
import hmac
from pathlib import Path
import struct
import sys
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC

rom = Path(sys.argv[1]).read_bytes()
if hashlib.sha256(rom).hexdigest() != "ca9b97c2a80a66ec70caabdc425c8bccc12696f64248860ee6309d11ee3a28d7":
    sys.exit("Different ROM, recheck entry points first")


def check(path):
    u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    u.mem_map(0, 65536)
    u.mem_write(0, rom)
    u.mem_map(0x100000, 0x20000)
    u.mem_map(0x18000000, 0x100000)
    with path.open("rb") as f:
        elf = ELFFile(f)
        for s in elf.iter_segments():
            if s["p_type"] == "PT_LOAD" and s["p_filesz"]:
                u.mem_write(s["p_vaddr"], s.data())
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
    buf, key, ptr, sizes, dst = 0x114000, 0x116000, 0x116100, 0x116200, 0x116300
    sp, stop = 0x11ff00, 0x117000
    tests = 0

    def call(name, expected, *args):
        nonlocal tests
        u.mem_write(dst, bytes(64))
        u.reg_write(UC_ARM_REG_SP, sp)
        u.reg_write(UC_ARM_REG_LR, stop | 1)
        for i, v in enumerate(args[:4]):
            u.reg_write(UC_ARM_REG_R0+i, v)
        for i, v in enumerate(args[4:]):
            u.mem_write(sp+4*i, struct.pack("<I", v))
        u.emu_start(symbols[name] | 1, stop, timeout=10000000)
        assert u.reg_read(UC_ARM_REG_PC) == stop and u.reg_read(UC_ARM_REG_SP) == sp
        assert u.mem_read(dst, len(expected)) == expected, (name, args)
        tests += 1

    for n in [0, 1, 3, 55, 56, 57, 63, 64, 65, 119, 120, 127, 128, 129, 255, 512, 1025]:
        data = bytes((i*17+n) % 256 for i in range(n))
        for off in range(4):
            p = buf + off
            u.mem_write(p, data + bytes(4))
            k = bytes(range([1, 16, 64, 80][off]))
            u.mem_write(key, k)
            for alg in ["md5", "sha1"]:
                for cut in [0, n//2, n]:
                    u.mem_write(ptr, struct.pack("<II", p, p+cut))
                    u.mem_write(sizes, struct.pack("<II", cut, n-cut))
                    call(alg+"_vector", hashlib.new(alg, data).digest(), 2, ptr, sizes, dst)
                call("hmac_"+alg, hmac.digest(k, data, alg), key, len(k), p, n, dst)

    u.mem_write(key, b"password\0")
    u.mem_write(buf, b"IEEE\0")
    expected = hashlib.pbkdf2_hmac("sha1", b"password", b"IEEE", 4096, 32)
    call("pbkdf2_sha1", expected, key, buf, 4, 4096, dst, 32)
    print(path.name, tests, "passed")


for variant in sys.argv[3:] or ["control", "md5", "sha1", "both"]:
    check(Path(sys.argv[2]) / (variant + ".elf"))
