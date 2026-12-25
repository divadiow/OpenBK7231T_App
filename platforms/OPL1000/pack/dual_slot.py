"""Build the wired bootstrap and the separate OpenBeken upload envelope."""
from pathlib import Path
import struct
import sys
from zlib import crc32
from ota_model import make_header

TAG = b"OBK2A2I1"
SIZE = 0x39000
CONFIG = 0xb0000
ID_OFFSET = 180 + 192


def packages(raw, loader):
    if len(loader) != 132 or crc32(loader) != 0xee7b3fe2:
        raise ValueError("unexpected A2 loader")
    if not 44900 + ID_OFFSET + 32 < len(raw) <= SIZE-4 or len(raw) % 4:
        raise ValueError("patch size outside slot")
    if crc32(raw[:160]) != 0xa798a21b or crc32(raw[-44900:]) != 0xe6feddc8:
        raise ValueError("wrong hardware table or internal PMU M0")
    identity = raw[ID_OFFSET:ID_OFFSET+32]
    if identity[:8] != TAG:
        raise ValueError("missing dual-slot OpenBeken identity")
    pos = 160
    for dest, limit in [(0x4164a0, 0x29b60), (0x80000400, 0x3c00)]:
        magic, kind, n, check, addr = struct.unpack_from(">5I", raw, pos)
        if (magic, kind, addr) != (0x50544348, 0x40114, dest) or not 4 < n <= limit+4 or n % 4:
            raise ValueError("invalid M3 record")
        end = pos + 16 + n
        if end+4 > len(raw) or check != sum(raw[pos:pos+12]) or \
                int.from_bytes(raw[end:end+4], "big") != sum(raw[pos+16:end]):
            raise ValueError("M3 checksum")
        pos = end+4
    if pos != len(raw)-44900:
        raise ValueError("wrong patch extent")
    ident = crc32(identity)
    meta = struct.pack("<8s5I", TAG, len(raw), crc32(raw), sum(raw), ident, CONFIG)
    meta += struct.pack("<I", crc32(meta))
    header = make_header(1000, 2, ident & 0xffff, 1, raw)
    wired = loader.ljust(0x3000, b"\xff") + (header+meta).ljust(0x2000, b"\xff") + raw
    # Include the erased PTCH end marker even at an exact sector boundary.
    wired = wired.ljust((len(wired)+4+4095) & ~4095, b"\xff")
    return wired, meta + raw


if __name__ == "__main__":
    raw, agent, prefix = sys.argv[1:]
    wired, ota = packages(Path(raw).read_bytes(), Path(agent).read_bytes())
    Path(prefix + "_WIRED.bin").write_bytes(wired)
    Path(prefix + "_OTA.ota").write_bytes(ota)
    print("Wired installation at zero:", len(wired), "bytes. HTTP OTA:", len(ota), "bytes")
