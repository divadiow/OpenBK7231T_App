"""Verify the final six-record image against SDK inputs and the linked ELF."""
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "tests"))
from test_pack import decode_records


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def verify(image, elf, sdk, wired, ota):
    records = decode_records(image.read_bytes())
    require([k for k, _ in records] == [0x40111, 0x40211, 0x40114, 0x40114, 0x40214, 0x40214],
            "wrong patch count, type or order")
    script = (sdk / "FW_Pack/PatchData.txt").read_text().splitlines()
    for idx, lines in enumerate((script[1:3], script[4:17])):
        expected = b"".join(struct.pack(">II", *(int(x, 0) for x in line.split(","))) for line in lines)
        require(records[idx][1] == expected, "SDK hardware patch mismatch")
    m0 = (sdk / "FW_Pack/opl1000_m0.bin").read_bytes()
    require(m0[0] == 2, "M0 segment count")
    pos = 1
    chunks = []
    for _ in range(2):
        n, = struct.unpack_from("<I", m0, pos)
        pos += 4
        chunks.append(m0[pos:pos+n])
        pos += n
    require(pos == len(m0), "M0 size mismatch")
    main, shm = [elf.with_name(elf.stem + suffix + ".bin").read_bytes() for suffix in ("_main", "_shm")]
    for (_, payload), addr, data in zip(records[2:], [0x4164a0, 0x80000400, 0x20608000, 0x8000c560],
                                        [main, shm] + chunks):
        require(payload == struct.pack(">I", addr) + data, "load address or code mismatch")
    sections = {}
    for line in subprocess.check_output(["arm-none-eabi-size", "-A", elf], text=True).splitlines():
        fields = line.split()
        if len(fields) == 3 and fields[1].isdigit() and fields[2].isdigit():
            sections[fields[0]] = tuple(map(int, fields[1:]))
    end = sum(sections[".bss"])
    require(sections[".entry"][1] == 0x4164a0 and end <= 0x440000, "IRAM bounds")
    require(0x4164a0 + len(main) <= sections[".bss"][1], "load overlaps BSS")
    require(sections[".shm_region"] == (len(shm), 0x80000400) and len(shm) <= 0x3c00, "SHM bounds")
    zero_size, zero_start = sections[".shm_zero"]
    used = zero_start + zero_size - 0x80000400
    require(zero_start >= 0x80000400 + len(shm) and used <= 0x3c00 and
            zero_start % 4 == zero_size % 4 == 0, "SHM zero bounds")
    symbols = subprocess.check_output(["arm-none-eabi-nm", elf], text=True)
    require("004164a0 T __Patch_EntryPoint" in symbols, "entry moved")
    for symbol in ("Main_AppInit_patch", "OPL_ReceiveOTA", "g_cfg", "mqtt_rx_buffer", "g_opl1000_http_req"):
        require(symbol in symbols, "missing " + symbol)
    from dual_slot import packages
    expected = packages(image.read_bytes(), (sdk/"FW_Pack/opl1000_ota_loader.bin").read_bytes())
    artifacts = {}
    for file, data in zip((wired, ota), expected):
        require(file.read_bytes() == data, "incorrect package " + file.name)
        artifacts[file.name] = {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
    return {"target": "OPL1000 A2", "power": "internal PMU", "rom": "A2 r3447", "hardware_tested": False,
            "format": "SDK dual slot, OBK2A2I1", "artifacts": artifacts, "slot_remaining": 0x39000-4-image.stat().st_size, "flash_required": 0x100000,
            "config_range_exclusive_end": [0xb0000, 0xb3000],
            "profile": ["STA", "serial setup", "HTTP OTA", "HTTP", "REST", "MQTT", "HA switch/number/binary_sensor", "GPIO", "PWM", "FIM"],
            "excluded": ["automatic rollback", "SoftAP", "ADC", "TuyaMCU", "TLS"],
            "image_bytes": image.stat().st_size, "sha256": hashlib.sha256(image.read_bytes()).hexdigest(),
            "iram_used": end - 0x4164a0, "iram_remaining": 0x440000-end,
            "shm_used": used, "shm_remaining": 0x3c00-used,
            "shm_loaded": len(shm), "shm_zeroed": zero_size,
            "record_payload_bytes": [len(p) for _, p in records]}


if __name__ == "__main__":
    print(json.dumps(verify(*map(Path, sys.argv[1:])), indent=2))
