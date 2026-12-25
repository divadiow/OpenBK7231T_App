#!/usr/bin/env python3
"""Read-only inspector for the OPL1000 SDK's 1 MiB OTA flash layout.

This describes a raw SPI flash dump. It does not recognize the SDK's packed
download-tool / OTA transfer container as a raw flash image.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import struct
import sys

FLASH_SIZE = 0x100000
HEADER_ADDRS = (0x3000, 0x4000)
IMAGE_ADDRS = (0x5000, 0x3E000)
IMAGE_SIZE = 0x39000
HEADER = struct.Struct("<IHHHHIII")
SIGNATURE = 0x4F544173
SEQ_START = 1
SEQ_END = 0xFFFE


@dataclass(frozen=True)
class OtaHeader:
    address: int
    signature: int
    project: int
    chip: int
    firmware: int
    sequence: int
    image_size: int
    image_sum: int
    header_sum: int
    valid: bool
    reason: str


def byte_sum(data: bytes) -> int:
    return sum(data) & 0xFFFFFFFF


def parse_header(data: bytes, address: int) -> OtaHeader:
    if len(data) != HEADER.size:
        raise ValueError(f"header at 0x{address:x} is truncated ({len(data)}/{HEADER.size})")
    values = HEADER.unpack(data)
    signature, project, chip, firmware, sequence, image_size, image_sum, header_sum = values
    if signature != SIGNATURE:
        reason = "signature"
    elif byte_sum(data[:-4]) != header_sum:
        reason = "header checksum"
    elif sequence == 0:
        reason = "invalid sequence"
    else:
        reason = "valid header"
    return OtaHeader(address, signature, project, chip, firmware, sequence,
                     image_size, image_sum, header_sum, reason == "valid header", reason)


def sdk_select(headers: tuple[OtaHeader, OtaHeader]) -> int | None:
    """Model MwOta_BootAddrGet_impl's sequence selection, not image bootability."""
    a, b = (h.sequence if h.valid else 0 for h in headers)
    if a == 0 and b == 0:
        return None
    if a == 0:
        return IMAGE_ADDRS[1]
    if b == 0:
        return IMAGE_ADDRS[0]
    if a >= b:
        return IMAGE_ADDRS[0]
    if a == SEQ_START and b == SEQ_END:
        return IMAGE_ADDRS[0]
    return IMAGE_ADDRS[1]


def inspect(data: bytes, check_new_config=False) -> str:
    if len(data) < FLASH_SIZE:
        raise ValueError(f"raw flash dump is truncated: {len(data)} bytes; need at least 0x{FLASH_SIZE:x}")
    if len(data) != FLASH_SIZE:
        raise ValueError("expected exactly 1 MiB")
    occupied = data[0xb0000:0xb3000] != b"\xff" * 0x3000
    if check_new_config and occupied:
        raise ValueError("proposed config area occupied, preserve and identify contents")
    headers = tuple(parse_header(data[a:a + HEADER.size], a) for a in HEADER_ADDRS)
    selected = sdk_select(headers)
    lines = [f"raw flash bytes: 0x{len(data):x}",
             "layout: agent [0,0x3000), headers [0x3000,0x5000), slots "
             "[0x5000,0x3e000), [0x3e000,0x77000), system FIM [0x77000,0x80000), "
             "app FIM [0xb0000,0xb3000)"]
    lines.append("OpenBeken config: " + ("occupied, preserve contents" if occupied else "erased"))
    for i, h in enumerate(headers):
        if h.valid and (h.project, h.chip) != (1000, 2):
            lines.append(f"WARNING: header {i} unexpected project/chip")
        if h.valid and not 0 < h.image_size <= IMAGE_SIZE:
            lines.append(f"WARNING: header {i} size outside slot")
        lines.append(f"header {i}: addr=0x{h.address:05x} valid={str(h.valid).lower()} "
                     f"reason={h.reason} seq=0x{h.sequence:04x} project=0x{h.project:04x} "
                     f"chip=0x{h.chip:04x} firmware=0x{h.firmware:04x} "
                     f"size=0x{h.image_size:x} image_sum=0x{h.image_sum:08x}")
    lines.append("SDK selector: " + ("no valid OTA header" if selected is None else
                                    f"slot at 0x{selected:05x} (header-only selection)"))
    if selected is not None and 0 < headers[IMAGE_ADDRS.index(selected)].image_size <= IMAGE_SIZE:
        idx = IMAGE_ADDRS.index(selected)
        h = headers[idx]
        image = data[selected:selected + h.image_size]
        lines.append(f"selected image checksum: {'ok' if byte_sum(image) == h.image_sum else 'BAD'} "
                     f"(SDK byte-sum, {len(image)} bytes)")
    lines.append("NOTE: SDK boot selector validates header checksum and sequence only; it does not "
                 "check image checksum or startup health before selecting a slot.")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("flash_dump", type=Path, help="raw SPI flash dump, read only")
    parser.add_argument("--check-new-config", action="store_true", help="require erased config for a new installation only")
    args = parser.parse_args(argv)
    try:
        print(inspect(args.flash_dump.read_bytes(), args.check_new_config))
    except (OSError, ValueError) as exc:
        print(f"ota_inspect: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
