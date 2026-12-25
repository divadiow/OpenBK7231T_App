"""Offline NOR and OTA commit model for the pinned OPL1000 SDK.

This is a transparent model of MwOta_Prepare_impl/DataIn/DataFinish and the
boot header selector. It is not a model of ROM startup or a hardware recovery
route. The SDK sources remain the authority for behavior represented here.
"""

from __future__ import annotations

from dataclasses import dataclass

from ota_inspect import (FLASH_SIZE, HEADER, HEADER_ADDRS, IMAGE_ADDRS,
                         IMAGE_SIZE, SIGNATURE, byte_sum, parse_header,
                         sdk_select)

ERASE_SIZE = 0x1000


class PowerCut(RuntimeError):
    def __init__(self, message: str, flash: bytes):
        super().__init__(message)
        self.flash = flash


class NorFlash:
    def __init__(self, initial: bytes):
        if len(initial) != FLASH_SIZE:
            raise ValueError(f"flash must be exactly {FLASH_SIZE} bytes")
        self.data = bytearray(initial)

    def erase_sector(self, address: int) -> None:
        if address % ERASE_SIZE or not 0 <= address <= FLASH_SIZE - ERASE_SIZE:
            raise ValueError(f"unaligned/out-of-range erase at 0x{address:x}")
        self.data[address:address + ERASE_SIZE] = b"\xff" * ERASE_SIZE

    def erase_sector_prefix(self, address: int, count: int) -> None:
        if address % ERASE_SIZE or not 0 <= count <= ERASE_SIZE:
            raise ValueError("invalid partial sector erase")
        self.data[address:address + count] = b"\xff" * count

    def program(self, address: int, payload: bytes, count: int | None = None) -> None:
        if count is None:
            count = len(payload)
        if not 0 <= count <= len(payload) or address < 0 or address + count > FLASH_SIZE:
            raise ValueError("program range invalid")
        old = self.data[address:address + count]
        new = payload[:count]
        if any((before & after) != after for before, after in zip(old, new)):
            raise ValueError("NOR programming attempted a zero-to-one transition")
        self.data[address:address + count] = new


def make_header(project: int, chip: int, firmware: int, sequence: int,
                image: bytes) -> bytes:
    prefix = struct_pack_prefix(project, chip, firmware, sequence, len(image), byte_sum(image))
    return prefix + (byte_sum(prefix)).to_bytes(4, "little")


def struct_pack_prefix(project: int, chip: int, firmware: int, sequence: int,
                       image_size: int, image_sum: int) -> bytes:
    import struct
    return struct.pack("<IHHHHII", SIGNATURE, project, chip, firmware,
                       sequence, image_size, image_sum)


@dataclass(frozen=True)
class Slot:
    index: int
    sequence: int
    firmware: int
    payload: bytes


def paired_fixture() -> bytes:
    """Create a raw flash image with distinct old/new slot images and FIM sentinels."""
    flash = NorFlash(b"\xff" * FLASH_SIZE)
    flash.data[0x77000:0x80000] = b"S" * (0x9000)
    flash.data[0xb0000:0xb3000] = b"C" * (0x3000)
    old = b"OLD-A" * 37
    new = b"NEW-B" * 41
    flash.program(IMAGE_ADDRS[0], old)
    flash.program(IMAGE_ADDRS[1], new)
    # SDK wrap case: the new slot-1 image reaches 0xfffe. Its next update
    # commits sequence 1 to slot 0, the special case recognized by the SDK.
    flash.program(HEADER_ADDRS[0], make_header(0x1234, 0x100, 1, 0xFFFD, old))
    flash.program(HEADER_ADDRS[1], make_header(0x1234, 0x100, 2, 0xFFFE, new))
    return bytes(flash.data)


def apply_update(initial: bytes, image: bytes, firmware: int,
                 cut: tuple[str, int] | None = None,
                 expected_image_sum: int | None = None) -> bytes:
    """Apply SDK-shaped update to inactive slot; cut at (phase, byte/step).

    Phases: erase (step = operation count; supports 0 through 58), erase_partial
    (number of bytes erased in the inactive header sector), program
    (bytes programmed), verify (0 before / 1 after), commit (header bytes),
    first_boot (0 before / 1 after). Erase/header commit operations are atomic
    at sector/header granularity in this model; the caller can cut between
    erase operations and within flash program calls. Real brownout behavior
    inside one SDK/flash operation is device-specific and remains unverified.
    """
    if len(image) == 0 or len(image) > IMAGE_SIZE:
        raise ValueError("image size outside slot")
    flash = NorFlash(initial)
    headers = tuple(parse_header(flash.data[a:a + HEADER.size], a) for a in HEADER_ADDRS)
    active = sdk_select(headers)
    if active is None:
        raise ValueError("no active OTA slot")
    current_index = IMAGE_ADDRS.index(active)
    target_index = 1 - current_index
    target_header, target_image = HEADER_ADDRS[target_index], IMAGE_ADDRS[target_index]
    target_sequence = 1 if headers[current_index].sequence == 0xFFFE else headers[current_index].sequence + 1

    def hit(phase: str, step: int) -> None:
        if cut == (phase, step):
            raise PowerCut(f"power cut {phase}:{step}", bytes(flash.data))

    hit("erase", 0)
    if cut and cut[0] == "erase_partial":
        flash.erase_sector_prefix(target_header, cut[1])
        raise PowerCut(f"power cut erase_partial:{cut[1]}", bytes(flash.data))
    flash.erase_sector(target_header)
    for n, address in enumerate(range(target_image, target_image + IMAGE_SIZE, ERASE_SIZE), 1):
        hit("erase", n)
        flash.erase_sector(address)
    hit("erase", 58)

    hit("program", 0)
    # The SDK writes chunks; byte-prefix cuts represent any acknowledged prefix.
    programmed = 0
    chunk = 1024
    while programmed < len(image):
        end = min(len(image), programmed + chunk)
        if cut and cut[0] == "program" and programmed < cut[1] <= end:
            flash.program(target_image + programmed, image[programmed:end], cut[1] - programmed)
            raise PowerCut(f"power cut program:{cut[1]}", bytes(flash.data))
        flash.program(target_image + programmed, image[programmed:end])
        programmed = end

    hit("verify", 0)
    actual_sum = byte_sum(flash.data[target_image:target_image + len(image)])
    if actual_sum != byte_sum(image) or (expected_image_sum is not None and actual_sum != expected_image_sum):
        raise ValueError("post-write image checksum mismatch")
    hit("verify", 1)

    header = make_header(headers[current_index].project, headers[current_index].chip,
                         firmware, target_sequence, image)
    hit("commit", 0)
    # Model a torn metadata program as a prefix; checksum then rejects it unless
    # the whole header has landed.
    commit_count = cut[1] if cut and cut[0] == "commit" else len(header)
    flash.program(target_header, header, commit_count)
    if commit_count != len(header):
        raise PowerCut(f"power cut commit:{commit_count}", bytes(flash.data))
    hit("commit", len(header))
    hit("first_boot", 0)
    hit("first_boot", 1)
    return bytes(flash.data)


def selected_payload(flash: bytes) -> tuple[int | None, bytes | None]:
    headers = tuple(parse_header(flash[a:a + HEADER.size], a) for a in HEADER_ADDRS)
    address = sdk_select(headers)
    if address is None:
        return None, None
    h = headers[IMAGE_ADDRS.index(address)]
    return address, flash[address:address + h.image_size]
