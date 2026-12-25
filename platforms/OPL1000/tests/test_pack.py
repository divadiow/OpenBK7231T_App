"""Host regression tests for the Opulinks patch image packer."""

import hashlib
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

PACKER = Path(__file__).resolve().parents[1] / "pack" / "pack_opl1000.py"
sys.path.insert(0, str(PACKER.parent))
import pack_opl1000 as packer  # noqa: E402


def make_container(*segments):
    return bytes([len(segments)]) + b"".join(
        struct.pack("<I", len(segment)) + segment for segment in segments
    )


def decode_records(image):
    records = []
    offset = 0
    while offset < len(image):
        if len(image) - offset < 16:
            raise AssertionError("truncated header")
        header = image[offset : offset + 16]
        magic, kind, size, header_sum = struct.unpack(">IIII", header)
        if magic != packer.PATCH_MAGIC or header_sum != sum(header[:12]):
            raise AssertionError("invalid record header")
        end = offset + 16 + size
        if end + 4 > len(image):
            raise AssertionError("truncated payload")
        payload = image[offset + 16 : end]
        payload_sum = struct.unpack(">I", image[end : end + 4])[0]
        if payload_sum != sum(payload):
            raise AssertionError("invalid payload checksum")
        records.append((kind, payload))
        offset = end + 4
    return records


class PackTests(unittest.TestCase):
    def test_real_patch_data_layout_and_cli_image(self):
        patch_data = PACKER.parent / "PatchData.txt"
        blocks = packer.parse_patch_data(patch_data)
        self.assertEqual(len(blocks), 6)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            m0 = root / "m0.bin"
            main = root / "main.bin"
            shm = root / "shm.bin"
            script = root / "PatchData.txt"
            output = root / "firmware.bin"
            m0.write_bytes(make_container(b"entry", b"iram"))
            main.write_bytes(b"MAIN-IMAGE")
            shm.write_bytes(b"SHM-IMAGE")
            script.write_text(
                "4,HW,COLD,M3\n0x8000,0xB24EF00E\n"
                "4,CODE,COLD,M3\n0x004164a0,main.bin\n"
                "4,CODE,COLD,M3\n0x80000400,shm.bin\n"
                "4,CODE,COLD,M0\n0x20608000,ignored.bin\n"
                "4,CODE,COLD,M0\n0x8000C560,ignored2.bin\n",
                encoding="utf-8",
            )
            result = subprocess.run(
                [
                    sys.executable,
                    str(PACKER),
                    "--patch-data",
                    str(script),
                    "--m0-container",
                    str(m0),
                    "--output",
                    str(output),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, result.stderr)
            records = decode_records(output.read_bytes())
            self.assertEqual(len(records), 5)
            self.assertEqual(records[0][1], struct.pack(">II", 0x8000, 0xB24EF00E))
            self.assertEqual(records[1][1], struct.pack(">I", 0x004164A0) + b"MAIN-IMAGE")
            self.assertEqual(records[2][1], struct.pack(">I", 0x80000400) + b"SHM-IMAGE")
            self.assertEqual(records[3][1], struct.pack(">I", 0x20608000) + b"entry")
            self.assertEqual(records[4][1], struct.pack(">I", 0x8000C560) + b"iram")
            self.assertEqual(
                hashlib.sha256(output.read_bytes()).hexdigest(),
                hashlib.sha256(b"".join(packer.make_record(*record) for record in records)).hexdigest(),
            )

    def test_rejects_malformed_m0_containers(self):
        cases = [b"", b"\x00", b"\x01\x01", b"\x01\x04\x00\x00\x00x", b"\x01\x00\x00\x00\x00x"]
        for data in cases:
            with self.subTest(data=data), tempfile.TemporaryDirectory() as temporary:
                path = Path(temporary) / "m0.bin"
                path.write_bytes(data)
                with self.assertRaises(packer.PackError):
                    packer.read_m0_container(path)

    def test_rejects_record_count_mismatches_and_bad_code_blocks(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            script = root / "PatchData.txt"
            script.write_text("4,CODE,COLD,M0\n0x4000,image.bin\n", encoding="utf-8")
            blocks = packer.parse_patch_data(script)
            for segments in ((), (b"one", b"two")):
                with self.subTest(segments=segments):
                    with self.assertRaises(packer.PackError):
                        packer.build_image(blocks, script, list(segments))
            script.write_text("4,CODE,COLD,M3\n0x4000,a.bin\n0x5000,b.bin\n", encoding="utf-8")
            with self.assertRaisesRegex(packer.PackError, "exactly one"):
                packer.build_image(packer.parse_patch_data(script), script, None)
            script.write_text("4,CODE,COLD,M3\n0x4000,empty.bin\n", encoding="utf-8")
            (root / "empty.bin").write_bytes(b"")
            with self.assertRaisesRegex(packer.PackError, "empty"):
                packer.build_image(packer.parse_patch_data(script), script, None)

    def test_rejects_invalid_headers_and_numbers(self):
        with tempfile.TemporaryDirectory() as temporary:
            script = Path(temporary) / "PatchData.txt"
            for contents in (
                "4,HW,COLD,M3\n0x100000000,1\n",
                "4,HW,COLD,M3\n0x1000,not-a-number\n",
                "4,CODE,COLD,M3\n0x1000,image.bin\n0x2000,other.bin\n",
                "4,HW,COLD,M3\n",
            ):
                script.write_text(contents, encoding="utf-8")
                with self.subTest(contents=contents):
                    if contents == "4,HW,COLD,M3\n":
                        with self.assertRaisesRegex(packer.PackError, "no data"):
                            packer.parse_patch_data(script)
                        continue
                    blocks = packer.parse_patch_data(script)
                    with self.assertRaises(packer.PackError):
                        packer.build_image(blocks, script, None)


if __name__ == "__main__":
    unittest.main()
