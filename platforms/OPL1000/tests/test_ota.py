from pathlib import Path
import sys
import unittest

PACK = Path(__file__).parents[1] / "pack"
sys.path.insert(0, str(PACK))
import ota_inspect
import ota_model


class OtaLayoutTests(unittest.TestCase):
    def test_paired_fixture_is_distinguishable_and_wrap_selects_sdk_slot(self):
        flash = ota_model.paired_fixture()
        self.assertEqual(ota_model.selected_payload(flash),
                         (ota_inspect.IMAGE_ADDRS[1], b"NEW-B" * 41))
        self.assertEqual(flash[0x77000:0x80000], b"S" * 0x9000)
        self.assertEqual(flash[0xb0000:0xb3000], b"C" * 0x3000)
        report = ota_inspect.inspect(flash)
        self.assertIn("seq=0xfffd", report)
        self.assertIn("seq=0xfffe", report)
        self.assertIn("selector", report.lower())

    def test_first_install_check_and_slot_bounds(self):
        data = bytearray(ota_model.paired_fixture())
        with self.assertRaisesRegex(ValueError, "occupied"):
            ota_inspect.inspect(data, True)
        data[0xb0000:0xb3000] = b"\xff" * 0x3000
        data[0x4000:0x4018] = ota_model.make_header(999, 1, 4, 0xfffe, b"X" * 0x39001)
        report = ota_inspect.inspect(data, True)
        self.assertIn("outside slot", report)
        self.assertIn("unexpected project/chip", report)
        self.assertNotIn("selected image checksum", report)

    def test_header_corruption_and_empty_headers(self):
        flash = bytearray(ota_model.paired_fixture())
        flash[ota_inspect.HEADER_ADDRS[0] + 4] ^= 1
        self.assertEqual(ota_model.selected_payload(bytes(flash)),
                         (ota_inspect.IMAGE_ADDRS[1], b"NEW-B" * 41))
        blank = b"\xff" * ota_inspect.FLASH_SIZE
        self.assertEqual(ota_model.selected_payload(blank), (None, None))
        with self.assertRaisesRegex(ValueError, "truncated"):
            ota_inspect.inspect(blank[:-1])

    def test_partial_program_exact_prefix(self):
        initial = ota_model.paired_fixture()
        for n in (1, 1023, 1024, 1025, 2047):
            with self.assertRaises(ota_model.PowerCut) as cut:
                ota_model.apply_update(initial, b"P"*2048, firmware=3, cut=("program", n))
            self.assertEqual(cut.exception.flash[0x5000:0x5800], b"P"*n + b"\xff"*(2048-n))
            self.assertEqual(cut.exception.flash[0x77000:], initial[0x77000:])

    def test_nor_rejects_zero_to_one_and_unaligned_erase(self):
        flash = ota_model.NorFlash(b"\xff" * ota_inspect.FLASH_SIZE)
        flash.program(0x100, b"\x00")
        with self.assertRaisesRegex(ValueError, "zero-to-one"):
            flash.program(0x100, b"\xff")
        with self.assertRaisesRegex(ValueError, "unaligned"):
            flash.erase_sector(0x101)

    def test_update_cut_points_keep_old_header_until_new_commit(self):
        initial = ota_model.paired_fixture()
        new_image = b"UPDATE-C" * 230
        # New slot image is written to the inactive slot after SDK wrap handling.
        cuts = [("erase", 0), ("erase_partial", 1), ("erase_partial", 2048),
                ("erase", 1), ("erase", 57), ("erase", 58),
                ("program", 0), ("program", 1024), ("verify", 0), ("verify", 1),
                ("commit", 0), ("commit", 1), ("commit", ota_inspect.HEADER.size - 1)]
        for cut in cuts:
            with self.subTest(cut=cut):
                with self.assertRaises(ota_model.PowerCut):
                    ota_model.apply_update(initial, new_image, firmware=3, cut=cut)
        # Every interruption above occurs before a complete valid new header.
        for cut in cuts:
            clone = initial
            try:
                result = ota_model.apply_update(clone, new_image, firmware=3, cut=cut)
            except ota_model.PowerCut as stopped:
                result = stopped.flash
            self.assertEqual(ota_model.selected_payload(result),
                             (ota_inspect.IMAGE_ADDRS[1], b"NEW-B" * 41))

    def test_complete_commit_preserves_configuration_and_selects_new_image(self):
        initial = ota_model.paired_fixture()
        updated = ota_model.apply_update(initial, b"GOOD-D" * 47, firmware=3)
        self.assertEqual(ota_model.selected_payload(updated),
                         (ota_inspect.IMAGE_ADDRS[0], b"GOOD-D" * 47))
        self.assertEqual(updated[0x77000:0x80000], initial[0x77000:0x80000])
        self.assertEqual(updated[0xb0000:0xb3000], initial[0xb0000:0xb3000])

    def test_invalid_and_incompatible_metadata_and_oversize_payload(self):
        # Header parser exposes IDs but the SDK selector itself does not check
        # them against the running device; compatibility must be an external gate.
        header = ota_inspect.parse_header(
            ota_model.make_header(0x9999, 0x8888, 7, 1, b"x"), 0x3000)
        self.assertTrue(header.valid)
        self.assertEqual((header.project, header.chip), (0x9999, 0x8888))
        with self.assertRaisesRegex(ValueError, "outside slot"):
            ota_model.apply_update(ota_model.paired_fixture(),
                                   b"x" * (ota_inspect.IMAGE_SIZE + 1), firmware=8)
        broken = bytearray(ota_model.paired_fixture())
        broken[0x3000:0x3018] = b"\xff" * 24
        self.assertEqual(ota_model.selected_payload(bytes(broken))[0],
                         ota_inspect.IMAGE_ADDRS[1])

    def test_checksum_failure_never_commits_new_header(self):
        initial = ota_model.paired_fixture()
        with self.assertRaisesRegex(ValueError, "checksum"):
            ota_model.apply_update(initial, b"CORRUPT" * 200, firmware=9,
                                   expected_image_sum=0)
        self.assertEqual(ota_model.selected_payload(initial),
                         (ota_inspect.IMAGE_ADDRS[1], b"NEW-B" * 41))

    def test_power_cut_after_commit_and_during_first_boot_selects_new_slot(self):
        initial = ota_model.paired_fixture()
        image = b"BOOT-UNCERTAIN" * 90
        for cut in (("commit", ota_inspect.HEADER.size), ("first_boot", 0),
                    ("first_boot", 1)):
            with self.subTest(cut=cut):
                with self.assertRaises(ota_model.PowerCut) as stopped:
                    ota_model.apply_update(initial, image, firmware=10, cut=cut)
                # Metadata has committed. The selector chooses the new slot,
                # with no SDK-provided first-boot rollback state.
                self.assertEqual(ota_model.selected_payload(stopped.exception.flash),
                                 (ota_inspect.IMAGE_ADDRS[0], image))

    def test_selector_does_not_prove_startup_or_fallback(self):
        initial = ota_model.paired_fixture()
        updated = ota_model.apply_update(initial, b"STARTUP-FAIL" * 190, firmware=3)
        # Selection is header sequence only: a checksummed image that fails
        # application startup still remains selected on every modeled reboot.
        for _ in range(3):
            self.assertEqual(ota_model.selected_payload(updated)[0], ota_inspect.IMAGE_ADDRS[0])


if __name__ == "__main__":
    unittest.main()
