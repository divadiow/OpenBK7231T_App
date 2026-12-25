"""Run real OPL1000 config edit/save code in the linked target image."""
import struct
import unittest
import test_target_pins as arm


@unittest.skipUnless(arm.ROM, "requires the local A2 ROM for target string/CRC helpers")
class ConfigurationEdits(arm.TargetImage):
    def setUp(self):
        # ROM queue functions return successful recursive-lock operations. The
        # linked target config code and FIM adapter remain real ARM code.
        for address, code in ((0xAFB1A, b"\x01\x20\x70\x47"),
                              (0xAFA44, b"\x70\x47"),
                              (0x9D2D8, b"\x70\x47"),
                              (0xB005C, b"\x70\x47")):
            self.uc.mem_write(address, code)
        self.uc.mem_write(self.sym["tracer_msg"], struct.pack("<I", 0x10001001))
        self.uc.mem_write(0x10001000, b"\x70\x47")
        self.write_stub = 0x10002000
        self.uc.mem_write(self.write_stub, b"\x01\x20\x70\x47")  # MW_FIM_OK
        self.uc.mem_write(self.sym["MwFim_FileWrite"], struct.pack("<I", self.write_stub | 1))
        self.records = []
        self.inject_offset = None
        self.uc.hook_add(arm.UC_HOOK_CODE, self.capture_write,
                         begin=self.write_stub, end=self.write_stub)
        self.uc.mem_write(self.sym["g_cfg_pendingChanges"], bytes(4))

    def capture_write(self, uc, _address, _size, _user):
        pointer = uc.reg_read(arm.UC_ARM_REG_R3)
        size = uc.reg_read(arm.UC_ARM_REG_R2)
        self.records.append((uc.reg_read(arm.UC_ARM_REG_R0),
                             bytes(uc.mem_read(pointer, size))))
        if self.inject_offset is not None:
            live = self.sym["g_cfg"] + self.inject_offset
            uc.mem_write(live, b"new-network\0")
            dirty = self.sym["g_cfg_pendingChanges"]
            pending = struct.unpack("<I", uc.mem_read(dirty, 4))[0]
            uc.mem_write(dirty, struct.pack("<I", pending + 1))
            self.inject_offset = None

    def write_string(self, address, value):
        self.uc.mem_write(address, value.encode() + b"\0")

    def test_edit_arriving_during_fim_write_remains_pending(self):
        ssid = 0x20001200
        self.write_string(ssid, "first-network")
        self.call("CFG_SetWiFiSSID", ssid)
        config = bytes(self.uc.mem_read(self.sym["g_cfg"], 3584))
        self.inject_offset = config.index(b"first-network\0")

        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(len(self.records), 1)
        self.assertIn(b"first-network\0", self.records[0][1])
        self.assertNotIn(b"new-network\0", self.records[0][1])
        self.assertEqual(struct.unpack("<I", self.uc.mem_read(
            self.sym["g_cfg_pendingChanges"], 4))[0], 1)

        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(len(self.records), 2)
        self.assertIn(b"new-network\0", self.records[1][1])
        self.assertEqual(struct.unpack("<I", self.uc.mem_read(
            self.sym["g_cfg_pendingChanges"], 4))[0], 0)

    def test_nested_edits_defer_save_until_outermost_end(self):
        ssid, password = 0x20001000, 0x20001100
        self.write_string(ssid, "review-network")
        self.write_string(password, "persistent-test-pass")

        self.call("OPL_BeginEdit")
        self.assertEqual(self.result, 1)
        self.call("OPL_BeginEdit")
        self.assertEqual(self.result, 1)
        self.call("CFG_SetWiFiSSID", ssid)
        self.call("CFG_SetWiFiPass", password)

        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(self.records, [])
        self.call("OPL_EndEdit")
        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(self.records, [])

        self.call("OPL_EndEdit")
        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(len(self.records), 1)
        file_id, data = self.records[0]
        self.assertEqual(file_id, 0x01010001)
        self.assertEqual(len(data), 3584)
        self.assertIn(b"review-network\0", data)
        self.assertIn(b"persistent-test-pass\0", data)
        self.assertEqual(struct.unpack_from("<I", self.uc.mem_read(
            self.sym["g_cfg_pendingChanges"], 4))[0], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
