"""Run real M3 station event and MQTT input handlers, without hardware."""
import struct
import unittest
import test_target_pins as arm


class Network(arm.TargetImage):
    @classmethod
    def setUpClass(cls):
        # Reuse image loading. Stub kernel queues and logging at call boundaries.
        super().setUpClass()
        for key, value in list(cls.sym.items()):
            cls.sym.setdefault(key.split(".")[0], value)
        for key in ("addLogAdv", "xQueueGenericReceive", "xQueueGenericSend"):
            address = cls.sym[key] & ~1
            if arm.ROM or address >= 0x400000:
                cls.uc.mem_write(address, b"\x01\x20\x70\x47")
        cls.uc.mem_write(cls.sym["g_wifiStatusCallback"],
                         struct.pack("<I", cls.sym["Main_OnWiFiStatusChange"] | 1))

    def word(self, key):
        return struct.unpack("<I", self.uc.mem_read(self.sym[key], 4))[0]

    def test_repeated_station_events(self):
        event = "OpenOPL1000_WifiEventHandler"
        for i in range(500):
            self.call(event, 4, 0, 0)  # STA_CONNECTED before DHCP
            self.assertEqual(self.uc.mem_read(self.sym["g_associated"], 1), b"\1")
            self.assertEqual(self.word("g_connectToWiFi"), 120)
            self.call(event, 5 if i % 2 else 6, 0, 0)  # disconnect / auth failure
            self.call(event, 7, 0, 0)  # stale GOT_IP
            for name in ("g_associated", "g_haveIp", "g_lwipStarted"):
                self.assertEqual(self.uc.mem_read(self.sym[name], 1), b"\0")
            self.assertEqual(self.word("g_connectToWiFi"), 5)

    @unittest.skipUnless(arm.ROM, "needs the local DW2 ROM for string functions")
    def test_mqtt_fragments(self):
        self.uc.mem_write(self.sym["g_rx_mutex"], struct.pack("<I", 1))
        topic, data = 0x20000200, 0x20000400
        self.uc.mem_write(topic, b"dev/1/set\0")
        self.uc.mem_write(data, b"42")
        self.uc.mem_write(topic, b"dev\0")
        self.call("CFG_SetMQTTClientId", topic)
        self.call("MQTT_InitCallbacks")
        self.uc.mem_write(topic, b"dev/1/set\0")
        publish, fragment = "mqtt_incoming_publish_cb", "mqtt_incoming_data_cb"
        self.call(publish, 0, topic, 2048)
        self.call(fragment, 0, data, 1, 1)
        self.assertEqual(self.word("mqtt_rx_buffer_count"), 0)
        self.call(publish, 0, topic, 2)
        self.call(fragment, 0, data, 1, 0)
        # A new PUBLISH discards the interrupted frame.
        self.call(publish, 0, topic, 2)
        self.call(fragment, 0, data, 1, 0)
        self.call(fragment, 0, data+1, 1, 1)
        expected = b"\0\x09dev/1/set\0\x0242"
        self.assertEqual(self.word("mqtt_rx_buffer_count"), len(expected))
        self.assertEqual(self.uc.mem_read(self.sym["mqtt_rx_buffer"], len(expected)), expected)


@unittest.skipUnless(arm.ROM, "requires local ROM memcpy and CRC helpers")
class Configuration(arm.TargetImage):
    def test_failure_then_retry(self):
        for name in ("xQueueTakeMutexRecursive", "xQueueGiveMutexRecursive",
                     "vTaskSuspendAll", "xTaskResumeAll"):
            self.uc.mem_write(self.sym[name] & ~1, b"\x01\x20\x70\x47")
        self.uc.mem_write(self.sym["tracer_msg"], struct.pack("<I", 0x10001001))
        self.uc.mem_write(0x10001000, b"\x70\x47")
        self.uc.mem_write(self.sym["MwFim_FileWrite"], struct.pack("<I", 0x10002001))
        self.uc.mem_write(0x10002000, b"\x00\x20\x70\x47")
        records = []

        def capture(uc, addr, size, user):
            pointer = uc.reg_read(arm.UC_ARM_REG_R3)
            n = uc.reg_read(arm.UC_ARM_REG_R2)
            records.append((uc.reg_read(arm.UC_ARM_REG_R0), bytes(uc.mem_read(pointer, n))))

        self.uc.hook_add(arm.UC_HOOK_CODE, capture, begin=0x10002000, end=0x10002000)
        self.uc.mem_write(0x20001000, b"bench network\0")
        self.call("CFG_SetWiFiSSID", 0x20001000)
        dirty = self.sym["g_cfg_pendingChanges"]
        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertNotEqual(self.uc.mem_read(dirty, 4), bytes(4))
        self.uc.mem_write(0x10003000, b"\x01\x20\x70\x47")
        self.uc.mem_write(self.sym["MwFim_FileWrite"], struct.pack("<I", 0x10003001))
        self.uc.hook_add(arm.UC_HOOK_CODE, capture, begin=0x10003000, end=0x10003000)
        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(self.uc.mem_read(dirty, 4), bytes(4))
        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(len(records), 2)
        self.assertEqual(records[0], records[1])
        self.assertEqual(records[0][0], 0x01010001)
        self.assertEqual(len(records[0][1]), 3584)
        self.assertIn(b"bench network\0", records[0][1])


if __name__ == "__main__":
    unittest.main(verbosity=2)
