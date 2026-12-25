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

    def test_lost_lease_timer_schedules_worker_retry_on_associated_sta(self):
        # Simulate a worker that exited after DHCP, then a lease disappearing
        # without a disconnect event. osThreadCreate fails once so the actual
        # retry path must release the reservation and schedule another try.
        self.uc.mem_write(self.sym["g_secondsElapsed"], struct.pack("<I", 0))
        self.uc.mem_write(self.sym["g_associated"], b"\1")
        self.uc.mem_write(self.sym["g_haveIp"], b"\1")
        self.uc.mem_write(self.sym["g_lwipStarted"], b"\1")
        for name in ("netif_find", "dns_getserver", "sys_mutex_lock", "sys_mutex_unlock"):
            self.uc.mem_write(self.sym[name] & ~1, b"\x00\x20\x70\x47")
        self.uc.mem_write(self.sym["g_workerState"], b"\2")
        self.uc.mem_write(self.sym["g_workerExitObserved"], b"\1")
        self.uc.mem_write(self.sym["g_ip"], b"192.168.1.2\0".ljust(16, b"\0"))
        report_fn = self.sym["OPL_ReportMemory"] & ~1
        create_fn = 0x10006000
        self.uc.mem_write(self.sym["osThreadCreate"], struct.pack("<I", create_fn | 1))
        self.uc.mem_write(report_fn, b"\x70\x47")
        self.uc.mem_write(create_fn, b"\x00\x20\x70\x47")  # return NULL
        memory_reports = []

        def capture_report(uc, address, _size, _user):
            pointer = uc.reg_read(arm.UC_ARM_REG_R0)
            memory_reports.append(bytes(uc.mem_read(pointer, 32)).split(b"\0", 1)[0])

        self.uc.hook_add(arm.UC_HOOK_CODE, capture_report,
                         begin=report_fn, end=report_fn)

        self.call("HAL_WiFi_QuickTick", 1000)

        self.assertEqual(self.uc.mem_read(self.sym["g_associated"], 1), b"\1")
        self.assertEqual(self.uc.mem_read(self.sym["g_haveIp"], 1), b"\0")
        self.assertEqual(self.uc.mem_read(self.sym["g_workerState"], 1), b"\0")
        self.assertEqual(self.word("g_connectToWiFi"), 5)
        self.assertEqual(self.uc.mem_read(self.sym["g_ip"], 8), b"0.0.0.0\0")
        self.assertEqual(memory_reports, [b"dhcp_idle"])

    def test_active_worker_keeps_running_state_during_lease_loss(self):
        self.uc.mem_write(self.sym["g_secondsElapsed"], struct.pack("<I", 0))
        self.uc.mem_write(self.sym["g_associated"], b"\1")
        self.uc.mem_write(self.sym["g_haveIp"], b"\1")
        self.uc.mem_write(self.sym["g_lwipStarted"], b"\0")
        self.uc.mem_write(self.sym["g_workerState"], b"\1")

        self.call("HAL_WiFi_QuickTick", 1000)

        self.assertEqual(self.uc.mem_read(self.sym["g_workerState"], 1), b"\1")
        self.assertEqual(self.uc.mem_read(self.sym["g_associated"], 1), b"\1")
        self.assertEqual(self.uc.mem_read(self.sym["g_haveIp"], 1), b"\0")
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

@unittest.skipUnless(arm.ROM, "needs the local DW2 ROM for string functions")
class BrokerWire(arm.TargetImage):
    """Drive actual SDK PUBLISH parsing through OpenBeken channel routing."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        for key, value in list(cls.sym.items()):
            cls.sym.setdefault(key.split(".")[0], value)
        for key in ("addLogAdv", "xQueueGenericReceive", "xQueueGenericSend",
                    "sys_mutex_lock", "sys_mutex_unlock", "xQueueTakeMutexRecursive",
                    "xQueueGiveMutexRecursive"):
            address = cls.sym[key] & ~1
            if arm.ROM or address >= 0x400000:
                cls.uc.mem_write(address, b"\x01\x20\x70\x47")

    def setUp(self):
        super().setUp()
        self.client = 0x20002000
        self.uc.mem_write(self.sym["g_rx_mutex"], struct.pack("<I", 1))
        client_id = 0x20000240
        self.uc.mem_write(client_id, b"dev\0")
        self.call("CFG_SetMQTTClientId", client_id)
        self.call("MQTT_InitCallbacks")
        route = self.sym["slots"]
        callback, = struct.unpack("<I", self.uc.mem_read(route + 12, 4))
        self.assertEqual(callback, self.sym["channelSet"] | 1)
        self.write_publish_callbacks()

    def write_publish_callbacks(self):
        # Offsets verified from the pinned MQTT client definition and linked
        # target disassembly. rx_buffer starts at client + 236.
        self.uc.mem_write(self.client + 220, struct.pack("<I", 0))
        self.uc.mem_write(self.client + 224,
                          struct.pack("<I", self.sym["mqtt_incoming_data_cb"] | 1))
        self.uc.mem_write(self.client + 228,
                          struct.pack("<I", self.sym["mqtt_incoming_publish_cb"] | 1))

    def publish(self, topic, payload):
        encoded = topic.encode("ascii")
        variable = struct.pack(">H", len(encoded)) + encoded + payload
        packet = bytes((0x30, len(variable))) + variable
        self.uc.mem_write(self.client + 236, packet)
        self.uc.mem_write(self.client + 232, struct.pack("<I", len(packet)))
        self.call("mqtt_message_received", self.client, 2, len(variable), 0)

    def test_poll_waits_for_subscriptions_and_preserves_reconnect(self):
        def put(name, value):
            self.uc.mem_write(self.sym[name], struct.pack("<I", value))
        put("g_mutex", 1)
        put("mqtt_client", self.client)
        put("mqtt_initialised", 1)
        put("g_bHasWiFiConnected", 1)
        self.uc.mem_write(self.client + 10, b"\3")  # connected, no active session
        self.call("MQTT_RunEverySecondUpdate")
        self.assertEqual(self.result, 0)
        # OTA must suspend even a pending handshake, clear the connected
        # transport and leave the normal reconnect poll usable on abort.
        self.uc.mem_write(self.sym["sys_untimeout"] & ~1, b"\x70\x47")
        put("ota_status", 0)
        self.call("MQTT_RunEverySecondUpdate")
        self.assertEqual(self.result, 0)
        self.assertEqual(self.uc.mem_read(self.client + 10, 1), b"\0")
        put("ota_status", 0xffffffff)
        put("mqtt_reconnect", 5)
        put("g_bHasWiFiConnected", 0)
        self.call("MQTT_RunEverySecondUpdate")
        self.assertEqual(self.result, 0)
        self.assertEqual(self.uc.mem_read(self.sym["mqtt_reconnect"], 4), struct.pack("<I", 5))
        put("g_bHasWiFiConnected", 1)
        self.call("MQTT_RunEverySecondUpdate")
        self.assertEqual(self.result, 0)
        self.assertEqual(self.uc.mem_read(self.sym["mqtt_reconnect"], 4), struct.pack("<I", 4))

    def test_empty_and_nonempty_channel_publish(self):
        self.uc.mem_write(self.sym["g_enable_pins"], b"\1")
        self.uc.mem_write(self.sym["g_pwmFrequency"], struct.pack("<I", 500))
        self.call("PIN_SetPinChannelForPinIndex", 23, 1)
        self.call("PIN_SetPinRoleForPinIndex", 23, arm.TargetPinTest.pin_role_index(self, "PWM_n"))
        self.publish("dev/1/set", b"37")
        calls = self.call("MQTT_process_received")
        config = next(c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet")
        self.assertEqual(config[1:4], (1, 63, 500))
        # Empty retained /set packets must arrive and be ignored by channelSet.
        self.publish("dev/1/set", b"")
        self.assertEqual(self.result, 0)
        self.call("MQTT_process_received")
        self.assertEqual(self.result, 1)
        self.call("CHANNEL_Get", 1)
        self.assertEqual(self.result, 37)

        self.publish("dev/1/set", b"1")
        self.assertEqual(self.result, 0)
        self.call("MQTT_process_received")
        self.assertEqual(self.result, 1)
        self.call("CHANNEL_Get", 1)
        self.assertEqual(self.result, 1)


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
        self.call("CFG_Save_IfThereArePendingChanges")
        self.assertEqual(len(records), 1)
        # Simulate cold reinitialization of the guard alone, retaining the
        # pending snapshot to verify accounting. SDK reboot is tested in C.
        self.assertEqual(self.uc.mem_read(self.sym["oplFimState"], 1), b"\2")
        self.uc.mem_write(self.sym["oplFimState"], b"\0")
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
