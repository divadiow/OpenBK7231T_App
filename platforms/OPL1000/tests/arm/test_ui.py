"""Render linked HTTP pages, intercepting only the socket and kernel boundaries."""
import json
import struct
import unittest
import test_target_pins as arm


class UI(arm.TargetImage):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        for k, v in list(cls.sym.items()):
            cls.sym.setdefault(k.split(".")[0], v)
        for name in ("xQueueTakeMutexRecursive", "xQueueGiveMutexRecursive", "addLogAdv",
                     "xTaskGetCurrentTaskHandle", "MQTT_IsReady", "WiFI_GetMacAddress"):
            cls.uc.mem_write(cls.sym[name] & ~1, b"\x01\x20\x70\x47")
        cls.uc.mem_write(cls.sym["xTaskGetTickCount"] & ~1, b"\x00\x20\x70\x47")
        cls.out = bytearray()
        cls.sent = []

        def send(uc, pc, size, user):
            n = min(79, uc.reg_read(arm.UC_ARM_REG_R2))
            cls.out.extend(uc.mem_read(uc.reg_read(arm.UC_ARM_REG_R1), n))
            uc.reg_write(arm.UC_ARM_REG_R0, n)

        def publish(uc, pc, size, user):
            def string(reg):
                return bytes(uc.mem_read(uc.reg_read(reg), 384)).split(b"\0")[0].decode()
            body = string(arm.UC_ARM_REG_R3)
            cls.sent.append((string(arm.UC_ARM_REG_R2), json.loads(body) if body else None))
            uc.reg_write(arm.UC_ARM_REG_R0, 4 if len(cls.sent) == 1 else 0)

        for name, fn in (("lwip_send", send), ("MQTT_PublishTopicToClient", publish)):
            addr = cls.sym[name] & ~1
            cls.uc.mem_write(addr, b"\x70\x47")
            cls.uc.hook_add(arm.UC_HOOK_CODE, fn, begin=addr, end=addr)

    def test_discovery(self):
        self.uc.mem_write(0x20002000, b"test_node\0")
        self.call("CFG_SetMQTTClientId", 0x20002000)
        for pin, ch, role in [(22, 1, "Rel"), (23, 2, "PWM")]:
            self.call("PIN_SetPinChannelForPinIndex", pin, ch)
            self.call("PIN_SetPinRoleForPinIndex", pin, arm.TargetPinTest.pin_role_index(self, role))
        self.assertIn(b'type=range', self.page(b"index").replace(b'"',b'').replace(b"'",b""))
        self.call("discoveryStart", 0)
        for count in (1, 2, 3, 3):
            self.call("OPL_DiscoveryTick")
            self.assertEqual(len(self.sent), count)
        self.assertEqual(self.sent[0], self.sent[1])
        self.assertEqual(self.sent[0][0], "homeassistant/switch/test_node_1/config")
        self.assertEqual(self.sent[0][1]["stat_t"], "~/1/get")
        self.assertEqual(self.sent[2][1]["cmd_t"], "~/2/set")
        self.assertEqual(self.sent[2][1]["max"], 100)

        def finish_scan():
            for _ in range(80):
                self.call("OPL_DiscoveryTick")

        # A role change deletes exactly the prior retained entity topic before
        # announcing the new entity type. Empty retained payloads are MQTT deletes.
        self.call("PIN_SetPinRoleForPinIndex", 22,
                  arm.TargetPinTest.pin_role_index(self, "PWM"))
        start = len(self.sent)
        self.call("discoveryStart", 0)
        finish_scan()
        changed = self.sent[start:]
        self.assertIn(("homeassistant/switch/test_node_1/config", None), changed)
        self.assertTrue(any(t == "homeassistant/number/test_node_1/config" and p and
                            p["max"] == 100 for t, p in changed))

        # A client ID change retires this device's old retained configs only.
        self.uc.mem_write(0x20002000, b"renamed_node\0")
        self.call("CFG_SetMQTTClientId", 0x20002000)
        start = len(self.sent)
        self.call("discoveryStart", 0)
        finish_scan()
        renamed = self.sent[start:]
        self.assertTrue(any(t == "homeassistant/number/test_node_1/config" and p is None
                            for t, p in renamed))
        self.assertTrue(any(t == "homeassistant/number/test_node_2/config" and p is None
                            for t, p in renamed))
        self.assertTrue(any(t == "homeassistant/number/renamed_node_1/config" and p
                            for t, p in renamed))

        # Removing the role clears the final retained entity for that channel.
        self.call("PIN_SetPinRoleForPinIndex", 22,
                  arm.TargetPinTest.pin_role_index(self, " "))
        start = len(self.sent)
        self.call("discoveryStart", 0)
        finish_scan()
        removed = self.sent[start:]
        self.assertIn(("homeassistant/number/renamed_node_1/config", None), removed)
        self.assertFalse(any(t == "homeassistant/number/renamed_node_1/config" and p
                             for t, p in removed))

    def page(self, path):
        self.out.clear()
        buf = self.sym["g_opl1000_http_req"]
        reply = self.sym["g_opl1000_http_reply"]
        req = self.sym["g_opl1000_http_request"]
        line = b"GET /" + path + b" HTTP/1.1\r\nHost: bench\r\n\r\n"
        self.uc.mem_write(buf, line + b"\0")
        self.uc.mem_write(req, struct.pack("<3I", buf, len(line), 1150) + bytes(220) +
                          struct.pack("<6I", 200, reply, 0, 1023, 3, 0))
        self.call("HTTP_ProcessPacket", req)
        n, = struct.unpack("<I", self.uc.mem_read(req+240, 4))
        self.out.extend(self.uc.mem_read(reply, n))
        self.assertIn(b"200 OK", self.out)
        return bytes(self.out)

    def test_wifi_retry(self):
        for name in ("vTaskSuspendAll", "xTaskResumeAll"):
            self.uc.mem_write(self.sym[name] & ~1, b"\x01\x20\x70\x47")
        for name, addr in (("tracer_msg", 0x10001000), ("MwFim_FileWrite", 0x10002000)):
            self.uc.mem_write(self.sym[name], struct.pack("<I", addr | 1))
            self.uc.mem_write(addr, b"\x00\x20\x70\x47")
        path = b"cfg_wifi_set?ssid=lab&pass=testing123"
        self.uc.mem_write(self.sym["oplFimState"], b"\1")  # other writer busy
        self.assertIn(b"Save pending", self.page(path))
        self.uc.mem_write(self.sym["oplFimState"], b"\0")
        self.assertEqual(bytes(self.uc.mem_read(self.sym["g_reset"],4)), bytes(4))
        self.uc.mem_write(0x10003000,b"\x01\x20\x70\x47")
        self.uc.mem_write(self.sym["MwFim_FileWrite"],struct.pack("<I",0x10003001))
        self.assertIn(b"module to reset", self.page(path))
        self.assertEqual(bytes(self.uc.mem_read(self.sym["g_reset"],4)), struct.pack("<I",3))

    def test_pages(self):
        for path, text in [(b"ota", b"/api/ota"), (b"cfg", b"OTA"), (b"cfg_wifi", b"ssid"), (b"cfg_mqtt", b"password"),
                           (b"cfg_pins", b"PWM"), (b"cfg_pins?4=foo", b"Invalid settings"),
                           (b"cfg_mqtt_set?port=188a", b"Invalid settings")]:
            with self.subTest(path=path):
                result = self.page(path)
                self.assertIn(text, result)
                self.assertIn(b"</html>", result.lower())
