"""Execute linked command dispatch and HTTP processing on the M3."""
import json
import struct
import unittest
import test_target_pins as arm


@unittest.skipUnless(arm.ROM, "needs the local ROM string and numeric routines")
class Commands(arm.TargetImage):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        for key, value in list(cls.sym.items()):
            cls.sym.setdefault(key.split(".")[0], value)
        for name in ("addLogAdv", "xQueueTakeMutexRecursive", "xQueueGiveMutexRecursive",
                     "xTaskGetCurrentTaskHandle"):
            cls.uc.mem_write(cls.sym[name] & ~1, b"\x01\x20\x70\x47")

        cls.next_alloc = 0x20003000
        cls.fail_alloc = False

        def allocate(uc, address, size, user):
            count = uc.reg_read(arm.UC_ARM_REG_R0)
            block = cls.next_alloc
            cls.next_alloc += (count+7) & ~7
            if cls.next_alloc >= 0x2000c000:
                raise AssertionError("mock heap exhausted")
            uc.reg_write(arm.UC_ARM_REG_R0, 0 if cls.fail_alloc else block)

        addr = cls.sym["malloc"] & ~1
        cls.uc.mem_write(addr, b"\x70\x47")
        cls.uc.hook_add(arm.UC_HOOK_CODE, allocate, begin=addr, end=addr)
        cls.uc.mem_write(cls.sym["free"] & ~1, b"\x70\x47")

    def test_channel_command(self):
        name, cmd = 0x20002000, 0x20002100
        self.uc.mem_write(name, b"SetChannel\0")
        type(self).fail_alloc = True
        self.call("CMD_RegisterCommand", name, self.sym["CMD_SetChannel"] | 1, 0)
        self.assertEqual(self.uc.reg_read(arm.UC_ARM_REG_R0), 0)
        self.assertEqual(struct.unpack("<I", self.uc.mem_read(self.sym["failedAllocations"], 4))[0], 1)
        type(self).fail_alloc = False
        self.call("CMD_RegisterCommand", name, self.sym["CMD_SetChannel"] | 1, 0)
        for line, value in [(b"SetChannel 2 37", 37), (b"SetChannel 2", 37),
                            (b"setchannel 2 0", 0)]:
            self.uc.mem_write(cmd, line + b"\0")
            self.call("CMD_ExecuteCommand", cmd, 0)
            self.call("CHANNEL_Get", 2)
            self.assertEqual(self.uc.reg_read(arm.UC_ARM_REG_R0), value)

    def test_http_status(self):
        buf = self.sym["g_opl1000_http_req"]
        reply = self.sym["g_opl1000_http_reply"]
        req = self.sym["g_opl1000_http_request"]
        line = b"GET /cm?cmnd=STATUS%202 HTTP/1.1\r\nHost: bench\r\n\r\n"
        self.uc.mem_write(buf, line + b"\0")
        # http_request_t, 32-bit pointers and 16 query/header slots.
        self.uc.mem_write(req, struct.pack("<3I", buf, len(line), 1150) + bytes(220) +
                          struct.pack("<5I", 200, reply, 0, 1023, 0))
        self.call("HTTP_ProcessPacket", req)
        response = bytes(self.uc.mem_read(reply, 1024)).split(b"\0")[0]
        self.assertIn(b"200 OK", response)
        body = json.loads(response.split(b"\r\n\r\n", 1)[1])
        self.assertEqual(body["StatusFWR"]["Hardware"], "OPL1000")
