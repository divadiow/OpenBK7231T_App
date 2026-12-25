"""Inject persistent kernel allocation failure at the linked application task."""
import struct
import test_target_pins as arm
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_PC


class Startup(arm.TargetImage):
    def test_mutex_exhaustion_is_bounded(self):
        create = self.sym["xQueueCreateMutex"] & ~1
        reboot = self.sym["HAL_RebootModule"] & ~1
        events = []
        for addr, label in ((create, "create"), (0x10002000, "delay")):
            self.uc.mem_write(addr, b"\x00\x20\x70\x47")
            self.uc.hook_add(arm.UC_HOOK_CODE,
                             lambda uc, pc, size, name: events.append(name),
                             label, begin=addr, end=addr)
        self.uc.mem_write(self.sym["osDelay"], struct.pack("<I", 0x10002001))
        self.uc.mem_write(self.sym["tracer_msg"], struct.pack("<I", 0x10003001))
        self.uc.mem_write(0x10003000, b"\x70\x47")
        self.uc.reg_write(UC_ARM_REG_SP, 0x2000fff0)
        self.uc.emu_start(self.sym["OpenOPL1000_OpenBekenTask"] | 1, reboot, count=2000)
        self.assertEqual(self.uc.reg_read(UC_ARM_REG_PC), reboot)
        self.assertEqual(events, ["create","create","delay"]*4 + ["create","create"])
