#!/usr/bin/env python3
"""Run the production OPL1000 PWM retry state machine in Unicorn."""
import struct
import unittest

from test_target_pins import TargetImage, UC_HOOK_CODE, UC_ARM_REG_R0


class PwmRetryTest(TargetImage):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        # Run actual firmware retry/PWM code while making only the RTOS edit
        # mutex boundary deterministic in this no-scheduler Unicorn fixture.
        for name in ("xQueueTakeMutexRecursive", "xQueueGiveMutexRecursive"):
            cls.uc.mem_write(cls.sym[name] & ~1, b"\x01\x20\x70\x47")
        cls.contended = False
        take = cls.sym["xQueueTakeMutexRecursive"] & ~1
        cls.uc.mem_write(take, b"\x70\x47")
        def lock(uc, address, size, user):
            uc.reg_write(UC_ARM_REG_R0, int(not cls.contended))
        cls.uc.hook_add(UC_HOOK_CODE, lock, begin=take, end=take)
        cls.publish_addr = cls.sym["MQTT_ChannelPublish"]
        cls.publish_count = 0
        cls.uc.mem_write(cls.publish_addr, b"\x70\x47")
        def count_publish(uc, address, _size, _user):
            cls.publish_count += 1
            uc.reg_write(UC_ARM_REG_R0, 0)
        cls.uc.hook_add(UC_HOOK_CODE, count_publish, begin=cls.publish_addr, end=cls.publish_addr)

    def role(self, name):
        for i, value in enumerate(self.pin_roles):
            if value.casefold() == name.casefold():
                return i
        raise AssertionError("missing role " + name)

    def pending(self):
        self.call("PIN_OPL_PWM_PendingCount")
        return self.result

    def setUp(self):
        self.uc.mem_write(self.sym["g_enable_pins"], b"\x01")
        for pin in (22, 23):
            self.call("PIN_SetPinRoleForPinIndex", pin, 0)  # IOR_None
            self.call("PIN_SetPinChannelForPinIndex", pin, 1)
        self.uc.mem_write(self.sym["g_enable_pins"], b"\x00")
        self.uc.mem_write(self.sym["g_channelValuesFloats"] + 4,
                          struct.pack("<f", 0.0))
        self.uc.mem_write(self.sym["g_channelValues"] + 4,
                          struct.pack("<i", 0))
        self.set_pwm_result(1)
        type(self).publish_count = 0

    def set_pwm_result(self, value):
        type(self).pwm_result = value

    def enable_pair(self, roles=("PWM", "PWM_n")):
        self.uc.mem_write(self.sym["g_enable_pins"], b"\x01")
        self.uc.mem_write(self.sym["g_pwmFrequency"], struct.pack("<I", 500))
        self.call("PIN_SetPinRoleForPinIndex", 22, self.role(roles[0]))
        self.call("PIN_SetPinRoleForPinIndex", 23, self.role(roles[1]))

    def configs(self, calls):
        return [c for c in calls if c[0] == "Hal_Pwm_SimpleConfigSet"]

    def test_failed_activation_retries_both_polarities_at_newest_channel_value(self):
        self.set_pwm_result(0)
        self.enable_pair()
        self.assertEqual(self.pending(), 2)

        # A fresh channel value supersedes the startup value; retry applies it.
        calls = self.call("CHANNEL_Set", 1, 40, 2)
        self.assertEqual(len(self.configs(calls)), 2)
        self.set_pwm_result(1)
        self.call("PIN_OPL_PWM_RetryTick")  # initial one-second backoff
        self.call("PIN_OPL_PWM_RetryTick")
        first = self.configs(self.calls)
        self.assertEqual(len(first), 1)
        self.assertEqual(first[0][1:4], (1 << 1, 40, 500))
        self.call("PIN_OPL_PWM_RetryTick")
        second = self.configs(self.calls)
        self.assertEqual(len(second), 1)
        self.assertEqual(second[0][1:4], (1 << 0, 60, 500))
        self.assertEqual(self.pending(), 0)

    def test_rejected_active_change_is_retried_and_identical_healthy_value_is_noop(self):
        self.enable_pair()
        self.set_pwm_result(0)
        calls = self.call("CHANNEL_Set", 1, 40, 2)
        self.assertEqual(len(self.configs(calls)), 2)
        self.assertEqual(self.pending(), 2)

        # A superseding command is attempted once now; no duplicate channel
        # request is needed to make the deferred writes use 41.
        calls = self.call("CHANNEL_Set", 1, 41, 2)
        self.assertEqual(len(self.configs(calls)), 2)
        self.assertEqual(self.pending(), 2)

        self.set_pwm_result(1)
        self.call("PIN_OPL_PWM_RetryTick")
        self.call("PIN_OPL_PWM_RetryTick")
        writes = self.configs(self.calls)
        self.assertEqual(len(writes), 1)
        self.assertEqual(writes[0][2:4], (41, 500))
        # Second output has independent bounded retry state.
        self.call("PIN_OPL_PWM_RetryTick")
        writes = self.configs(self.calls)
        self.assertEqual(len(writes), 1)
        self.assertEqual(writes[0][2:4], (59, 500))
        self.assertEqual(self.pending(), 0)

        self.call("CHANNEL_Set", 1, 41, 2)
        self.assertEqual(self.configs(self.calls), [])
        self.assertEqual(type(self).publish_count, 0)

    def test_contended_retry_and_publication(self):
        self.enable_pair()
        self.set_pwm_result(0)
        self.call("CHANNEL_Set", 1, 42, 0)
        self.assertEqual(self.pending(), 2)
        self.assertEqual(type(self).publish_count, 0)
        self.set_pwm_result(1)
        type(self).contended = True
        try:
            for _ in range(3):
                self.assertFalse(self.configs(self.call("PIN_OPL_PWM_RetryTick")))
        finally:
            type(self).contended = False
        self.assertEqual(self.pending(), 2)
        for _ in range(3):
            self.call("PIN_OPL_PWM_RetryTick")
        self.assertEqual(self.pending(), 0)
        self.assertEqual(type(self).publish_count, 1)

    def test_persistent_failure_backoff_and_channel_reassignment_cancel(self):
        self.enable_pair(("PWM", "PWM"))
        self.set_pwm_result(0)
        self.call("CHANNEL_Set", 1, 100, 2)
        self.assertEqual(self.pending(), 2)
        self.call("PIN_OPL_PWM_RetryTick")
        calls = self.call("PIN_OPL_PWM_RetryTick")
        self.assertEqual(len(self.configs(calls)), 1)
        # Retry failure is visible and remains bounded/pending; changing the
        # pin's channel invalidates that stale retry immediately.
        self.assertGreater(self.pending(), 0)
        self.set_pwm_result(1)
        self.call("PIN_SetPinChannelForPinIndex", 22, 2)
        self.call("PIN_OPL_PWM_PendingCount")
        self.assertLessEqual(self.result, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
