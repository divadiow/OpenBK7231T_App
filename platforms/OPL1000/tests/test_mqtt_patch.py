"""Regression checks for the target-local pinned lwIP MQTT source patch."""

from pathlib import Path
import tempfile
import unittest

from platforms.OPL1000.pack.patch_lwip_mqtt import OLD, NEW, generate


class MqttPatch(unittest.TestCase):
    def test_zero_payload_allowed_and_topic_terminator_bounded(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "mqtt.c"
            target = Path(directory) / "build" / "mqtt_target.c"
            source.write_text("prefix\n" + OLD + "\nsuffix\n", encoding="utf-8")
            generate(source, target)
            result = target.read_text(encoding="utf-8")
            self.assertEqual(result.splitlines()[0], '#line 1 "OpenOPL1000/mqtt.c"')
            self.assertIn(NEW, result)
            self.assertNotIn(OLD, result)
            self.assertIn("(after_topic + (qos > 0 ? 2 : 0)) > length", result)
            self.assertIn("topic_len > MQTT_VAR_HEADER_BUFFER_LEN - fixed_hdr_idx - 3", result)

    def test_patch_fails_closed_if_pinned_source_changed(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "mqtt.c"
            target = Path(directory) / "build" / "mqtt_target.c"
            source.write_text("different SDK revision", encoding="utf-8")
            with self.assertRaises(SystemExit):
                generate(source, target)


if __name__ == "__main__":
    unittest.main()
