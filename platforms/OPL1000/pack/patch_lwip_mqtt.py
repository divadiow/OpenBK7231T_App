#!/usr/bin/env python3
"""Generate the OPL1000-local lwIP MQTT source with empty QoS 0 support."""

from pathlib import Path
import sys

OLD = """      /* Check length, add one byte even for QoS 0 so that zero termination will fit */
      if ((after_topic + (qos? 2 : 1)) > length) {"""
NEW = """      /* The scratch NUL may sit just beyond received data for an empty QoS 0 payload. */
      if (fixed_hdr_idx >= MQTT_VAR_HEADER_BUFFER_LEN - 3 ||
          topic_len > MQTT_VAR_HEADER_BUFFER_LEN - fixed_hdr_idx - 3 ||
          (after_topic + (qos > 0 ? 2 : 0)) > length) {"""


def generate(source: Path, target: Path) -> None:
    text = source.read_text(encoding="utf-8")
    if text.count(OLD) != 1:
        raise SystemExit(f"expected exactly one pinned MQTT boundary check in {source}")
    target.parent.mkdir(parents=True, exist_ok=True)
    # lwIP embeds __FILE__ in assert messages. Keep output paths out of firmware.
    text = '#line 1 "OpenOPL1000/mqtt.c"\n' + text
    target.write_text(text.replace(OLD, NEW), encoding="utf-8", newline="")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: patch_lwip_mqtt.py SDK-mqtt.c generated-mqtt.c")
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
