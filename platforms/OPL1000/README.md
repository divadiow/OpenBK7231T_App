# OpenOPL1000 A2 evaluation firmware

**Internal PMU boards only.** The SDK FW_Pack README assigns opl1000_m0.bin
to the internal PMU. External LDO boards require a different M0 binary.
Verify the power configuration and at least 1 MiB of flash before testing.

This experimental OpenBeken target needs a physical A2 test. The patch starts
the normal Main_Init and quick tick, uses the SDK station stack, and serves
one HTTP client at a time. MQTT and Home Assistant discovery are enabled.
GPIO, buttons, relays, PWM, command processing, REST and FIM storage are
included. Do not use on a connected load before checking output polarity.

Before installing, back up the full flash and check the proposed config
area with the read-only inspector described in [OTA.md](OTA.md). This
profile requires a verified 1 MiB map and uses three sectors starting at
0xb0000. It does not migrate older settings at 0x90000. Use _WIRED.bin once at zero and _OTA.ota for subsequent Config → OTA
updates. See [OTA.md](OTA.md) for installation, end markers, recovery and
test limits. A non-starting upgrade requires wired recovery.

Discovery announces a switch per relay, a 0-100 number per raw PWM
and a binary sensor per digital input. Use letters, digits, underscores,
dots and hyphens for client ID and discovery prefix. The automatic birth
subscription uses homeassistant/status. Discovery follows required SUBACKs
and the acknowledged online publication. It sends one entity per second,
then requests channel refresh. Discovery retires known obsolete topics on a new scan within the same
boot. Run discovery again after a role or identity change. Cleanup is
best effort because a queued MQTT message can still be lost. Check retained
entities manually after reboots, connection loss or broker changes.

PWM outputs use raw 0–100 controls. If the SDK rejects a duty update, the
requested value remains visible with a pending warning. Retries use the
latest value and back off to one attempt per 31 seconds per output, with
at most one hardware retry per tick across all pins. Publication waits for
the outputs on that channel to recover. SDK acceptance cannot verify the
electrical waveform. MQTT polling suspends the session during an OTA
upload and resumes normal connection handling after an abort.

## Build

Use Ubuntu 24.04 with make, Python 3, host GCC, gcc-arm-none-eabi 13.2.1,
binutils-arm-none-eabi, libnewlib-dev, libnewlib-arm-none-eabi and python3-unicorn.
Run the following from the repository root.

    bash platforms/OPL1000/ci.sh

This checks out the pinned SDK, runs sanitizer and packaging tests, builds
and verifies the binary and puts it beside the ELF, map, manifest, tests and
hashes in output/opl1000. A second build checks that the firmware bytes
are unchanged under a different SDK path. CI runs the Thumb tests with
the A2 r3447 ROM load segment from the SDK AXF file. Its 784696 bytes
match the DW2 M3 mask ROM dump, followed there by 1736 bytes of 0xff.
To cross-check a local dump set OPL1000_ROM to its path before running
ci.sh. Neither the AXF nor the dump is included in the artifact.
The expected 786432-byte image has SHA-256
9558283ac5d1a794183e4be94e8e8ce9bd5f7b5398eaf02704f955ed0878007f.

The root make OpenOPL1000 target also builds the
firmware. Clean the platform build directory when changing toolchains or flags.
The internal .ptch file is a build intermediate. Both deliverables include
the same two hardware records, two M3 records and two M0 records.

## First setup and recovery

Use the APS serial console on IO0 (device TX) and IO1 (device RX), 115200 8N1.
Wait for the Setup ready message. Send one line ending in CR or LF. Use the
following local Python snippet to encode the line without shell history.

    from getpass import getpass
    ssid = input("SSID: ").encode()
    password = getpass("Passphrase: ").encode()
    assert 1 <= len(ssid) <= 32 and (not password or 8 <= len(password) <= 63)
    print("wifi", ssid.hex(), password.hex() or "-")

Hex is reversible. Keep the output private. Use a trusted bench network.
A successful serial save requests a reboot. On a storage fault, cold restart and verify both records before retrying. The latest save may already be committed. Find the DHCP lease and open the device
IP over HTTP. Configure MQTT using the configuration page and test a channel
before requesting HA discovery. The compact HTTP command interface returns
a JSON object with the numeric OpenBeken command result (0 means success).
Use /cm?cmnd=STATUS%202 for firmware identity. Full Tasmota telemetry and
static IP configuration are outside this profile. For an unavailable AP, send another wifi
line after boot. Sending the literal line "reset CONFIRM" restores main
configuration defaults and reboots. It does not erase the separate flash
variables file. The console has physical access privileges and no echo.
Existing v72 FIM settings can override defaults.

## Limits and bench checks

* Reserve IO0/1 and flash pins. Check board wiring before using IO16/17
  or debug pins IO20/21. PWM0 through PWM5 map to IO23 down to IO18.
* No SoftAP, BLE, ADC, TuyaMCU, TLS or filesystem in this profile.
  Except for the streamed OTA body, the HTTP request budget is 1150 bytes including headers and body. Use
  Content-Length. MQTT commands accept up to 127 topic bytes and 2047 data bytes. Chunked requests and oversized frames are rejected.
* Check cold and warm resets, blank FIM, missing AP, DHCP timeout, broker
  outage and recovery. Exercise concurrent HTTP, MQTT and GPIO, repeat saves,
  check actual PWM duty with a scope and record periodic [mem] output.
  The app_alloc_fail counter covers linked application allocation calls only.
  Build from clean with OPL_DIAGNOSTICS=0 to omit the heap and stack reports.
* The SDK heap is separate from patch RAM. Link success does not qualify
  runtime headroom. No hardware results are claimed for this revision.

The split linker, station worker, FIM layout, libc and packer derive from
[divadiow v72](https://github.com/divadiow/OpenBK7231T_App/tree/661f7d8ce/platforms/OPL1000).
The historical notebook there describes earlier hardware experiments.
