# Historical OpenBeken BL0937 diagnostic capture — bltrace1

**Status update, 6 December 2026:** the earlier BK7231N `bltrace1` and `blfix1` images are withdrawn because their outgoing OTA address does not match the user's installed N bootloader. Do not follow the N installation instructions below. These notes retain the original diagnostic design. The current test image is BK7231T-only `blfix2_ALT`; use [the T test guide](BL0937_T_BLFIX2.md).

Prepared 6 December 2026. This is a diagnostic build for collecting evidence before a driver fix. It retains the existing BL0937 metering calculation and PowerMax filter.

## What you need to do

Start with one device that already shows the problem. When you have it available, send its current OpenBeken home page and pin-configuration screenshots. We need the firmware version, MCU, BL0937 pin roles and flash layout to choose the image. You do not need to implement a RAM trace or compile anything.

These images use the current inspected application baseline. If your failing version is older, establish whether this baseline still reproduces the issue; we can port the recorder to the affected release if necessary. A change of baseline is a separate variable from turning logging on or off.

### Firmware selection

| Device | Included OTA image | Build |
| --- | --- | --- |
| BK7231N | `OpenBK7231N_ALT_bltrace1.rbl` | ALT SDK, default variant/layout |
| BK7231T | `OpenBK7231T_ALT_bltrace1.rbl` | ALT SDK, default variant/layout |
| BK7238 | `OpenBK7238_bltrace1.rbl` | Default 2 MB layout |

The BK7238 image is not a 4 MB-layout build. Match the chip and existing layout before installing an image. There is no need to test all three chips initially.

Keep a copy of the device's existing configuration and its known working firmware version. Once the image has been matched, use OpenBeken's Web Application OTA upload for the corresponding `.rbl` file. These are OTA images, not raw flash dumps.

### Capture A: the condition that shows the issue

1. After the diagnostic firmware starts, open **BL0937 diagnostic capture** on the main page. You can also append `/bl0937trace` to the device's normal web address.
2. Use the same ordinary, steady load and the same logging, MQTT and power-saving settings that show the issue. Keep calibration and pin settings unchanged.
3. Click **Start new capture**. The default voltage trigger bounds are 180–280 V, intended for a calibrated 230 V device. Adjust them for another supply; these bounds only control the recorder.
4. Let the device run normally. The page deliberately does not refresh automatically. Check it occasionally with **Refresh status**.
5. After an anomaly, it collects eight further samples and changes to **Frozen**. Click **Download CSV**. If the symptom occurs without triggering, click **Freeze now** promptly and download.
6. Upload the original CSV here. A screenshot of the spike and a note about the connected load are useful alongside it, but the CSV is the measurement evidence.

The recorder stores the last 128 samples, not necessarily 128 seconds. A full automatically frozen capture contains 119 preceding samples, the trigger sample and eight following samples. The first four samples after Start are recorded but cannot trigger.

Automatic triggers are voltage outside your bounds, a zero measured interval, a nonfinite reading, or activation of the driver's existing PowerMax filter. Timing irregularities are flagged in the CSV but do not automatically stop capture. There is no independent current or low-power wattage threshold in this first version.

### Capture B: the logging-off comparison

After downloading capture A, set `loglevel 0` using the normal OBK command interface. Start a new capture with the same device, load and other settings. Allow a few minutes, then **Freeze now** and download if no anomaly has triggered.

If convenient, restore the previous log level and collect a third capture. This A–B–A sequence helps distinguish a logging-related effect from an unrelated change over time. Do not guess the previous level; the first CSV records it.

Download each capture before starting the next. Start replaces the previous data; a reboot or power loss clears it. Once frozen, the data stays available until a new capture or reboot. Capturing at log level 0 still works because the recorder does not use log output.

## What happens after you upload the evidence

I will check completeness, identify the first anomaly, and compare the pulse counts with the time intervals used to turn them into readings. The capture records the original calculation timestamp as well as a new timestamp at the counter snapshot.

For voltage and current, each retained count has its own diagnostic counting-window duration. This allows us to test whether the current driver divided a retained count by the newest, unrelated interval. The correct comparison uses the active selector window for that count, not the entire time since the previous observation of that channel.

For power, the CF count is fresh every callback. Its snapshot interval and the original calculation interval must be compared separately. The CSV retains both the power before PowerMax and the value after it, so a filtered spike remains visible.

With finite readings and nonzero durations, an offline timing-only comparison can use:

```text
voltage_comparison = recorded_voltage * calc_elapsed / v_elapsed
current_comparison = recorded_current * calc_elapsed / i_elapsed
power_comparison   = power_before     * calc_elapsed / snapshot_elapsed
```

These are diagnostic comparisons, not a complete proposed driver replacement. For zero/nonfinite cases, use raw counts and the recorded calibration instead of multiplying an invalid reading. We still need to assess whether the counts themselves are trustworthy.

Once the evidence identifies the failure, the next stage is a driver patch, regression tests replaying the observed case, then the same hardware comparison with logging enabled. If timing does not explain the raw data, the next experiment can investigate pulse acquisition or SEL settling.

## What this build changes

- Adds a fixed RAM ring and an authenticated `/bl0937trace` endpoint with Start, Freeze and CSV download controls.
- Records raw CF/CF1 counts, retained voltage/current counts, SEL state and inversion, entry/snapshot/calculation timestamps, per-channel durations, pre-/post-PowerMax readings, log level/type and anomaly flags.
- Copies records without allocating memory, formatting text, logging, sending network data or writing flash in the sampling path.
- Formats and sends CSV only after freezing. A download owns the frozen buffer, so re-arm cannot overwrite it mid-transfer.
- Handles short socket writes and includes expected-record and completion markers to detect an incomplete download.
- Freezes an active capture if the driver reinitializes its pins.
- Leaves metering arithmetic, calibration, log level, log type, MQTT and power-saving settings under their existing controls.

The row is 76 bytes. The ring is 9,728 bytes; its state object is 9,756 bytes. Metadata/window objects and a few scalars add a small amount beyond that. The diagnostic build reserves this RAM even while disarmed.

### Limits

This build has been compiled and checked on a host, but has not yet been booted or tested on your devices. Firmware packaging checks do not establish device-specific compatibility.

The instrumentation preserves the calculation but adds time reads, bookkeeping, a bounded record copy and interrupt-masked operations. It can change scheduling and memory headroom. Failure to reproduce on this build does not prove the bug is fixed.

On these builds, tick timestamps have 2 ms resolution. They can expose scheduling-scale delays and unequal counting windows. They cannot establish fine interrupt latency, guarantee that every electrical pulse was counted, or directly measure SEL settling. The CSV is captured before the shared metering publication layer; downstream filtering or display behavior may also need checking.

## Source and reproduction

Application base: `323b861736eca4326628555fddfc488725346cc4`

ALT SDK: `f5a64d4cda03bac6d885f4f30c27bbd3435c5e3a`

Berry submodule: `b9ce913d9d43bb296d9604bc0cb4f2f68a6b703f`

Diagnostic build version: `bltrace1` (`bltrace1_ALT` in T/N firmware).

The accompanying patch applies to the application base and contains source, host tests and this guide. It is disabled by default. Use `ENABLE_BL0937_TRACE=1` as a make variable to include and enable it.

Example build from the patched repository:

```sh
make APP_NAME=OpenBK7231N_ALT APP_VERSION=bltrace1 VARIANT=default ENABLE_BL0937_TRACE=1 OpenBK7231N_ALT
```

Substitute `OpenBK7231T_ALT` or `OpenBK7238` in both target positions for the other included images. The shared ALT SDK output directory must be cleaned between different targets:

```sh
make -C sdk/beken_freertos_sdk clean
```

The SDK build script can reach packaging after some failures. Check compiler/link output and validate newly generated artifacts rather than relying on the top-level exit code alone. The provided build report records these checks for the delivered images.

Focused host verification requires Python 3, Git and a host C compiler:

```sh
sh tests/bl0937_trace/run_all.sh
```

The parity tests extract the original driver and calibration functions from the pinned Git revision, compare them with the instrumented functions and exercise normal timing, uneven windows, zero elapsed time, tick wrap, both SEL polarities and PowerMax behavior. They also check that pulses arriving immediately after the original interrupt restore remain for the next window.

The repository's existing `npm test` command is a placeholder that exits with `Error: no test specified`; it is not a functional project-wide test suite. See the build report for the focused test results and other verification limits.

Original driver: https://github.com/openshwprojects/OpenBK7231T_App/blob/323b861736eca4326628555fddfc488725346cc4/src/driver/drv_bl0937.c

## CSV format 1

Metadata lines begin with `# `. The file includes a column header, chronological data rows and a final `# complete,<record_count>,<generation>` line. Its count must match `# expected_records` and the actual number of rows. Retain the original file when sharing it for analysis.

All timestamp/duration fields are unsigned ticks; `tick_ms` converts them to milliseconds. Timestamp subtraction is modulo 2^32. `v_elapsed` and `i_elapsed` describe the separate active windows that produced the retained voltage/current counts. `snapshot_elapsed` describes the fresh CF/CF1 window. `calc_elapsed` is the denominator the original driver actually used for all three readings.

| Flag value | Meaning |
| --- | --- |
| 1 | Voltage window duration valid |
| 2 | Current window duration valid |
| 4 | Snapshot duration valid |
| 8 | Zero calculation or snapshot interval |
| 16 | Nonfinite voltage, current or power |
| 32 | Voltage below the trigger minimum |
| 64 | Voltage above the trigger maximum |
| 128 | Actual PowerMax branch executed |
| 256 | Calculation or snapshot interval outside 50–150% of nominal; annotation only |
| 512 | First triggering row |

Freeze reasons: 0 none, 1 manual, 2 anomaly trigger, 3 pin reinitialization. Calibration, pins, thresholds and log-feature metadata are snapshots taken when arming; log level and log type are also recorded in each row. Wi-Fi credentials, MQTT credentials, IP addresses and device names are not included in this CSV format.
