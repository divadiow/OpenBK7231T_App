# BL0937 hardware evidence and the historical blfix1 test build

**Status update, 6 December 2026:** the BK7231N `blfix1` image discussed below is withdrawn because of its outgoing OTA address regression. Its installation instructions no longer apply. The metering evidence remains valid. The current hardware test is BK7231T-only `blfix2_ALT`; use [the T test guide](BL0937_T_BLFIX2.md).

Prepared 6 December 2026 from three captures supplied by the device owner.

## Result

The captures demonstrate two software bookkeeping errors on a BK7231N running the instrumented current ALT baseline: retained voltage/current counts are divided by a different acquisition window, and fresh power counts can be divided by a timestamp interval that does not match their counter snapshots.

Both errors remain present with logging disabled. The recordings contain small errors, not the large spikes described in the historical forum reports. They do not establish the cause of every historical spike or reproduce the reported older-firmware logging workaround.

The `blfix1_ALT` test build corrects the demonstrated count/window and timestamp defects, retains the RAM recorder, and is ready for a hardware comparison. Its source has passed host regression tests and independent review; its BK7231N OTA image has passed build and package verification. It has not yet been run on the user's device.

## Install and compare

The supplied `OpenBK7231N_ALT_blfix1.rbl` is for the same BK7231N/default 2 MB layout that ran `bltrace1_ALT`. It is not a BK7231T or BK7238 image.

1. Upload this `.rbl` through the same OpenBeken OTA route used for the diagnostic image.
2. After restart, check that the firmware version is `blfix1_ALT`.
3. Keep the same bulb load on steadily and use `loglevel 3`. Leave calibration, pin configuration, MQTT and power-saving settings unchanged for the comparison.
4. Open **BL0937 diagnostic capture**, click **Start new capture**, then allow a few minutes. Freeze manually if no automatic trigger occurs and download the CSV.
5. Upload that CSV for analysis. A repeat at `loglevel 0` can follow after downloading the first file, but the first useful check is normal logging.

The recorder still stores 128 samples and preserves eight samples after an automatic trigger. Rebooting clears the RAM capture. Each new CSV identifies `metering_algorithm,paired_windows_v1`; the original diagnostic CSVs have no algorithm field and describe the original arithmetic.

Expected evidence in the new capture: the calculation clock and counter-snapshot clock agree; retained voltage/current counts keep their own duration; and the raw-count/calibration replay agrees with the corrected readings. Do not expect every wattage sample to be exactly 60 W. Integer pulse counting still has finite resolution.

## The three recordings

All were recorded on `bltrace1_ALT`, application base `323b861736eca4326628555fddfc488725346cc4`, ALT SDK `f5a64d4cda03bac6d885f4f30c27bbd3435c5e3a`. Metadata identifies BK7231N, SEL pin 24, CF pin 7, CF1 pin 6, and normal SEL polarity. Each tick is 2 ms.

| Capture | User-described load | Logging | Retained samples | Stop reason |
| --- | --- | --- | ---: | --- |
| 1 | Small load, mostly off | Level 3 for rows 1–25, then level 1 | 104, sequences 1–104 | Manual |
| 2 | 60 W bulb on | Level 3 throughout | 128, sequences 190–317 | Manual |
| 3 | Same bulb and device | Level 0 throughout | 128, sequences 175–302 | Manual |

The later files are complete rolling buffers. The earlier rows were overwritten normally; their absence is not a failed download. Capture 2 saw 317 total samples and capture 3 saw 302, but only the last 128 from each are retained.

All expected counts, sequence ranges, generations and completion trailers agree. All 360 V/I/P records reproduce the original driver arithmetic at float32 precision. Every row has flags 7, indicating valid voltage/current/snapshot fields without an anomaly flag. There is no recorded zero interval, nonfinite result, PowerMax activation or automatic trigger.

Capture 1's power calibration is 1.5. Captures 2 and 3 both use 1.30434787. The two loaded captures therefore have matching calibration; the first capture is not a constant-calibration power comparison. The voltage/current coefficients are 0.132530123 and 0.011857707 throughout, matching the generic driver defaults. These records do not independently establish physical supply voltage or load power accuracy.

## Evidence 1: an old CF1 count gets the new phase's duration

The metering chip alternates CF1 between voltage and current. The count from the unmeasured channel is retained. The original driver nevertheless divides both retained counts by the latest callback interval.

Capture 1 makes the error visible without a large scheduling delay:

| Sample | Active phase | Retained voltage pulses | Their acquisition time | Time used by old calculation | Reported voltage | Same-count own-window replay |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 51 | Voltage | 1,969 | 1.002 s | 1.002 s | 260.430939 V | 260.430939 V |
| 52 | Current | 1,969 | 1.002 s | 0.998 s | 261.474762 V | 260.430939 V |

No new voltage sample was taken at row 52. The denominator change creates a 1.043823 V increase, about 0.4008%.

It persists with logging disabled. In capture 3, rows 301–302 reuse 1,989 voltage pulses from a 1.004-second window. On the following current phase, the original calculation divides that same count by 0.998 seconds. Reported voltage rises from 262.552185 to 264.130676 V, an artificial increase of 1.578491 V.

Current has the same problem. In capture 2, rows 315–316 reuse 23 current pulses measured over 1.004 seconds, then divide them by 0.996 seconds. The result rises from 0.271640688 to 0.273822546 A without a new current measurement.

The proper duration is the completed active selector window for the retained count. It is not the elapsed time since the previous sample of the same channel, which would also include the other selector phase.

## Evidence 2: the later clock also distorts fresh power counts

Power uses CF, which is counted afresh on every callback. It is not subject to the retained-channel error above. Its error comes from taking the calculation timestamp after restoring interrupts, separately from the counter boundary.

Capture 2 provides a direct loaded example:

| Sample | CF pulses | Counter window | Old divisor | Recorded power | Snapshot-window replay |
| --- | ---: | ---: | ---: | ---: | ---: |
| 194 | 46 | 1.000 s | 1.002 s | 59.8802452 W | 60.0000038 W |
| 195 | 46 | 1.000 s | 1.000 s | 60.0000038 W | 60.0000038 W |
| 196 | 46 | 1.000 s | 0.998 s | 60.1202431 W | 60.0000038 W |

Counts and counting-window durations are identical. The approximately 0.24 W peak-to-peak difference is introduced by the different calculation intervals.

The same effect appears at log level 0. Capture 3 rows 190 and 191 each contain 45 power pulses over a 1.000-second window. The old divisors are 1.002 and 0.998 seconds, yielding 58.5784988 and 58.813282 W. Both same-count replay values are 58.6956558 W.

The observed snapshot-to-calculation offsets are one tick. This establishes crossing a 2 ms clock boundary, not a precisely measured 2 ms execution stall. The recordings contain no long delay or near-zero catch-up interval.

## The loaded logging comparison

| Measure | Level 3 | Level 0 |
| --- | ---: | ---: |
| Retained samples | 128 | 128 |
| Snapshot intervals other than 1000 ms | 41 | 28 |
| Snapshot interval range | 996–1004 ms | 998–1004 ms |
| Calculation timestamp one tick after snapshot | 23 | 20 |
| Power denominator differs from its count window | **38** | **38** |
| Voltage denominator differs from its own count window | 55 | 52 |
| Current denominator differs from its own count window | 59 | 53 |
| Largest absolute active-power timing error | 0.1202393 W | 0.1202393 W |
| PowerMax clamps / nonfinite readings / large recorded spikes | 0 / 0 / 0 | 0 / 0 / 0 |

Logging off did not remove either arithmetic defect. The level-zero run had fewer nonnominal snapshot intervals, but these are consecutive runs and are not enough to establish general logging causality or a reliable effect size.

Most ordinary wattage variation is pulse-count resolution. With the loaded captures' calibration, a change of one pulse in a one-second window corresponds to approximately 1.30435 W. Capture 2 has 45–47 CF pulses per window; capture 3 has 44–46. The correction preserves that information; it does not smooth or fabricate additional pulse resolution.

The recorded mean changes from 59.560958 W to 58.970102 W between the loaded runs. Raw power and voltage pulse distributions also changed. These files cannot determine the physical cause of that change. The mean timing correction itself is tiny, and the replay does not make the power graph globally smoother; consistent arithmetic is the objective.

## What blfix1 changes

1. **Keep a duration with each retained voltage/current count.** Updating one channel no longer changes the divisor belonging to the other.
2. **Use one accepted counter boundary for the clock.** The tick is read inside the existing Beken interrupt mask; the same timestamp starts the next window and supplies the power denominator.
3. **Keep pulses when no measurable time has passed.** A zero-tick callback returns before resetting counters, changing SEL, replacing acquisition history or publishing a new measurement. The next positive-duration window includes those pulses.
4. **Preserve fractional pulse frequencies.** BL0937 normalizes each count with its own time before calibration. A new `PwrCal_ScaleFloat` entry point avoids passing fractional voltage/power frequencies through the old integer parameters. One power pulse over 1.002 seconds remains about 0.998004 Hz instead of being truncated to zero.
5. **Keep calibration commands on the same basis as displayed values.** The latest calibration samples now preserve normalized frequencies. Existing stored coefficients are not rewritten. The old `PwrCal_Scale(int, float, int, ...)` interface remains a wrapper for other drivers.
6. **Reset acquisition history on pin initialization and prevent nonfinite cache poisoning.** Unsampled channels start at zero. Finite PowerMax hold-last behavior remains unchanged; nonfinite power cannot poison the fallback, and nonfinite values do not reach shared publication.

No smoothing, new arbitrary minimum window, selector settling policy, logging change, MQTT change or calibration rewrite is included. The existing diagnostic recorder remains for the before/after comparison. A zero-time callback produces no trace acquisition, and the CSV documents that behavior.

## Verification and build provenance

The regression suite compiles the actual driver and calibration sources. All 13 cases pass in three configurations: tracing enabled, tracing disabled, and legacy Beken with tracing excluded. Corrected reading/counter fingerprints agree between those variants.

Cases cover 1.4/0.6-second alternating windows, a five-second/20 ms catch-up pair, post-snapshot delay, zero-duration pending pulses, tick wrap, startup and inverted SEL, pin reinitialization, calibration at non-one-second intervals, fractional power rates, existing calibration callers, PowerMax/nonfinite handling, trace initialization and raw/pre-filter trace fields. All 360 supplied hardware samples are replayed using each capture's own calibration.

The trace core's 13 focused tests, CSV tests, HTTP tests and pinned original-driver reproduction also pass. Tests that previously required the working driver to reproduce the old arithmetic were replaced by corrected-driver tests; the historical reproduction is retained explicitly as a reference. Independent review found no blocker for BK7231N ALT.

The new driver's normalization order can differ from the offline old-order replay by one float32 unit in the last place. Across these captures that is at most about 30.5 microvolts or 3.815 microwatts, which is expected rounding.

The upstream `npm test` command was run and still fails with its existing `Error: no test specified` placeholder. It does not supply a functional project-wide suite. The focused suites and target build above are the verification performed.

Build command:

```sh
make APP_NAME=OpenBK7231N_ALT APP_VERSION=blfix1 VARIANT=default ENABLE_BL0937_TRACE=1 OpenBK7231N_ALT
```

The app base and SDK are unchanged from bltrace1; Berry remains `b9ce913d9d43bb296d9604bc0cb4f2f68a6b703f`. Compilation uses the SDK's bundled ARM GCC 15.2.0. The SDK output was cleaned before compiling. The changed BL0937/PwrCal sources produced no compilation warnings or errors.

| Artifact property | Value |
| --- | ---: |
| OTA image bytes | 514,944 |
| Raw application bytes | 768,572 |
| OTA partition capacity remaining | 164,992 bytes |
| Additional text/raw bytes versus bltrace1 BK7231N | 528 |
| Additional BSS versus bltrace1 BK7231N | 8 bytes |
| Trace-owned static objects, before alignment | 9,865 bytes |

Header/payload CRCs, declared lengths, app partition and version passed. The payload was decrypted and decompressed and matched a binary extracted from the fresh BSP ELF. Trace metadata and new calibration symbols are present. Source hashes were stable through build and verification. The package contains source patches, tests, input/replay data, build logs, ELF/map and verification records.

Firmware SHA-256:

```text
de951b98634abda6ea2d6fe2f37a3ce4fb077b0cd2b0054d2b657408b5fecefe
```

## Limits and the historical reports

The user's version history comes from the forum reports; there is no identified personally reproducing firmware/device baseline. These three files therefore verify current-driver bookkeeping defects, not a historical-release regression test.

The recorder adds RAM and execution overhead, and this app/SDK baseline includes logging changes after the early reports. The quiet runs cannot establish that the old large-spike problem is absent. They also cannot identify missed GPIO interrupts, electrical pulse loss or selector settling. Tick timestamps resolve scheduling-scale timing, not individual electrical edges.

The correction removes the demonstrated arithmetic amplification and inconsistent clock boundaries. Resolving every historical spike mechanism would require a reproduction on an identified affected baseline or further acquisition evidence. Hardware validation of blfix1 is the next step.

## Input identities

| Capture | SHA-256 |
| --- | --- |
| 1: mostly off | `c60ba94f41ee471393a66341ff6735641d6389198541ebc0bcd52d2a1f04e7e7` |
| 2: bulb, level 3 | `d189a8bd966203527f868a1f839477967e619db42de660b11bc9ce537564656f` |
| 3: bulb, level 0 | `a3b3304c97c6f4f85a2574f2b7d751d4d50488422e7beeae65e1ceaaefdc32ae` |

All input values, comparisons and examples above come from these CSVs and the supplied source/build evidence. Replayed values are calculated comparisons, not new hardware observations.
