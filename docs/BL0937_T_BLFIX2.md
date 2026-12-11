# BL0937 corrected-driver test on BK7231T

This test uses `OpenBK7231T_ALT_blfix2.rbl`, the BK7231T ALT/default 2 MB target. The version displayed by the firmware and CSV is `blfix2_ALT`.

The prior T image was `bltrace1_ALT` with the original metering arithmetic. The earlier corrected `blfix1` image was supplied for N only and is withdrawn because of its outgoing OTA regression. The new T image contains the already-tested pulse-window correction and retains the RAM capture page. Its application/SDK baseline is the same as the T baseline recordings.

## Loaded comparison

1. Use this T image on the same BK7231T device that supplied the unloaded and loaded `bltrace1_ALT` captures. Use the normal web OTA upload. Check that the home page reports `blfix2_ALT` after restarting.
2. Keep the existing BL0937 pin configuration and calibration. The prior T captures used SEL/CF/CF1 pins 24/7/8, non-inverted SEL. Keep the same MQTT and power-saving settings.
3. Connect the same 60 W bulb and keep it on continuously. Allow about 30 seconds to settle, then set `loglevel 3`.
4. Open `/bl0937trace` and select **Start new capture**. Leave it for about three minutes.
5. Select **Freeze now**, then **Download CSV**. If capture freezes automatically, download that recording. Download before rebooting or starting another capture.
6. Supply the CSV labelled **BK7231T / blfix2 / loaded / loglevel 3**. Its header should contain `metering_algorithm,paired_windows_v1`.

One loaded capture is sufficient for the first check. A second run with logging disabled is not required now. The recorder keeps the latest 128 samples, so a manually stopped file does not contain the entire run.

## What the test establishes

The check is that nonzero measurements, calibration, pulse counters and their durations remain consistent when the corrected driver runs on the real T device. Do not recalibrate merely to make the nominal 60 W bulb display 60 W: the preceding T baseline used power coefficient 1.5 and reported 64.5/66 W.

The two baseline T captures had equal one-second windows. A clean corrected T capture is a useful normal-operation regression check; it cannot alone prove that the historical N/ALT large spikes are fixed. Those spikes have not been reproduced in the supplied recordings. Existing N recordings and controlled host tests demonstrate the count/duration defects addressed by the patch.

## Source and build

- Application base: `323b861736eca4326628555fddfc488725346cc4`.
- ALT SDK: `f5a64d4cda03bac6d885f4f30c27bbd3435c5e3a`.
- Berry: `b9ce913d9d43bb296d9604bc0cb4f2f68a6b703f`.
- Compiler: the pinned SDK's bundled ARM GCC 15.2.0.

```sh
make APP_NAME=OpenBK7231T_ALT APP_VERSION=blfix2 VARIANT=default ENABLE_BL0937_TRACE=1 Q= OpenBK7231T_ALT
```

The separate N OTA-address source correction is retained in this checkout, but its N-only branch is excluded from the T binary. No N firmware is delivered with this test. The T OTA address, actual upload-size bound, RBL checksums/decompression, and compiled executable must be checked before distributing the image; see the accompanying build report for the completed results and their limits.
