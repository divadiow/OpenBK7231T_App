# BL0937 timing investigation

Status on 11 December 2026. BK7231N hardware validation is pending.

## Repository state

- The hardware-tested BK7231T ALT `blfix2` snapshot is preserved at commit
  `cb85cc9228738326f1d3dde7e6aa93d4a5ec3d41`. Its tree
  `09c31013aa9f801cc4077aa79f7e931a568c7f06` and all 14 raw source SHA-256
  fingerprints match the handover. The original 512,432-byte RBL also matches
  the handover SHA-256. [Exact tested archive](https://github.com/divadiow/OpenBK7231T_App/tree/archive/bl0937-blfix2-tested-20261206)
- `bl0937-timing-fix` is based on upstream
  `be4f2e588c05c607ac1b40f76db449646607fc01`. Commit `11d72449` contains
  the metering change and trace-free regression cases. Commit `2f24a6e6`
  adds the opt-in recorder for hardware validation. Use the metering commit
  as the cutoff for eventual production review. Tracing defaults to off.
- The old `fix/bl0937-sel-settling` fork branch was retired after its
  annotated archive was verified at `aa38f3a93c0859811ff8d86d1529248c189df88c`.
  The older SEL settling design remains available for reference.
  [SEL settling archive](https://github.com/divadiow/OpenBK7231T_App/tree/archive/bl0937-sel-settling-20261211)
- The active branch inherits the upstream default BK7231N OTA slot correction.
  Both standard N and N ALT return `0x12A000`. The metering branch has no OTA
  or SDK changes relative to its base. [Upstream OTA correction](https://github.com/openshwprojects/OpenBK7231T_App/pull/2330)

## Evidence and tests

The two loaded BK7231N baseline captures each contain 38 samples where the
power divisor differs from the pulse window, including with logging disabled.
The corrected calculation retains the voltage and current windows with their
counts and timestamps the power count at the snapshot boundary. The BK7231T
`blfix2` capture matched all 384 recorded V/I/P values in float32 replay.
All recorded T windows were one second. Neither that run nor the six supplied
captures reproduce the historical large spikes.

The archive and active diagnostic commit passed the trace core, CSV and HTTP
suites, the pinned original-driver reference, and 13 metering cases across
trace-on, trace-off and legacy Beken configurations. The production commit
passed 12 trace-free cases. These fixtures replay 360 BK7231N samples and cover
irregular windows, zero-duration callbacks, tick wrap, inversion, calibration
and PowerMax. The standalone baseline trace suite also passed its six original
driver parity cases. The archived and upstream OTA functions each passed all
10 host checks against their pinned SDK, including the packager-selected
bootloader comparison. Non-Beken ports retain their existing interrupt
handling and need target validation if included in a later PR.

## BK7231N ALT comparison

The paired diagnostic builds use the same upstream base, FreeRTOS SDK
`dfc18287f650ccfa94e399f33fc18fa3ac6a9d19`, Berry
`b9ce913d9d43bb296d9604bc0cb4f2f68a6b703f`, default variant and tracing
enabled. The baseline overlays the handover's `bltrace1_source.patch` with
its historical documentation excluded. Its staged tree is
`787c56a58aaa536bc449af90482760210eb069a5`. The candidate uses `2f24a6e6`.

The `blnbase_ALT` and `blnfix_ALT` RBLs passed header and payload CRCs, version
and application checks, and byte-for-byte decoded payload comparison against the
fresh BK7231N ELFs. Both compiled updaters return `0x12A000`, which matches the
download start recorded in the default SDK bootloader. Each image rounds to
516,096 bytes, leaving 163,840 bytes before the `0x1D0000` download and web
receiver limit. The trace-free production commit also built for BK7231N ALT.
Its ELF contains the new calibration entry point and omits the trace recorder.

| Build | RBL bytes | SHA-256 |
| --- | ---: | --- |
| Baseline `blnbase_ALT` | 514,720 | `3512f2b2609fb4a30d93ec5417c9cfdb53d441a78d23e3fbeeb3a4bd558bd08a` |
| Candidate `blnfix_ALT` | 514,960 | `858633fa2c439e03d6a8b119ef35361c2e194913280e708962d8d21db0e6c133` |

Build each in its own checkout of the sources above, using the corresponding
version in the same command.

```sh
make APP_NAME=OpenBK7231N_ALT APP_VERSION=blnbase VARIANT=default ENABLE_BL0937_TRACE=1 OpenBK7231N_ALT
make APP_NAME=OpenBK7231N_ALT APP_VERSION=blnfix VARIANT=default ENABLE_BL0937_TRACE=1 OpenBK7231N_ALT
```

1. Use a replacement BK7231N BL0937 plug with physical recovery access.
   Keep exposed hardware disconnected from mains. The earlier N `bltrace1`
   and `blfix1` images are withdrawn.
2. Identify the installed bootloader and confirm the installed updater's write
   address before an OTA. Verify both updaters agree with the device's download
   partition and confirm the rounded write bounds on that layout. Establish
   a known-good, owner-approved OTA round trip on the recoverable unit before
   the comparison. Device-specific compatibility is still pending.
3. Capture baseline and candidate with the same steady 60 W bulb, calibration,
   pin and SEL polarity settings, and log level 3. On each build use
   **BL0937 diagnostic capture** to start, freeze and download a complete CSV.
   Retain both captures before starting another run.
4. Compare each count to its own recorded interval and check the corrected
   readings against float32 replay. Establish that the replacement unit actually
   produces unequal windows. Check startup, inversion, changing load,
   calibration, PowerMax and energy behavior before upstream review.
