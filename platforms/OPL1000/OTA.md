# OPL1000 OTA offline review

## OpenBeken to OpenBeken upgrades

The current serial binary is a standalone patch at offset zero. A device
already running this raw OpenBeken layout lacks the selector at zero.
Uploading another patch cannot add a second slot safely. A future dual-slot
installation requires a separate wired bootstrap with the correct agent,
first header and first OpenBeken payload. No vendor-to-OpenBeken OTA is intended.
A board already set up for dual-slot OpenBeken must preserve the agent,
system data and application config on every update. Verify its actual dump.

## Current result

OTA remains disabled in the OpenBeken OPL1000 HAL. Do not use the SDK OTA path
on ordinary devices: the offline tests establish flash metadata behavior, not
boot recovery. The pinned SDK implements a two-slot selector and writes a new
header only after checking the downloaded image byte sum. Its boot selector
then validates the header signature, header byte sum and sequence number. It
does not recalculate the selected image sum or track first-boot health. A
checksummed image that fails during startup stays selected; no rollback path is
present in the examined `mw_ota.c` selector.

## Layout used by the SDK

All ranges are half-open, for the documented 1 MiB target map:

| Range | Purpose |
| --- | --- |
| `[0x00000,0x03000)` | second boot agent |
| `[0x03000,0x04000)` | OTA header 0 |
| `[0x04000,0x05000)` | OTA header 1 |
| `[0x05000,0x3e000)` | image slot 0, 0x39000 bytes |
| `[0x3e000,0x77000)` | image slot 1, 0x39000 bytes |
| `[0x77000,0x80000)` | system FIM |
| `[0x80000,0xb0000)` | preserve, including older FIM records near 0x90000 |
| `[0xb0000,0xb3000)` | application FIM |

`pack/ota_inspect.py` accepts a raw flash dump and reports both header
checksums, fields, the exact SDK sequence choice, and the selected image's
byte-sum status. It is read only. A packed download-tool image or the SDK
`Demo/OTA_WIFI/opl1000_ota.bin` transfer file is not a raw flash dump and must
not be passed as one. That sample contains a valid SDK-shaped header at file
offset `0x3000` (project 1000, chip 2, firmware 3, sequence 1, image size
90276), but the file is a transfer package, not a complete captured 1 MiB
flash layout.

Run python3 platforms/OPL1000/pack/ota_inspect.py DUMP with
--check-new-config only for first installation. It requires exactly 1 MiB
and an erased application zone. Existing OpenBeken settings should occupy
this zone after installation. Preserve them during upgrades. Earlier evaluation
builds used 0x90000. Do not automatically import that area, which overlaps
populated FIM groups on three examined boards. Save settings separately before
changing layouts. The inspector checks occupancy, not ownership or board identity.

The paired synthetic fixture puts distinguishable `OLD-A` and `NEW-B` payloads
in separate slots and uses SDK sequence values `0xfffd` and `0xfffe`. The
completed model update wraps to sequence 1 in slot 0, exercising the exact
special case in `MwOta_BootAddrGet_impl` / `MwOta_Init_impl`.

The ARM fixture additionally uses the real SDK loader at zero and two
OpenBeken slots with distinct header versions. It models SPI reads, M3 remap
and peripheral boundaries. A torn B header selects A. A corrupted B patch
with a valid header makes the loader try B without returning to A. Valid
patches reach SDK initialization through the A2 ROM. M0 payloads are checked
in memory. M0 execution, runtime radio behavior and physical recovery are open.

## NOR and failure model limits

`pack/ota_model.py` models sector erase, one-to-zero programming, the inactive
slot update order (erase, chunks, byte-sum verify, header commit) and reboot
selection. Tests cut before, during and after header-sector erase, between slot
sector erases, at an image chunk boundary, during metadata programming, during
verification and during first boot. Configuration-region sentinels are checked
across update.
The model deliberately reports that a post-commit boot failure remains on the
new slot: this SDK code has no demonstrated first-boot rollback or recovery
state.

These tests do not establish behavior during a physical brownout inside one
flash command, image/board compatibility, boot-agent installation, physical reset handoff,
M0 pairing, calibration retention, internal-PMU compatibility, or a wired
recovery method. The selector does not compare project/chip IDs against the
currently running device. The current sample fixture is not evidence for all
board or silicon revisions. The SDK initialization invokes `Boot_CheckWarmBoot`
before its update selection flow, but a cold boot through the agent remains a
separate path to prove.

## Reproduce

Run the pure offline fixture tests with Python 3:

```sh
python3 -m unittest discover -s platforms/OPL1000/tests -p 'test_ota*.py' -v
```

To additionally compile and call the actual selector functions extracted from
the pinned SDK (`MwOta_HeaderSeqNumGet_impl` and
`MwOta_BootAddrGet_impl`), run under WSL with a host C compiler and the pinned
SDK checkout:

```sh
OPL1000_SDK="$PWD/sdk/OpenOPL1000" \
  python3 -m unittest discover -s platforms/OPL1000/tests -p 'test_ota*.py' -v
```

The compiled harness and synthetic 1 MiB dump are temporary files. No target
flash access, update write, network transfer, build publication, or firmware
programming occurs.
