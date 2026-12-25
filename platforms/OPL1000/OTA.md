# OpenBeken dual-slot updates on OPL1000 A2

This is an evaluation target for **A2 r3447, internal PMU, 1 MiB flash**.
The two files serve different purposes. Neither converts vendor firmware over Wi-Fi.

* **_WIRED.bin** is the initial installation at offset zero. It includes the
  pinned 132-byte SDK agent, two metadata sectors and OpenBeken in A with
  sequence 1. Install once using a wired programmer, including when moving
  from an earlier standalone OpenBeken PTCH build. A raw installation has no
  agent and cannot install this layout via HTTP.
* **_OTA.ota** is the only upload format. After checking the artifact hashes,
  wait for configuration saves to finish. Use Config → OTA on an already
  bootstrapped device. Keep power stable. A verified upload schedules a
  reboot. Check the version on the device after it reconnects. On an
  ambiguous final response, cold restart and check the running version
  before deciding whether to retry.

Use an isolated trusted network. Checksums detect corruption and accidental
package mismatches. They provide no source authentication. Retain wired
access. **A valid image that fails to start stays selected.** OpenBeken
boot counters and safe mode still operate when initialization reaches them.
They cannot recover a fault before that point. Do not deploy unattended.

## First installation and recovery

Save and verify two complete board-specific dumps. Confirm chip, PMU and
density independently. Check both complete slot ranges for data that the
board needs. The SDK support check alone does not prove density. Check
configuration space as described below. Stop on unexplained occupancy.
Preserve the backup off-device. Disconnect loads. For an authorized bench
installation, erase the sectors covered by the wired file, including both
metadata sectors, then program at zero. Programming FF bytes over stale
data cannot erase them. Read back the complete file and compare it
byte-for-byte before reset. Compare all untouched ranges to the backup.
Never use whole-chip erase. If a test image fails to start, recover via
the verified wired package with a fresh A header and erased B header,
preserving current system and application data. Keep the original full
dump for board-specific recovery. The programmer procedure still requires
physical validation.

## Commit protocol

The upload is a 32-byte little-endian envelope followed by six PTCH records.
It carries the eight-byte OBK2A2I1 family tag, payload length, IEEE CRC32,
SDK byte sum, CRC32 of the embedded 32-byte build identity, FIM base and
CRC32 of the first 28 bytes. The identity lives at M3 entry +192. The SDK
header is 24 bytes and stores the low 16 bits of the identity CRC as its
firmware field. Its extension stores the complete envelope.

The HTTP worker accepts a fixed Content-Length on POST /api/ota. It reuses
256 bytes of reply storage, takes the application FIM writer reservation
and checks the SDK startup snapshot, header pair and running payload.
Pending changes or a FIM fault block activation. It erases the inactive
header first and programs the destination a page at a time. The SDK SPI
lock is released between operations. The worker services the watchdog,
yields at sector erases and checks a 180-second budget between operations.
A stuck SDK operation is outside that deadline.

Readback checks the hardware records, M3 load ranges and record sums,
exact paired M0 tail, identity, full CRC and sum, and an erased trailing
word. The loader scans past the SDK length. A sector-aligned end needs
one more erased sector. The writer verifies metadata with the signature
erased, then programs the four signature bytes last. A failed final
acknowledgement locks out further uploads until restart. Sequence numbers
are odd for A and even for B, wrapping from B at 65534 to A at 1. This
matches the asymmetric SDK selector. No URL pull or arbitrary-offset
flash writes are exposed.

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

Run bash platforms/OPL1000/ci.sh for the generated packages, production C NOR
tests, linked Thumb HTTP uploads, SDK application selector, ROM loader and
first-boot stall experiment. Network, RTOS and flash peripheral boundaries
are simulated. The tests below separately check the older offline model.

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
