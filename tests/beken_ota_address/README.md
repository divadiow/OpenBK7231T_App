# Beken OTA address regression checks

Run from the repository root:

```sh
python3 tests/beken_ota_address/run_tests.py
```

Python 3 and a host C compiler (`cc`, or `CC`) are required. The packager comparison also needs the pinned `sdk/beken_freertos_sdk` checkout; that one test explicitly skips if the SDK is absent.

The suite compiles `HAL_Beken_OTAPartitionStart()` directly from the production C file for BK7231N, BK7231N ALT, BK7231T ALT and BK7238. Only the embedded SDK partition lookup is replaced with a host fixture. Expectations come from the retained/default bootloader layout and the existing dynamic BK7238 layouts.

The integration check runs the real SDK packager wrapper with its default 2 MB BK7231N arguments in a temporary directory. It stops at the external packager invocation, reads the selected bootloader binary, and compares that binary's FAL `download` record with the production function's outgoing OTA address. It does not run the packager, change build outputs, or access a device.

The concrete regression caught is an upload to `0x132000` while the selected BK7231N 1.0.1 bootloader consumes updates from `0x12A000`. Missing/empty SDK tables must retain that N address too. Other chips retain the existing table lookup and fallback, including BK7238 `0x132000` for 2 MB and `0x286000` for 4 MB.

This is a compatibility correction for the default BK7231N bootloader. It does not detect or support arbitrary custom bootloader layouts, verify the HTTP transfer, or prove an update succeeded on hardware.
