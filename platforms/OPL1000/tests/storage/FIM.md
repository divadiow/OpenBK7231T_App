# Hardware-free FIM verification

`test_sdk_fim.c` compiles the actual `mw_fim.c` from the pinned OPL1000 SDK
revision `8bd279476e628874894b6d810bfce13ab5761420`. The fixture replaces only
the flash and semaphore/boot boundaries. Its three-block NOR array survives
simulated FIM cold boots, enforces one-to-zero programming, and can fail or
partially complete selected program operations or reject an erase. The test
zone starts at `0xB0000`, matching the newly selected application-FIM location
outside the existing records found in the three captured flash dumps.

Run from Linux or WSL with `cc` and the pinned SDK checkout at
`sdk/OpenOPL1000`:

```sh
platforms/OPL1000/tests/storage/run.sh
```

To use another checkout, set `OPL1000_SDK_FIM_DIR` to its
`SDK/APS/middleware/netlink/mw_fim` directory. The wrapper fails if the SDK source is absent.

The SDK fixture checks repeated log rotation, cold-boot recovery, a corrupt
newest file header, interrupted append and each program boundary in a group
swap plus the following append. It also injects an erase failure. In this SDK,
`MwFim_GroupSwap_impl` ignores the erase return value after moving the group
status; the test confirms the new record remains readable after restart. This
is a code-path characterization, not a change to the SDK behavior.

Limits: this is real SDK FIM C with mocked low-level NOR, not an ARM execution
or board test. It does not model SPI timing, flash-controller behavior, torn
program units beyond the injected prefix, concurrent callers, firmware
migration/default-fill policy, or the complete multi-zone system layout. The
current fixture's simulated restarts retain a process-local flash array; it
does not validate filesystem durability or a physical power rail collapse.
Corruption coverage targets a newest file header. The FIM format does not
checksum file payloads, so payload bit corruption is not detected by this
middleware and is not asserted as recoverable.
## Production replacement path

The second sanitizer build includes the SDK APS_PATCH source and invokes
MwFim_PreInit_patch after the cold defaults. The packed ARM tests verify that
the actual SDK dispatch table points at the patched write and write-do
functions, and check both record sizes from the linked application table.
The 128-byte base test above does not describe the production swap algorithm.

The patched fixture exercises zone 1 group 1, 3584-byte config and 80-byte
FlashVars, 1000 replacements with cold reparsing, six torn program operations
and a failed old-sector erase after commit. Both files survive the simulated
restart. Another successful rotation follows. A failed swap can leave a
replacement sentinel in RAM, and an erase failure can return failure after
commit. Consequently the HAL blocks further access to either file until a
cold restart on SDK write failure. Transient writer contention remains retryable.
Both records are read before the first boot-count write.

Default fill is invoked with the same NULL defaults as the application.
Older records, version migration, permanent erase failures and power rail
behavior remain unqualified.
