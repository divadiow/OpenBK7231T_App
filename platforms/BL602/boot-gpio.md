# BL602 GPIO0–2 pull-up test

This is the second build for OpenBeken issue 2362. It uses the same application and SDK base as the read-only diagnostic. Use this on the development board with the previously reported pin configuration. It unconditionally removes the internal pull-ups on GPIO0–2 at application entry. Avoid boards relying on those pull-ups or using those pins for external flash.

Use OpenBL602_pu012_OTA.bin.xz.ota in the OpenBeken Web App OTA tab. OpenBL602_pu012.bin is the application for Easy Flasher or OpenIOTFlasher in normal BL602 write mode. Never raw-write this application at offset zero.

Copy both lines at the bottom of the built-in device home page after OTA, then again after a full power cycle. UART0 TX on GPIO16 also prints them at 2000000 baud 8N1. Both snapshots come from bl602_start, before the SDK initialises devices. AFTER is a fresh hardware read immediately after the masked writes. Later pin setup is unchanged.

Expected result for the 4 MB board if it starts with the previous register values

    BL602 bl602_start BEFORE CFG0=BB17BB17 CFG1=1103BB17 OUT=00000000 OE=00100000
    BL602 bl602_start AFTER CFG0=BB07BB07 CFG1=1103BB07 OUT=00000000 OE=00100000

Only CFG0 bits 4 and 20 and CFG1 bit 4 should clear. GPIO3 (upper half of CFG1), OUT and OE should stay unchanged. These samples describe application entry, not earlier boot ROM activity or the voltage at the relay.
