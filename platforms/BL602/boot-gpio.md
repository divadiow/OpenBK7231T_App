# BL602 GPIO capture for OpenBeken issue 2362

This diagnostic build preserves normal GPIO setup. The relay may still switch briefly during boot. Disconnect the load before testing. For a mains plug, keep the enclosure closed and use OTA and the web page only.

1. On standard OpenBL602, upload OpenBL602_bootgpio_OTA.bin.xz.ota using the Web App OTA tab. For a bare BL602 dev board, the separate OpenBL602_bootgpio.bin is the application for Easy Flasher or OpenIOTFlasher.
2. After the automatic reboot, open the built-in device home page and copy the line starting with BL602 bl602_start near the bottom.
3. Remove power for at least 15 seconds. Reconnect power, wait for the device to come online, refresh the page and copy the new line. Repeat once if possible.
4. Report each line with boot type, device model, relay pin and polarity, whether the relay clicked and original flashing tool if known. Restore your usual firmware afterwards.

The values are hexadecimal. CFG0 and CFG1 are the GPIO0/1 and GPIO2/3 configuration registers at 0x40000100 and 0x40000104. OUT and OE are 0x40000188 and 0x40000190. The low four OE bits correspond to GPIO0 through GPIO3. The page displays a snapshot from application entry, never live readings. Only the current boot is retained.

Optional on an isolated dev board only, use UART0 at 2000000 baud, 8N1, no flow control. Capture GPIO16 TX with a 3.3 V UART receiver and common ground, starting before reset. The web page works independently of UART logging.
