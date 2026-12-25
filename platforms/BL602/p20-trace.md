# BL602 P20 startup trace for issue 2268

This application uses stock pin setup. It does not carry the GPIO0–2 test or suppress button events. It assumes a development board where GPIO20 is available, with no external flash on that pin.

1. Install OpenBL602_p20trace_OTA.bin.xz.ota from the Web App OTA tab. Leave P20 unconnected. No relay, switch or MQTT broker is needed.
2. In Config > Configure Module set P20 to Btn with the first channel field set to 1. Leave P3 and P21 unassigned. Keep other controls off channel 1. Save.
3. Under Configure Startup set channel 1 to 0 and save. Use default button timings, flags 6 and 41 off, and no scripts controlling channel 1.
4. Restart from the web page. Do not press any buttons. Open the device home page, scroll to BL602 P20 boot trace #2268 and copy the block at 40/40. Repeat after disconnecting all power for 15 seconds. Each reboot replaces the previous trace.

ENTRY samples CFG10 (P20 low half, P21 high half), IN, OUT and OE at application entry. BEFORE is immediately before the input pull-up setup. Init Btn is the actual first sample stored by NEW_button_init. AFTER is a fresh snapshot immediately following that sample. No logging or additional reads are inserted between input setup and the initial sample.

The 40 rows show elapsed microseconds since setup, input at the button handler, debounced level, debounce accumulator in ms, state after the handler, channel 1 and event on state transition. For Btn, low means active. State 0 is idle, 1 pressed and 2 waiting for another click. A low initial value followed by high readings and DOWN, UP, CLICK with channel 1 changing to 1 would reproduce the suspected false press. The trace captures the first 40 polls, not subsequent manual presses.
