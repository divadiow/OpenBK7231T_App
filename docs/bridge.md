# Bridge driver

Bridge drives a latching relay through two active-high outputs. Both outputs
go low after a pulse. The channel is a requested state. There is no contact
feedback, so the channel cannot tell you whether a relay moved.

## Existing configurations

Leave the configuration unchanged to keep the usual startup behaviour.
At driver start, zero stays idle and nonzero requests a forward pulse.
An integer change to OFF requests reverse. PWM-only updates after start
do not request movement. The latest target wins while a pulse is active.
An opposite pulse waits until a later quick tick. Independent pairs may
pulse together, including pairs sharing a channel.

Pair the lowest BridgeFWD GPIO with the lowest BridgeREV GPIO, then the
next lowest of each, and so on. Set both labels in each pair to the same
channel. For compatibility the forward channel controls the pair, even
when labels differ. Extra reverse pins participate in this ordering and can
shift every pair. Check the wiring before changing roles. Missing reverse
pins or invalid forward channels prevent the entire driver from starting.

## Optional startup policy

Use `BridgeStartup <frames> <sync> <serial>` **before** Bridge starts.
On LittleFS builds put it on its own line in early.bat. With automatic
driver startup already disabled (flag 36), run it before `startDriver Bridge`.
Ordinary startup commands can be too late when autostart is enabled.
The command rejects calls while Bridge is running.

| Argument | Meaning |
| --- | --- |
| frames | 5 to 10000 quick ticks. Use the pulse length specified for the hardware. |
| sync | 0 keeps OFF idle. 1 sends a pulse even for OFF on the first service of each pair. |
| serial | 0 allows parallel pairs. 1 services one pair at a time in round-robin order for the entire run. |

For example, on a bench fixture using five ticks, `BridgeStartup 5 0 1`
sequences relays without an initial OFF pulse. `BridgeStartup 5 1 1`
also drives initially OFF pairs in reverse. Synchronisation requires equal
pin counts and matching labels. A later script can still change the target
and trigger a second pulse. Set the intended channel startup values first.

Editing the Bridge pin map cancels pending sync and serial options.
Sync and serial are consumed by the next start attempt, including a failed
one. Repeat the command before a manual restart if required. Pulse length
persists in RAM until changed or rebooted. The default is 50 ticks.
`BridgePulseLength` still applies to subsequent pulses only. A late change
cannot shorten a pulse already in progress.

## Behaviour changes and limits

- Stopping releases both pins. Changing a bridge role or primary channel,
  or clearing the pin map, stops Bridge before the edit. Restart after all
  edits. A failed start can be retried directly.
- The driver no longer writes its sampled Boolean back to the channel.
  Nonbinary inputs can therefore retain their numeric value. Use 0 and 1
  for relays.
- Quick ticks start pulses. Cutoff runs independently of quick ticks and
  the driver mutex. Both pins go low before a reversal. Serial mode also
  leaves a gap between pairs.
- A frame uses the platform's nominal quick timer interval, including
  rounding down to whole ticks (24 ms on the tested Beken builds).
  BL602 uses the same 25 scheduler ticks as its quick thread. Late or
  back-to-back callbacks no longer change the length of a pulse.
- Beken uses one hardware timer for all pairs when available. The timer
  stays reserved until Bridge stops. Start other timer users first if they
  need priority. With no timer available, Bridge uses a FreeRTOS task as
  it does on BL602 and RTL87X0C. Once allocated, the task stays in RAM
  until reboot. If neither method is available, outputs stay off.
- Interrupt masking can delay cutoff. The task also depends on scheduler
  availability. Allow for these delays when selecting a pulse length.
- Enabling Bridge on RTL87X0C means existing Bridge pin roles on that
  platform can now autostart. Check assigned pins and restored ON values.
