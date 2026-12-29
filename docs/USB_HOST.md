# USB MIDI host

Enable `FELUCCA_USB_HOST=1` before including `chip/usb.c` in the application's single
compilation unit. The default is 0; `FELUCCA_LOADER` always forces it to 0. There is
no UI, saved setting or automatic mode change in the BSP. Boot starts as a device.

## Application contract

Use the existing `usb_start()`, `usb_poll()` and `usb_retry(now_ms)` device API.
For host mode:

- Keep `fm1_ms` advancing in an interrupt, including during enumeration. It must use
  the same monotonic millisecond clock as `now_ms`. Host waits and EP0 timeouts feed
  the watchdog; without that interrupt clock they cannot finish.
- Call `usb_host_switch(1)` from the main loop to request host mode, or pass 0 to
  return to the computer-facing device. Call `usb_host_task(now_ms)` every main-loop
  iteration, followed by `usb_retry(now_ms)`. Switching off makes device retry due
  immediately. Do not call `usb_start()` directly while hosting.
- Keep calling `usb_poll()` from the existing 2 kHz USB poll interrupt on CPU0.
  Main-loop enumeration owns the SIE until it publishes the connected state;
  afterwards only that poll interrupt accesses the host endpoints. Keep audio and
  other interrupt code out of the SIE. Enumeration blocks the main loop, sometimes
  for seconds with a hub or an unresponsive device; interrupts continue running.
- `usb_host_active()` follows the selected port mode; `usb_host_connected()` means
  that a MIDI endpoint is running. `usb_host_message()` consumes the latest
  `UH_MSG_*` transition (NONE, ON, OFF, MIDI, NOMIDI, LOW or LOST). It is one latest
  message, not a queue. The application chooses how to present it.
- Incoming channel messages and clock/start/continue/stop enter the existing MIDI
  ring with source 1 and `fm1_ms` timestamps. Drain it normally. Host input drops
  cable numbers and ignores SysEx, including update/editor commands.
- `usb_host_raw(1)` (main loop) hands the device's input to the application instead:
  `usb_host_rx(&packet)` returns its USB-MIDI event packets as they came, every cable
  and SysEx too, without CIN 0 padding, from a ring of 64 (0 when none waits). A full
  ring leaves the packet in the endpoint until there is room. `usb_host_raw(0)` drops
  what waits and returns to the MIDI ring. Off by default; nothing changes while off.
- With `FELUCCA_USB_HOST_NAME=1` too, `usb_host_name()` returns the connected
  device's product string (its iProduct, in the first language it lists), read once
  at enumeration after SET_CONFIGURATION: ASCII, other characters as `?`, at most 31
  characters. It is empty while nothing is connected, and for a device without a
  product string or whose string request fails; the connection does not depend on
  it. The default (0) leaves the host code and its requests as they were.
- Use `midi_out_try(packet)` to enqueue a four-byte USB MIDI 1.0 event on cable 0;
  0 means disconnected, no OUT endpoint or ring full. `midi_out_event` retains its
  existing fire-and-forget API. `midi_out_room()` and `midi_out_link()` expose output
  capacity and connection generation. The application supplies valid event packets.
- Consume and clear `midi_usb_lost` in the CPU0 MIDI consumer. Discard input events
  from the old USB session and release its held notes/pedals while retaining local
  and TRS owners. Arrange output note/pedal cleanup on a changed link before new
  notes: a lost session can include an OUT packet with an uncertain ACK. The BSP
  drops stale queued output; it cannot reconstruct the application's note owners.
- `usb_detach()` stops either mode and prevents further task/retry attachment.

Host entry stops USB audio streams, CDC and pending device SysEx/mirror traffic.
CDC descriptor preferences can change while hosting; they apply on return to device
mode without touching host DMA. USB device audio services stay gated by `usb.up` and
`usb.config`, both zero while hosting. Keep using the existing `RING_PUBLISH()` barrier.

## Mass storage (USB sticks and card readers)

With `FELUCCA_USB_HOST_MSC=1` too, a device with no MIDI interface is probed for a bulk-only mass-storage
interface (class 8, subclass 6 SCSI, protocol 0x50; both bulk endpoints 64 bytes). Found, it is configured and
`usb_host_message()` reports `UH_MSG_MSC`. A MIDI interface wins when a device has both; behind a hub the first
usable device wins. The session belongs to the main loop: the 2 kHz poll only watches the cable for it.

The class's commands are the caller's (SCSI in CBWs). The transport, main loop only, while `usb_msc_ready()`:

- `usb_msc_session()`: the session's number, another after the drive is found again (0: none).
- `usb_msc_out(p, n)`: n bytes out (a CBW, a write's data), each 64-byte packet waited for until ACKed.
- `usb_msc_rx_req(0, 0)`: the packet stays in `usb_msc_rx_buf()` (64 bytes), read before the next request.
- `usb_msc_rx_req(p, room)` then `usb_msc_rx_poll(room, &done)`: one packet in, asked for and looked at without
  waiting (the controller keeps asking while the device NAKs). It lands in `p` by DMA when `p` is word-aligned
  with 64 bytes of room, else through a bounce buffer. `usb_msc_rx(p, n, ms)` waits for a whole transfer.
- `usb_msc_clear(in)`: CLEAR_FEATURE(ENDPOINT_HALT) after a stall (`USB_MSC_STALL`); `usb_msc_reset()`: the
  reset recovery (BOT 5.3.4).
- `USB_MSC_GONE`: 16 errors in a row, 500 ms without an ACK or a packet, or the cable pulled. The session ends and
  `usb_host_task` looks for the device again (`UH_MSG_LOST`, then `UH_MSG_MSC`).

The port gives no 5 V: a stick or reader needs a powered OTG Y-cable or a powered hub.

## Devices and power

Full-speed USB MIDI 1.0 streaming interfaces, bulk or interrupt IN and/or OUT, are
supported, directly or behind one hub (up to seven ports). The first usable
interface/alternate setting wins; its endpoints share one device address. Endpoint
packets are at most 64 bytes. Configuration descriptors are read up to 320 bytes.
Output-only synths and input-only controllers are supported.

The PHY setup does not supply 5 V VBUS. Use a powered hub or powered adapter. USB-C
CC wiring and power negotiation depend on the board and adapter. Low-speed devices,
nested hubs, MIDI 2.0, controller SysEx and device-specific LED protocols are not
supported. While one device is active, another hub port is not scanned.

Unsupported or unresponsive direct devices are probed once per attachment; unplug/replug
or toggle host mode to try again. Idle hubs remain configured and check one port's
connection-change status every 100 ms, probing only changed connections. Empty hubs
and non-MIDI devices do not cause periodic bus resets or power-good waits. A hub
that stops answering waits for root unplug/replug or a host-mode toggle.

OUT DMA and queue slots are retained until ACK. NAK/transient errors retry the same
packet/toggle. A stall, 16 errors or 500 ms without completion stops the session and
returns recovery to the main loop. Input back-pressure leaves RX data pending.
Disconnect detection requires 16 idle samples (8 ms at 2 kHz), so one SE0 sample
during a packet does not disconnect it. Connection faults trigger re-enumeration.

## Verification

Run `tests/run_usb_host_tests.sh` with a host C compiler. It runs the production BSP
USB source against a keyboard/hub/storage SIE model under ASan/UBSan: parsing,
malformed/truncated descriptors, full input ring, direct/hub duplex I/O, ACK-owned
output, NAK/errors/stalls/timeouts, input/output-only endpoints, disconnect/reconnect,
idle hubs and unsupported devices without repeated resets/waits, downstream hot-plug, the product string (FELUCCA_USB_HOST_NAME),
audio/CDC mode handover, host-disabled builds and forced device-only loaders.

Melodee's original host input was reported working by its contributor and maintainer.
This adaptation and the later output logic still need physical testing: powered-hub
input, output to a synth, simultaneous input/output, unplug/replug, and return to
computer-facing MIDI/audio/update. Measure interrupt deadlines under sustained MIDI
traffic in the consuming firmware; host-model tests cannot establish real-time audio
headroom. No package is flashed or published by this port.

Source commits, both authors and MPL permission are recorded in [NOTICE](../NOTICE).
