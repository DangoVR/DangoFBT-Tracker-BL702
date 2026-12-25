# M0sense passive listener

This firmware turns a spare receiver into a listener for one network
on ESB channel 84 (LMAC channel 26, 2480 MHz). It appears as
**DangoFBT Listener BL702**, a single USB CDC interface. The application
does not pair, transmit frames, acknowledge packets, modify settings or
register as a SlimeVR HID device. Hardware auto-ACK is disabled. The network
filter is set at build time. Only metadata for valid addressed
wire-v2 data, composites and PING/PONG is exported.

## Capture

From the repository root, substitute the listener's serial port for
`/dev/cu.usbmodemEXAMPLE1` and run

```sh
uv run --no-project --with pyserial python tools/listener.py /dev/cu.usbmodemEXAMPLE1 --seconds 60 > p1.csv
uv run --no-project python tools/listener.py --summary p1.csv
```

The summary uses the interval between the first and last observation
and reports median RSSI separately for data and PING. Each break marks
a nonconsecutive sequence number in that stream, including repeats or
resets. A break alone cannot establish a loss at the main receiver.
The summary rejects discontinuities in the listener's own record numbers.

Omit the duration to run until Ctrl-C. Status goes to stderr. For direct
CDC use, assert DTR and send newline-terminated `info`, `start` or `stop`.
The radio listens continuously. Streaming begins on request and stops
when the port closes. A new capture starts with live observations.

* `host_s` is a host monotonic timestamp per read batch. Use `device_us`
  for timing on the air. It records the receive callback time and wraps
  every 2^32 µs, about 71.6 minutes. The two time origins differ.
* `number` counts all accepted metadata records since boot, even while
  streaming is off. Within a capture, check it for USB or queue losses.
  Compare status counters at each end of the run. `channel_crc_fail`
  includes undecodable traffic from any sender. `dropped` counts queue
  overflows. `tx_done` and `hw_ack` should both remain zero.
* `id` identifies the tracker. `type` is decimal. 240/241 are PING/PONG
  with an independent echoed counter. Exclude both before comparing the
  modulo-256 `seq` of successive data frames per tracker. A composite (254)
  consumes one sequence number. Reboots and long outages break continuity.
* `rssi_dbm` is signed raw listener RSSI, including for replies sent by
  the main receiver. `body_bytes` excludes envelope and FCS. `motion`
  counts motion records in this frame. Repeated poses count separately.
  Listener RSSI and gaps describe the P1 antenna path only.

## Build and recovery

Use the configured SDK and toolchain from the repository root. Replace the
example address with the serving receiver's `Device address` from `info`.
The listener supports addresses beginning with `C000`. Omitting
`LISTENER_RECEIVER` builds for the example address.

```sh
export PATH="$PWD/toolchain/riscv64-unknown-elf-gthread/bin:$PATH"
gmake -C firmware/boot2 CHIP=bl702 BOARD=bl702dk
gmake -C firmware/listener CHIP=bl702 BOARD=bl702dk LISTENER_RECEIVER=C00012345678
```

Use only the application file
`firmware/listener/build/build_out/dangofbt_listener_bl702.uf2`. The SDK
also attempts to package an unused compressed OTA image for the absent
second firmware slot. The app UF2 uses the first slot at 0x10000.
The listener supports the existing `tools/app_to_iap.py` CDC magic. Confirm
the boot volume belongs to the intended M0sense by USB serial,
location and model before copying an app UF2. No dock
commands, bootloader changes or pairing changes are needed.
