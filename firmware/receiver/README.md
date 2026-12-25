# DangoFBT-Receiver

## Serial ports and updater mode

Normal USB exposes SlimeVR Compatible HID input, the Receiver console and **Tracker Console**.
The second CDC port stays enumerated and idle until attached. Opening it requires
DTR. The HID control endpoint handles ordinary output reports. No host helper is
needed.

**Turn off radio test mode before using Tracker Console.** If you started a
group throughput test, enter `send all test off` on the main port. In test
mode the tracker can accept a command while holding back its reply. If a
command changes settings, check the result before sending it again.

1. On the main port, use `list` and select a paired tracker with `attach <id>`.
2. Open Tracker Console and wait for `Attached`. Use `help`, `info`, `sensor` or
   another Tracker command. Send one line at a time. Close the Tracker's own
   wired console first. Wired DTR takes priority.
3. Use `detach` on either port to end the session. A USB reset or a lost radio
   session discards unsent input. Check the device state before retrying a
   command that lost its reply. A Tracker without the relay firmware will
   time out without receiving commands.

The Receiver edits and encodes lines, handles USB flow control and retries lost
fragments. It buffers up to 512 bytes of out-of-order reply data for the active
console. When a missing fragment arrives, output resumes in order. The tracker
keeps unacknowledged bytes in its 2 KiB ring until the receiver has staged them
for USB. Common commands fit in one PONG. Other lines take one exchange per
two characters including the terminator, usually about one second per exchange.
Lines support 127 printable ASCII characters. The Tracker runs its normal
command handlers. It advertises its applied TDMA epoch in PING. A console
fragment may use a PONG only when the epoch matches and other controls are
idle. Neither packet grows. Output uses space left after motion and events,
or an otherwise idle opportunity. Output can stall at full load. The shared
2 KiB output ring reports truncation if it fills.

For **either** Receiver or Tracker RAM OTA, enter `ramota on` on the main port
before launching the updater. USB reconnects, briefly interrupting HID, and
the second port disappears. Recheck the Receiver selection after reconnecting.
Run the updater after reconnecting. Use `ramota off` after a Tracker update or an
aborted update to restore both ports. A Receiver reboot also restores both.
Update BEGIN is refused in dual-serial mode. The UF2 recovery drive is independent.

The BL702 driver assigns one direction to each nonzero endpoint number.
Endpoints 1–3 carry the Receiver CDC interface and 4 carries HID IN. In normal
operation 5–7 carry the second CDC interface. In update mode 5 becomes HID OUT,
preserving the installed RAM engine's interface 2 and endpoints 0x84 and 0x05.

Verbose statistics, backtraces and `ZCSTACKS` require `ZC_DIAGNOSTICS=1` on the
Make command line. The larger TDMA histograms use `ZC_TDMA_DIAG=1`.

## Direct link settings

PCB2 drives the RFX2401C at a fixed **0 dBm** from the BL702. The
receiver requests **120 TPS and automatic tracker TX power** at startup.
On the main receiver console, `link` reports the receiver output and
radio state separately from the tracker power policy, requested rate
and current slot width. With six active trackers and a healthy link,
the default slot width is 44 ticks. Settings revert to the defaults at
each restart.

* `link rate 120` and `link rate 150` request faster scheduling for up to six
  active trackers. Use `link rate normal` for the original timing policy
  (48 ticks with six trackers). Allow a few seconds for a new TDMA epoch. The loss
  controller can widen slots. Larger groups retain the usual policy.
  The rates describe available slots. Quiet trackers keep suppressing
  unchanged poses.
* With `link power auto`, compatible BL702S trackers start at +14 dBm
  and can drop to +10 dBm for data. The receiver needs three consecutive clean windows per tracker
  with at least eight samples per window, all at −50 dBm or stronger.
  Renewal tolerates signals down to −58 dBm. These are conservative bench
  thresholds. Check range and battery current in the intended placement.
* `link power full` stops renewals. Grants expire after 960 ms at most.
  An ordinary PONG or a failed PING cancels a grant. PING and reliable
  control traffic stay at full power. PCB2's own radio power stays at
  0 dBm before its front end.

Power negotiation reuses spare bytes in the existing PING/PONG exchange.
It requires an idle Tracker Console and matching TDMA epoch. Close wired
Tracker consoles during measurements. Older trackers never advertise the
capability. With auto enabled, `link` shows clean windows and grants by
tracker. Use two readings of the tracker's `info` counters to count frames
actually sent at each power.

The receiver checks that the radio keeps listening even when no interrupts
arrive. `RX idle retries` counts attempts to resume reception when the
hardware went idle. After four seconds without an accepted packet on a
previously active link, the receiver reapplies its current channel and power
once, preserving pairings and queued packets. This increments `silent
restarts` and can also happen when the last tracker powers off. A new
packet arms the check again. `TX timeouts` counts missed transmit completions.
All three counters reset on reboot.

To exercise the normal payload path on stationary devices, issue
`send 0 test on 120` separately for each ID, substituting the desired
ID and rate. The group command `send all test on` overrides slot width
and can crowd out status records. Finish with `send all test off`,
`link power auto` and `link rate 120`.

## DangoFBT-Receiver PCB2

[Receiver schematic](../../hardware/pcb/receiver/SCH_Receiver_2026-12-25.pdf) ·
[PCB2 pin definitions](../boards/pcb2/pcb2.h) ·
[PCB designs](../../hardware/pcb/)

PCB UUID `44b05284ab7a48c0`, BL702S-A0-Q2I, 512 KiB, 32 MHz XTAL, native USB on GPIO7/8.
Keep the SlimeVR Compatible HID + CDC transport, wire v2, TDMA, channel mapping and receiver OTA engine.
This is **not** the BL702S tracker profile and **not** the default M0sense receiver.
From the workspace root:

```sh
export PATH="$PWD/toolchain/riscv64-unknown-elf-gthread/bin:$PATH" BL_SDK_BASE="$PWD/bouffalo_sdk"
gmake -C firmware/boot2 CHIP=bl702 BOARD=bl702dk BOOT2_BOARD=pcb2
gmake -C firmware/receiver CHIP=bl702 BOARD=bl702dk ZC_BOARD=pcb2
gmake -C firmware/ram_update OUT="$PWD/firmware/ram_update/build_pcb2"
sh firmware/tests/pcb2_fem_test.sh
```

For first install, hold SW0, press and release SW1, release SW0. Confirm the ROM port by USB
location, set `ROM_PORT` to that device, then run:

```sh
"$BL_SDK_BASE/tools/bflb_tools/bouffalo_flash_cube/BLFlashCommand-macos" \
  --interface=uart --chipname=bl702 --baudrate=2000000 --port="$ROM_PORT" \
  --config="$PWD/firmware/boot2/flash_pcb2_full.ini"
```

This programs boot2, partition table, app and receiver OTA engine at 0, 0xE000, 0x10000 and
0x68000. PSM and factory are untouched. Reset with SW0 released. For later app updates use
`firmware/receiver/build_pcb2/build_out/dangofbt_receiver_bl702.uf2` and target `dangofbt_receiver_pcb2/bl702`.
Check the serial with `esb_ota.py --list` before selecting `-r N`. Do not mix board images:
the UF2 family is shared and the OTA tool can supply the *running* target even for a wrong file.

### RF and board checks

- TXEN = GPIO15, RXEN = GPIO26, push-pull without internal pulls. Both low through boot2,
  SDK startup and RF calibration. The vendor RF initializer can select +14 dBm internally;
  the app immediately selects **0 dBm at BL702 ANT**, before enabling the FEM. All ESB power
  requests map to this setting. A different LMAC readback blocks transmission. This is not
  a 0 dBm limit on the SMA output. RSSI remains the uncorrected radio reading.
- `lmac154_setExtPA(15,26)` selected function 16 on both pads, but GPIO input samples stayed
  `0/0` during continuous RX on the bring-up MCU, including after a channel restart. Treat native
  switching as unverified. Use software GPIO: `0/1` while listening, `1/1` for TX (TXEN wins).
  Hardware auto-ACK is disabled. The common driver asserts TXEN 5 µs before triggering LMAC,
  checks the pin, and drops TXEN on physical completion, failure or reset. Allow 5 µs back to RX.
  USB suspend/lost SOFs and radio stop shut the FEM down; a pending TX finishes first on suspend.
- GPIO14 is the active-low red LED. GPIO28 is SW0, active high; release before use. Existing
  receiver gestures apply (three clicks pair, two exit pairing, five-second hold and release
  clears pairings, ten seconds requests UF2). USB SBU is not wired for ISP. JTAG stays on 0/1/2/9.
- `info` identifies the build. `ZCSTACKS` reports LMAC power, TXEN/RXEN pad levels, PA starts,
  pin errors and flash capacity. Expect `0 dBm`, `0/1` and `524288 B` at idle on a configured host.
  On the assembled board with an appropriate RF load, scope both pins against RF, check conducted
  power, pair one tracker and check `esb tx`, `rx`, USB reports and return to `0/1` after replies.

### PCB2 boots into ROM ISP but the receiver never appears

Radio initialization runs before app USB startup. During radio initialization only, the PCB2
app requests a 25-second boot2 UF2 window on reset. If calibration hangs in IRQ 3, the existing
30-second watchdog resets the MCU and `BL702BOOT` appears. Boot2 retries the app when the window
expires. Successful initialization restores the original boot flag immediately. No calibration
step is skipped and both FEM controls remain low during calibration.

For an FT4232H on channel A, capture the failing app **before** resetting it. Run from the
workspace root with the receiver as the only matching adapter, or select the adapter by serial.

```sh
openocd -s tools/openocd -f bl702.cfg -f pcb2_boot.tcl
toolchain/riscv64-unknown-elf-gthread/bin/riscv64-unknown-elf-addr2line -afi \
  -e firmware/receiver/build_pcb2/build_out/dangofbt_receiver_bl702.elf "$PC" "$RA"
```

Use the PC and RA from the snapshot and the ELF matching the flashed app. `BOOT_STAGE`
`0xa3000010` means radio initialization has started, `0xa3000011` means it returned. If
repeated samples land in `kcal_core` with bit 16 of `0x40001248` clear, check the RF supplies
at their local capacitors. `RF_TOP_AON` bit 1 is the LDO15RF enable request, not a voltage
measurement. Pin 18 (AVDD15) is an internal regulator output. Do not drive it externally.

## M0sense (default)

```sh
gmake CHIP=bl702 BOARD=bl702dk
```

`build/build_out/dangofbt_receiver_bl702.bin` is the app image for 0x10000. The build rewrites its boot header to carry the real body SHA-256 (`tools/uf2.py`, shared with the tracker), checks that it fits 0x10000..0x67FFF (0x58000 bytes), and writes `dangofbt_receiver_bl702.uf2` next to it: 256-byte payloads from 0x10000, family 0x11de784a. `esb_ota.py` and the boot2 UF2 drive both take that file.

## Receiver self-OTA

For an existing PCB2 receiver, leave `--board` unset. The updater queries
the target reported by the installed firmware, including builds that
predate the rename to `dangofbt_receiver_pcb2/bl702`.

The receiver updates itself the way trackers do: from a RAM engine, without staging. Use the bundled `tools/esb_ota.py` (receiver id 0xFE, HID reports 0xF0..0xF7, protocol 1).

1. Once per receiver, provision the receiver engine region at 0x68000. Build it with `gmake -C firmware/ram_update OUT=<abs dir>` and use `region_receiver.bin` (the same build writes `region_tracker.bin` for trackers). Copy `region_receiver.uf2` (same build, based at 0x68000) onto the boot2 UF2 drive, or write `region_receiver.bin` at 0x68000 with ROM ISP. Byte 52 of the 64-byte OTAW header names the role: 1 for the receiver, 0 for the tracker. Each app refuses the other's region; BEGIN then fails with ERROR and the receiver keeps running.
2. Enter `ramota on` on the main Receiver port and wait for USB to reconnect. Check the running firmware with `esb_ota.py --receiver-info`. It reports board target `m0sense/bl702` or `dangofbt_receiver_pcb2/bl702`, flash base 0x00010000, bootloader "none", the image size and the build date.
3. Update: `esb_ota.py build/build_out/dangofbt_receiver_bl702.uf2 --receiver-update` and answer `y`. `-b m0sense/bl702` skips the info query; `-r N` selects one of several receivers (`--list` shows them).

The app answers QUERY_INFO and validates BEGIN: protocol 1, size, packet count, flash base 0x10000, board target. Refused during a tracker OTA, pairing, a channel change or data collection. It then checks the region's SHA-256 and role, stops the radio, gives the hardware watchdog to the engine and jumps (`firmware/platform/src/zc_enter_ram.S`). The engine (`firmware/ram_update/receiver.c`, `usb.c`, `usbhw.c`) keeps the USB device as the app enumerated it: same address, configuration and endpoints. It polls the controller with interrupts off. `esb_ota.py` keeps its handle throughout:

- HID IN 0x84 / OUT 0x05 (64-byte reports). STATUS READY on entry, then RECEIVING with `next_seq`/bytes. DATA must arrive in order (a gap is SEQ_ERROR); the OUT endpoint NAKs while flash is busy, which paces the tool. After the last packet the engine checks the tool's CRC32 and the boot header's body SHA-256. VERIFY answers VERIFY_OK or VERIFY_FAIL. ACTIVATE writes the boot header last, re-verifies, sends COMPLETE and resets. ABORT (0xFE or 0xFF) sends ERROR and resets.
- EP0: GET_STATUS, GET_DESCRIPTOR (device, configuration), GET_CONFIGURATION and GET_INTERFACE are answered. CLEAR_FEATURE, HID SET_IDLE and CDC SET_CONTROL_LINE_STATE are acknowledged. Everything else is STALLed. A bus reset ends the session at once. The CDC console stays silent during the update.
- RAM after the jump (engine owns all of it): code and constants at 0x42014000 (about 5.7 KiB, executed through 0x22014000), BSS at 0x42024400 (about 5 KiB), 8 KiB stack above it, entry arguments plus the copied USB descriptors at 0x4202F000 (432 bytes). Flash goes through the ROM SFlash driver; the USB FIFOs are in the controller.

Failure policy is the tracker engine's. Nothing changes until the first 4 KiB have arrived; an ABORT or timeout before then returns to the old firmware. From then on the old boot header is erased, and any failure (VERIFY_FAIL, FLASH_ERROR, SEQ_ERROR, ABORT, 20 s without progress, USB bus reset, `--no-activate`) leaves the board in boot2. Boot2 stays in UF2 mode while the app header is invalid: copy `dangofbt_receiver_bl702.uf2` to its drive. Before any reset the engine waits (up to 10 s) for the BOOT button (GPIO28) to be released.

Host tests: `uv run --no-project --python 3.12 python firmware/tests/receiver_ota_test.py build/build_out/dangofbt_receiver_bl702.bin <region dir>` drives the real `esb_ota.py` through a fake hidapi into the receiver app and engine code, with an endpoint-level USB model (set `BL_SDK_BASE` outside the main checkout).
