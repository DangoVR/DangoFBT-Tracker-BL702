# DangoFBT-Tracker

[BL702S schematic](../../hardware/pcb/tracker/SCH_Tracker_2026-12-25.pdf) ·
[Wiring reference](../../hardware/pcb/tracker/WIRING.md) ·
[PCB designs](../../hardware/pcb/)

From this directory, use the BL702 cross-toolchain and GNU Make. The default board is the Sipeed M0sense with its I²C QMI8658. The custom BL702S uses the same tracker application, VQF and radio protocol.

```sh
gmake CHIP=bl702 BOARD=bl702dk
gmake CHIP=bl702 BOARD=bl702dk ZC_BOARD=bl702s
```

The BL702S release binary is `build_bl702s_release/build_out/dangofbt_tracker_bl702.bin`, and next to it `dangofbt_tracker_bl702.uf2`. Its app partition starts at `0x10000` and ends immediately before `0x68000`.

### Sampling and idle power

BL702S requests a 400 Hz gyro and 100 Hz accelerometer with a 6 ms active
sensor loop. The LSM6DSV selects its 480/120 Hz pair. For example, with
oscillator correction a tracker can report 474.4/118.6 Hz. VQF integrates
each gyro sample from the FIFO and updates acceleration at its own rate.
The loop publishes the latest pose. Motion thresholds, TDMA and the
receiver determine the rate that reaches the host. Use `info` to see the
corrected rates, IMU identity and data power counters. M0sense retains its
200/100 Hz request and 9 ms loop.

The BL702S idle task executes RISC-V `wfi` with interrupts enabled. The
100 µs RTOS tick, clocks, USB and radio timers keep running. To compare
with a spinning idle task, add `ZC_IDLE_WFI=0` and use a separate build
directory. Battery current needs a separate measurement on the battery
rail. The dock powers the charger and cannot provide that measurement.

See the [receiver link settings](../receiver/README.md#direct-link-settings)
for the default 120 TPS schedule, automatic transmit power and overrides.

On BL702S, `test` reports cumulative new and repeated quaternion/acceleration
snapshots launched since boot. Take differences across a run. A new
snapshot means the sensor task published since the preceding launch. It
can still contain the same orientation or the previous acceleration sample.
At high test rates the sensor publishes every active loop so an 8 ms
heartbeat cannot round up to two 6 ms loops. Outside test mode the usual
motion thresholds and a 500 ms pose heartbeat apply. This keeps stationary
trackers visible during the receiver’s one-second broadcast scan. Board and
sensor INFO records use a 1 s interval after five reports at 150 ms intervals
on startup, sensor ID changes and link recovery. Check delivery separately
on the receiver or [passive listener](../listener/README.md).

### BL702S button power

**Hold SW0 until the LED changes from steady blue to steady green, then
release.** Use the same gesture in both directions. Leave reset alone.

Blue means keep holding. It appears immediately while running and can take
up to half a second while asleep. After about a second of blue, green stays
on so you can release without timing a blink. If you keep holding for about
five seconds total, the gesture cancels. Release fully and try again.

* **Going to sleep** starts a fade on release. Allow about 2–3 seconds for
  shutdown. Radio traffic stops and USB disconnects even on a powered dock.
* **Waking up** starts a fresh boot after release. Wait for the tracker to
  reconnect before using any click gestures. A short tap while asleep does
  nothing. A button held across shutdown has to be released before it can
  start a new wake gesture.

For the **boot2 UF2 drive**, tap SW0 twice within three seconds of USB
configuration. A single tap or a power hold cannot open the drive.

The nPM1100 handles charging independently. If the battery keeps the tracker
powered, attaching USB alone leaves it asleep. Wake it before a USB or radio
update. An external reset with SW0 released also starts the app. Holding SW0
during a hardware reset selects ROM ISP.

This is **pseudo-off**. The [tracker wiring](../../hardware/pcb/tracker/WIRING.md)
leaves the nPM1100 ship-mode input on TP4. SW0 is GPIO28, outside the direct
PDS and hibernate wake inputs. The power thread saves state and stops the
sensors. [The BL702S shutdown code](../platform/src/zc_button_off.c) stops
radio, USB, ADC and flash access, then gates the CPU in PDS3. A RAM loop
checks SW0 every 500 ms while idle and every 125 ms during a gesture. The
first high sample turns on blue. Eight more high samples turn it green.
Two consecutive low samples confirm release before the software reset so
the BOOT strap is low. RTOS ticks and sensor processing stay stopped.

Manual off draws standby current and does not monitor battery voltage.
The separate empty-cell path still hibernates and waits for a charger.
The console `shutdown` command retains the timed boot2 recovery window.
Button shutdown is blocked during OTA. M0sense behavior is unchanged.

### Console and diagnostics

Use `attach <id>` on the [Receiver](../receiver/README.md#serial-ports-and-updater-mode)
to control a paired Tracker through its second serial port. The Tracker's wired
CDC console retains simple line input, backspace, logging and the boot2 entry
sequence for setup and recovery. Enable local echo in the terminal if needed.
Opening the wired port with DTR takes priority over the radio session.

Production builds keep calibration prompts, warnings and errors. Add
`ZC_DIAGNOSTICS=1` to the Make command to enable verbose output, sensor
debugging, magnetometer debug logging, radio controls, NVS inspection,
backtraces and `ZCSTACKS`. This flag leaves the USB configuration unchanged.

### Measuring VQF on the BL702S

Build the optional benchmark from this directory after setting up the SDKs.

```sh
gmake CHIP=bl702 BOARD=bl702dk ZC_BOARD=bl702s ZC_VQF_BENCH=1
```

Install `build_bl702s_bench/build_out/dangofbt_tracker_bl702.uf2` on a BL702S.
Open its wired serial console and run `vqfbench 1200`. The command accepts
1–20,000 frames per phase. It runs below the live sensor and radio tasks,
with its own filter state. The release image omits the benchmark and counters.

Each BL702S frame uses four gyro updates, one accelerometer update and an observer
update. Every other frame adds synthetic magnetic data. The two lines report
still and moving inputs, how often VQF detected rest, and wall-clock p50 and
p90 in 8 µs bins. Task interruptions count toward the time. A value of 4,096 µs
means the percentile exceeded the histogram. Compare the output hashes only
across runs with the same frame count, profile and compiler settings.
See [measurements and limits](../../docs/footprint.md#vqf-precision-and-timing).
Reinstall the release UF2 for normal use.

### BL702S magnetometer calibration

Use `mag` to inspect the current settings and stored matrix. With the magnetometer
enabled, run `mag cal` and slowly tumble the Tracker through different orientations.
Turn it around several axes so the magnetic reading changes on all three axes.
Keep it away from moving magnets and large metal objects. The first fit needs
256 readings with enough magnetic movement between them. If it needs more
coverage, keep rotating. It retries after each 64 new readings. A failed
fit leaves the existing calibration in place.

`mag auto on` enables background calibration. A proposed update must pass
validation on later samples and a probation period before it is saved.
`mag auto off` disables background calibration. Detailed per-direction
statistics are available with `ZC_DIAGNOSTICS=1`. See the
[size and calibration checks](../../docs/footprint.md#bl702s-magnetometer-revision).

### Updating over USB: the boot2 UF2 drive

boot2 (`firmware/boot2/README.md`) shows a USB drive named **BL702BOOT**. Copy a `.uf2` onto it; the board resets into the new image when the whole file has arrived (macOS/Windows may warn that the disk was not ejected; that is expected).

- App: `build_out/dangofbt_tracker_bl702.uf2` (receiver: `firmware/receiver/<build>/build_out/dangofbt_receiver_bl702.uf2`).
- RAM OTA engine region: `region_tracker.uf2` (receiver: `region_receiver.uf2`) from `gmake -C firmware/ram_update OUT=<abs dir>`.
- boot2 itself: `firmware/boot2/build_bl702s/build_out/boot2_isp_bl702.uf2` (BL702S) or `firmware/boot2/build/build_out/boot2_isp_bl702.uf2` (M0sense) or `firmware/boot2/build_pcb2/build_out/boot2_isp_bl702.uf2` (PCB2). boot2 checks the whole image before it touches 0x0.

Opening the drive:

- **SW0 double tap**: plug the tracker into a USB host (on battery or unpowered, either works), then tap SW0 twice within 3 s of the host enumerating it. The tracker waits for SW0 to be released and reboots into the drive. The drive stays open while the host is connected and falls back to the app 3 s after the host goes away (10 s if no host configures it). The double tap is consumed: it does not also request IMU calibration. Outside the 3 s window SW0 keeps the fork behaviour below.
- **From the host**: `uv run --with pyserial python -I tools/app_to_iap.py /dev/cu.usbmodem<serial>1` sends `BOUFFALOLAB5555RESET` on the tracker CDC port; same explicit drive as the double tap.
- **No valid app** (never flashed, interrupted UF2 copy, failed RAM OTA): boot2 keeps the drive open (LED cyan) until an image is written.
- Stack-overflow resets (8 s), `ZC_BOOT_GUARD` images (25 s) and BL702S console shutdown (20 s) open the drive briefly. The app starts again when the window expires.
- Last resort: ROM ISP (hold SW0 while resetting) with `firmware/boot2/flash_bl702s.ini` or `flash_bl702s_full.ini`. This is also how a board with the old CDC-IAP boot2 gets the UF2 boot2 the first time.

The old CDC IAP flow (`tools/app_to_iap.py` + `tools/legacy/b2flash.py`, `tool_app_update.sh`, `deploy_app.sh`, `rescue_*.sh`, `boot2_update.sh`, `migrate_board.sh`, `b2*.py`, `eloader_cmd.py`, `boot2_handshake.py` and `flash_*app_only.ini` through boot2) is obsolete: boot2 no longer answers the eflash-loader protocol on USB. `app_to_iap.py` still works as the host-side trigger for the drive.

Use a guarded image for changes to startup on boards without a physical BOOT control. Build it with `ZC_BOOT_GUARD=1 gmake CHIP=bl702 BOARD=bl702dk ZC_BOARD=bl702s` and select the binary under `build_bl702s_guard`. Adding `ZC_BOOT_GUARD_SELFTEST=1` to the environment builds a pre-USB hang test in `build_bl702s_guard1`. On CE65 the watchdog returned that image to boot2 after about 31 seconds. Normal images run the task watchdog (below) instead of the boot guard. Host-triggered entry then depends on a running tracker CDC or the SW0 double tap.

## Radio v2, task watchdog and RAM OTA

- Radio protocol v2 (`firmware/platform/include/zc_wire.h`) is not compatible with older trackers or receivers. Flash both roles. Each tracker re-pairs once: the v2 pairing uses NVS ID 41, and the receiver clears its roster once (NVS key 261). The receiver counts frames from old builds (`radio wire v2 mismatch` in `ZCSTACKS`).
- Task watchdog (`firmware/zcompat/src/zc_watchdog.c`, `ZC_WATCHDOG=1` by default): the hardware WDT runs in reset mode, with one 30 s period; channel deadlines are 3 s (radio event task) to 14 s. A supervisor task reloads it only after every active channel (sensor, calibration, connection, radio event, ESB, power, button; receiver: roster, TDMA, radio event) has checked in. A missed deadline is a plain reset into the app, not into the boot2 UF2 drive. `ZC_BOOT_GUARD=1` images use the old USB boot guard instead. A lost receiver never powers the tracker off (`ZC_NO_PEER_SHUTDOWN=1`).
- TDMA slots are at least 20 network ticks (610 us, `ZC_MIN_SLOT_TICKS`, shared with the receiver): 2 ticks target offset, 100 us from target to radio trigger (measured 20..60 us, a few percent up to 100), 432 us for a 17-byte frame. A 16-tracker roster and `send all test on` use this floor. The BL702 radio enters RX by itself after every transmission; the driver turns it off again after a NoACK frame, because a listening radio refuses the next frame until it has heard somebody else.
- RAM OTA is on by default (`OTA_RAM=1`; `OTA_RAM=0` images refuse BEGIN with ERROR). Updates use the bundled `tools/esb_ota.py`, through the receiver's HID OTA reports (0xF0..0xF7, protocol 1). Trackers answer `--info` with board target `bl702s` (M0sense build: `m0sense/bl702`), flash base 0x10000, bootloader "none", image size and build date.
  1. Once per tracker, build the updater regions with `gmake -C firmware/ram_update OUT=<abs dir>` and copy `region_tracker.uf2` onto the boot2 UF2 drive (or write `region_tracker.bin` at 0x68000 with ROM ISP). Without it, or with the receiver's `region_receiver` there, BEGIN fails with ERROR. Receiver self-OTA: `firmware/receiver/README.md`.
  2. Every tracker build writes `build_out/dangofbt_tracker_bl702.uf2` next to the `.bin`. The `.bin` is rewritten so its boot header carries the real body SHA-256. The UF2 has 256-byte payloads at 0x10000 and family 0x11de784a ("M0SENSE BL702"; `esb_ota.py` ignores it).
  3. On the Receiver main port, enter `ramota on`. Wait for USB to reconnect and recheck the target. Run `esb_ota.py <build>/build_out/dangofbt_tracker_bl702.uf2 -t <id> -b bl702s`, one tracker per run. The receiver handles a single session: a second id in the same batch is refused with ERROR.

  After updating, enter `ramota off` on the Receiver to restore its second port.

  After BEGIN the tracker copies the updater into RAM. The receiver then serves only that tracker until the session ends; other trackers stop streaming and resume afterwards. The updater rewrites 0x10000..0x67FFF and never touches 0x0..0xFFFF. It checks the tool's CRC32 and the header's body SHA-256, and writes the boot header last after ACTIVATE. It feeds the hardware watchdog and gives up after 20 s without progress, so `--no-activate` leaves the board without a valid header. After any failure past the first sector (including `--no-activate`), the board stays in boot2 with the UF2 drive open: copy the tracker `.uf2` onto it.

## Custom board wiring

| Function | GPIO | Implementation |
| --- | --- | --- |
| LSM6DSV SPI0 | 23 SCK, 24 MOSI, 25 MISO, 26 CS | Mode 3, software CS held across each register/FIFO transaction. Startup checks the six SF2 pad routing bits before configuring these pins. |
| MMC5603NJ | LSM6DSV SDx/SCx | The fork's sensor-hub master reads address 0x30. The external pull-ups are used during scan and normal operation. |
| Status LEDs | 1 anode, 14 green, 0 blue | Current boards bind D1 wrong (`hardware/pcb/tracker/WIRING.md` §6, measured): GPIO1 is the common anode, driven high once at boot (strongest drive) and never changed; GPIO14 sinks green and GPIO0 blue, active low; red is dead. `ZC_BL702S_LED_MIRRORED=0` selects the fixed-footprint mapping (14 R, 0 G, 1 B, all active low; compiled, never run). Everything shown is done on the sinks, by PWM (2 kHz, pad n = channel n % 5). The LED (`firmware/fork/tracker/src/system/led.c`, replacing the fork's display engine) has steady signals: normal, a green blink every 10 s; test mode, a cyan blink every 10 s; low battery (on battery only), an additional blue blink 5 s after the 10 s blink (shown alongside normal or test mode without overriding either); not connected, a cyan blink (green and blue at once) every 2 s. The 10 s blinks and 5 s low-battery blinks are timed from the receiver's clock, so every linked tracker of one receiver blinks at the same moment; one that is out of step has lost the receiver. Anything else shows only while it lasts: button hold and click counts, the exit fade, command and calibration results, calibration prompts, work in progress (a slow breathe), identify, and a fault pattern. There is no charging display. `ZCSTACKS` prints the LED state and its last changes first. |
| Battery and charge | 15 divider enable, 17 ADC, 2 CHG_N, 27 ERR_N | GPIO15 enables the divider only for sampling, with a 10 ms settle. The active-low charger pins use internal pull-ups while running. The board infers USB power from CHG_N or recent USB host frames. A full cell on a charger without a host can therefore appear unplugged. A 0% reading for 10 s while unplugged enters low-battery hibernation. The tracker checks the charger every 10 s, then every 30 s after ten minutes. This is separate from SW0 standby. |
| SW0 | 28 | BOOT strap, active high with an external pull-down. [Hold and release for power](#bl702s-button-power). While running, a single click does nothing. A double tap within 3 s of USB configuration opens the UF2 drive. Otherwise two clicks request IMU calibration and three reset pairing. |
| USB | 7, 8 | Tracker CDC accepts the host-triggered boot2 UF2 drive entry (`BOUFFALOLAB5555RESET`). |

The battery voltage (`firmware/platform/src/battery_bl702.c`) takes three ADC samples: the 2V8 rail through the ADC's internal VDD/2 channel (which removes the ADC's gain error), VBAT_SENSE with the divider off and with it on. The sense node has an extra path toward the rail that is not on the schematic, so a plain 80/33 ratio reads far too high; the off sample measures it. On battery this reads about 4 % high (4.15 V for 3.99 V; `hardware/pcb/tracker/WIRING.md` §5).

## Hardware verification

### Blue-to-green SW0 gesture, 2026-12-24

On CE65 the running LED driver selected full blue at 4 ms and full green
at 1,012 ms in an instrumented build. During wake, the LED pins read back
eight consecutive blue intervals followed by green until release. These
checks used the PWM registers and GPIO inputs. The dock does not measure
light output or battery current.

With the release image, a double tap just after USB configuration opened
BL702BOOT. A single tap left the app running. A hold during the same
window went to standby, including after one or two taps. The tracker
stayed asleep past the 30-second watchdog period and rejoined the
receiver on the next hold and release.

All six BL702S trackers (IDs 0–5) completed an individual SW0 sleep and
wake cycle on that image. Each retained its ID, pairing and fusion rate,
sent fresh poses and received new TX power grants. In a simultaneous
shutdown, all six left USB 2.55–2.58 seconds after release.

### Earlier SW0 standby prototype on CE65, 2026-12-24

The dock drove SW0 electrically on tracker 0. The prototype completed 20
consecutive sleep and wake cycles. In three of them, a second press spanned
sleep entry and the tracker waited for a new gesture. In the other 17, USB
disconnected 2.44–2.63 s after release. USB returned 1.36–1.62 s after the
wake release in all 20 cycles. The receiver issued fresh TX power grants
to the same ID, and the tracker produced new poses at the original sensor
settings.

Ten further holds past five seconds canceled without restarting the
running tracker. While asleep it ignored 150 ms and 380 ms taps and a
6.9 s hold. It stayed off for another 12 minutes, then rejoined the
receiver on a fresh hold and release. A diagnostic build also passed
the timed low-battery test and opened the UF2 drive on a double tap
after wake. These tests cover button timing and recovery. Measure
standby current on the battery rail with USB disconnected.

### Earlier bring-up

CE65 identified the LSM6DSV as WHO_AM_I 0x70. The fork reported 237.2 Hz gyro and fusion, and 118.6 Hz accel. The receiver recorded 99.3 motion reports/s over 10 s in 100 TPS test mode. The last type-1 quaternion had norm 0.99996. The receiver test mode was switched off after capture.

CE65's hub readback showed IF_CFG=0x18 (internal pull-ups off), CTRL1=0x08 (accel running), FUNC_CFG_ACCESS=0x40 (hub bank), MASTER_CONFIG=0x44, SLV0_ADD=0x61, SLV0_SUBADD=0x39 and SLV0_CONFIG=0xa1. STATUS_MASTER reached 0x09 (ENDOP and SLV0_NACK). Bank access returned to 0x00. The expected product ID is 0x10. There was no valid ID or field sample. Six-axis tracking continued. Magnetometer sample rate, calibration and fusion use remain unverified.

485F and 995E gave no SPI identity at 10 MHz or 1 MHz. An independent software probe at 100 kHz or below repeated the read in modes 0 and 3 after a further 500 ms startup delay. With CS verified low, CE65 returned 0x70 with either MISO pull. On both other boards every bit followed the selected pull. SF2 routing (0x3f), pad config words (0x00070007 and 0x00140007), and output enables (0x0c00c203) matched CE65. The fitted IMUs' power or solder connections remain open hardware issues.

All three release writes matched flash readback over 356800 bytes starting at 0x10000. Each board completed two tracker CDC → boot2 IAP → tracker CDC cycles with the guard disabled. With all three on the final image, the receiver measured 99.0 motion records/s for CE65 (ID 3), and 2.0 status records/s with zero motion on both 485F (ID 4) and 995E (ID 5). The final GPIO17 readings were 29329 / 1432 mV, 29350 / 1433 mV, and 29314 / 1431 mV respectively. LED colours follow the supplied bench measurements and have not been visually checked on this image.
