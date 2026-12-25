# DangoFBT-Dock · PCB3

[Dock schematic](../../hardware/pcb/dock/SCH_Dock_2026-12-25.pdf) ·
[PCB designs](../../hardware/pcb/) ·
[Bring-up notes](BRINGUP.md)

Firmware for the SpotPear RP2350-Core-A, with a profile-driven host tool.
The Dock controls reset and boot for eight Trackers. Tracker data travels
over the USB hubs directly to the host. The Receiver has no GPIO controls.
Charging is independent of the probe.

**Hardware guarantee.** Devices without Dock support use the Dock as an
ordinary USB hub. Dock reset, ISP and DAP requests cannot control them or
disrupt their normal operation. USB presence and SBU levels are independent.
See the [DangoFBT-Dock skill](skills/dangofbt-dock/SKILL.md) for operating guidance.

**Insertion is passive.** Both banks stay in read mode. After 30 ms of stable
highs on both lines, the default is **SBU1 = reset, SBU2 = ISP**. This is an
assumption about physical placement. A reversed Tracker needs a manual
override or an explicit `detect` before programming. The Dock forgets the
override on removal or a probe reboot.

## Use the probe

Run the examples from this directory with [uv](https://docs.astral.sh/uv/).
The CLI declares its hidapi dependency. Use `--serial SERIAL` before the
command when multiple Docks are attached. The probe enumerates as
`DangoFBT-Dock`. The CLI also recognizes earlier PCB3 firmware and confirms
its protocol before sending controls. The BL702 profile accepts both the
current and previous tracker USB product names.

```sh
uv run host/dock.py list
uv run host/dock.py map
uv run host/dock.py vio
uv run host/dock.py identify
```

`map` and `roundtrip` use macOS IORegistry or Linux sysfs. The other commands
use HID only. `status` works without USB topology support. With J10 at the
top, the left column is P1, P3, P5, P7. P1 is bit 0. A slot argument can
also be a nonzero mask such as `0x55` for the left column.

| Slot | SBU1 / SBU2 | Path from U10 |
| --- | --- | --- |
| P1 | GP0 / GP8 | 2.4 |
| P2 | GP1 / GP9 | 2.1 |
| P3 | GP2 / GP10 | 2.3 |
| P4 | GP3 / GP11 | 2.2 |
| P5 | GP4 / GP12 | 1.4 |
| P6 | GP5 / GP13 | 1.1 |
| P7 | GP6 / GP14 | 1.3 |
| P8 | GP7 / GP15 | 1.2 |

The probe is U10 port 3. The Receiver is port 4. The host anchors each path
to the probe serial. All tested BL702 ROM devices presented the same serial.

### Select orientation and boot mode

`normal P1` and `reversed P1` set the mapping without moving the lines.
**Only invoke `detect` when a reset is acceptable.** It pulls both lines
low on the selected slots, releases them directly to read mode and identifies
the slower rise as reset. The RP2350 classifies 4,096 samples at 1 µs
intervals, requiring eight consecutive highs. A missing or ambiguous pair
blocks directional commands for that slot until a successful retest, explicit
mapping or reinsertion. No other command implicitly requests detection.

```sh
uv run host/dock.py reversed P1
uv run host/dock.py normal P1
uv run host/dock.py detect P1
uv run host/dock.py roundtrip P1
```

`roundtrip` expects the application defined by the current profile. It enters
ROM ISP, checks re-enumeration at the selected paths, requests application boot
and compares original serials. It also checks that unselected USB entries stay
unchanged. It never transfers an image. To control a host-side flasher separately,
use `isp MASK` before transfer and `app MASK` afterwards. `reset MASK` pulses reset.

Each DIR pin affects **eight** channels. Every untargeted channel is driven
high during an operation. A persistent `10` or `01` in the BL702 profile
blocks the entire bank pair. Check the physical connection and remove the
affected Tracker before continuing. USB enumeration alone does not establish
that the SBU controls work. Do not swap targets while the banks are driving.

### Profiles and voltage

[bl702.toml](host/profiles/bl702.toml) sets the initial Tracker convention,
VIO request, timed frames, RC thresholds and USB identities. Copy the file
for another generation and use `--profile path/to/target.toml`. Frame names
encode asserted active-low lines. Each sequence accepts one to three frames
of 1–250 ms. PIO0 preloads the full sequence, switches both directions,
drives the waveform and releases the banks. DMA captures the inputs. PIO1
controls the GP25 LED. The watchdog runs on the single active M33 core.

VIO is **one shared rail**. Check every attached target's rating before
using `apply`. The board accepts 1800–3000 mV. The base setting at every
boot is 2700 mV, DAC code 733. Changing the selected host profile does not
write the DAC until `apply`. Commands check the expected setpoint and DAC
readback. I²C1 starts at 100 kHz, then verifies again at 400 kHz.

```sh
uv run host/dock.py --profile bl702 apply
uv run host/dock.py vio
```

`vio` reports requested mV, register code, nominal mV and retained DAC
configuration. TP1 is external to the ADC. After measuring Dock TP1 relative
to ground, use `record MEASURED_MV` to save a single reference and its
nominal setpoint in the last flash sector. The reported offset is descriptive.
The firmware leaves the setpoint unchanged. No command programs DAC EEPROM.

### Stock OpenOCD and a compatible SWD target

The manufactured BL702 uses reset and ISP on SBU. **Use the SWD profile only
with a target wired for SWCLK and SWDIO.** All other SBU pairs must read
`00`. Ordinary USB peripherals with that reading may stay connected.
Check VIO against the specific target first. The supplied SWD profile
assumes 2700 mV. Arming requires one stable high line (SWDIO) and one low
line (SWCLK), with all other pairs low. The RP2350 maps the two lines
passively. A faulty BL702 contact could produce the same signature.

```sh
uv run host/dock.py --profile swd arm-swd P1 && \
  openocd -f openocd.cfg -f target/YOUR_TARGET.cfg
```

Replace the target filename with the real OpenOCD target configuration.
Use `-c 'adapter serial SERIAL'` for multiple probes. OpenOCD talks directly
to the CMSIS-DAP v2 bulk interface. The Arm command processor uses PIO2
for clock, direction, shifting and sampling. The clock defaults to 100 kHz
and is limited to 10–1000 kHz. There is no independent nRESET, JTAG or SWO.
Connect within five seconds. Disconnect, five seconds of inactivity,
USB suspend or `release` restores read mode. A long idle debug session
may need to be armed again.

## Build and update

From the repository root, use Arm GNU Toolchain, CMake, Ninja, picotool,
Git, a native C compiler and uv. The Dock build is independent of the
Bouffalo SDKs. Tested locally with GCC 13.3.1 and picotool 2.3.0.

```sh
gmake setup-dock
gmake test-dock
gmake dock
```

[setup.sh](setup.sh) pins Pico SDK 2.3.0, its TinyUSB submodule and Arm
CMSIS-DAP 2.1.2 in the workspace's ignored download directory. Standalone
CMake builds also accept `PICO_SDK_PATH` and `-DDAP_PATH=/path/to/CMSIS-DAP/Firmware`.
Build and test targets never program hardware.

To update an installed probe, use `uv run host/dock.py uf2` from this
directory or use hardware BOOTSEL. Load `build/dock.uf2` on the RP2350
drive. With picotool, select the probe by serial.

```sh
picotool load -v -x build/dock.uf2 --ser SERIAL
```

For a temporary build, configure another build directory with
`-DPICO_NO_FLASH=1`. RAM builds refuse calibration writes. The USB ID
`cafe:7023` is a development choice. Obtain an assigned pair before
distribution and update the descriptors, host tool and OpenOCD config.

See [wire protocol](PROTOCOL.md) and [bring-up evidence](BRINGUP.md).
