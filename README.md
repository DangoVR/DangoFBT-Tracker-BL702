# DangoFBT for BL702 — SlimeVR Compatible

[DangoFBT-Tracker](firmware/tracker/README.md) runs VQF sensor fusion on a
BL702S. [DangoFBT-Receiver](firmware/receiver/README.md) sends motion data
to the host over USB HID and provides a serial console for paired trackers.
Both support drag-and-drop USB updates and wireless updates through the
receiver. The optional [DangoFBT-Dock](firmware/dock/README.md) charges
and programs up to eight trackers.

> [!WARNING]
> **Most of this repository was created with AI assistance.** Six BL702S
> trackers and one DangoFBT-Receiver (PCB2) passed firmware update and
> integrity checks on real hardware. All six trackers sent motion data
> through the receiver after the update.

[![PCB layouts from left to right: BL702S tracker, USB receiver and eight-slot dock, shown at different scales](hardware/pcb/board-layouts.webp)](hardware/pcb/README.md)

[EasyEDA Pro project](hardware/pcb/BL702-DangoFBT.epro2) ·
[Tracker schematic](hardware/pcb/tracker/SCH_Tracker_2026-12-25.pdf) ·
[Receiver schematic](hardware/pcb/receiver/SCH_Receiver_2026-12-25.pdf) ·
[Dock schematic](hardware/pcb/dock/SCH_Dock_2026-12-25.pdf)

The BL702S build includes the **work-in-progress magnetometer engine** for
the MMC5603NJ. See [calibration and validation](firmware/tracker/README.md#bl702s-magnetometer-calibration)
before enabling it. The six trackers in the hardware test used 6D fusion.

**Use the PCB2 build for DangoFBT-Receiver.** The M0sense image puts UART
on a front-end control pin and requests +14 dBm. The boards share a UF2 family
ID, so the drive cannot catch a mix-up.

The [DangoFBT-Dock](firmware/dock/README.md) is a separate RP2350 probe
project in this tree. Use `gmake setup-dock`, `gmake dock` and `gmake test-dock`.
The default BL702 build does not require the Arm toolchain.

## Build from a fresh checkout

Use Git, GNU Make, CMake, a host C compiler, Python 3.12 and the
[Bouffalo RISC-V toolchain](https://github.com/bouffalolab/toolchain/releases/tag/default).
The tested compiler is riscv64-unknown-elf-gcc 14.3.0 with the FreeRTOS pthread ABI.
Put its bin directory on PATH or unpack it under
`toolchain/riscv64-unknown-elf-gthread/`. Use a checkout path without spaces.

Run these commands from the repository root. On Linux, use `make` for GNU Make.

```sh
gmake setup
uv run --no-project --python 3.12 gmake test
uv run --no-project --python 3.12 gmake test-vqf
uv run --no-project --python 3.12 gmake test-ota
```

Setup fetches the two pinned [Bouffalo SDKs](docs/sources.md) and applies the
local USB and loader patch. It can be rerun. The host tests exercise the flash
model, UF2 parser, console, radio timing, PCB2 front end and calibration.
`test` also checks VQF against ideal rotations. `test-vqf` compares the filter
outputs byte for byte with the [bundled baseline](firmware/tests/reference/vqf/).
It also works in a source archive. To compare with a different local revision,
run `gmake test-vqf VQF_REFERENCE=<revision>` with the desired commit ID.
`test-ota` builds the custom boards and both RAM updaters, then simulates
tracker and receiver transfers. No build or test target flashes hardware.

| Target | Output under `firmware/` | Guide |
| --- | --- | --- |
| `gmake tracker` | `tracker/build_bl702s_release/build_out/dangofbt_tracker_bl702.uf2` | [DangoFBT-Tracker](firmware/tracker/README.md) |
| `gmake receiver` | `receiver/build_pcb2/build_out/dangofbt_receiver_bl702.uf2` | [DangoFBT-Receiver](firmware/receiver/README.md#dangofbt-receiver-pcb2) |
| `gmake regions` | `ram_update/build_pcb2/region_{tracker,receiver}.uf2` | [RAM updater](firmware/receiver/README.md#receiver-self-ota) |
| `gmake m0sense` | `{tracker,receiver}/build/build_out/dangofbt_*_bl702.uf2` | [M0sense receiver](firmware/receiver/README.md#m0sense-default) |

The default `gmake` target builds both custom boards, their bootloaders and
the two updater regions. The vendor packager may report a zero-length slot
for its optional compressed `.xz` OTA file. This project uses the checked
app `.uf2` files above. The build validates app size and checks the linked
RAM functions before generating each UF2.

## Install and update

For a blank board, follow the [bootloader guide](firmware/boot2/README.md)
or the [PCB2 first install](firmware/receiver/README.md#dangofbt-receiver-pcb2).
Use matching tracker and receiver firmware for radio protocol v2.

On a BL702S tracker, [hold SW0 until blue changes to green, then release](firmware/tracker/README.md#bl702s-button-power).
Use the same gesture to sleep and wake. Wake the tracker before updating it.

For a board already running boot2, open the **BL702BOOT** drive and copy the
matching app UF2. The device reboots automatically. On the tracker, tap SW0
twice within three seconds of USB connection. Alternatively set `PORT` to the
device's main serial port and run the first command below. For radio updates,
read the [updater mode instructions](firmware/receiver/README.md#serial-ports-and-updater-mode)
before using the second command.

```sh
uv run --with pyserial python -I tools/app_to_iap.py "$PORT"
uv run tools/esb_ota.py --list
```

## Repository layout

- [Firmware](firmware/) contains both apps, boot2, the RAM updater, board
  definitions, bring-up examples and tests. The port combines the upstream tracker and receiver sources
  in `fork/` with the Zephyr compatibility layer in `zcompat/`, the BL702
  drivers in `platform/` and the LMAC154 radio implementation in `esb/`.
- [Hardware](hardware/pcb/) maps each PCB and schematic to its firmware
  and includes the [tracker wiring reference](hardware/pcb/tracker/WIRING.md).
- [Tools](tools/README.md) covers updates, serial consoles, battery recording and debugging.
- [Footprint and calibration](docs/footprint.md) records image sizes, RAM use, VQF timing and hardware tests.
- [Sources and licenses](docs/sources.md) lists imported code, dependency revisions and notices.
