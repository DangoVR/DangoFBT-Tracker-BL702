---
name: dangofbt-dock
description: Load when user requested working with DangoFBT Dock
---

# DangoFBT-Dock

**Hardware guarantee.** Only devices designed for the Dock support its control
signals. For every other device the Dock acts as an ordinary USB hub. Dock
reset (RST), boot/ISP and CMSIS-DAP requests have no effect on those devices
or their normal USB operation. They can stay connected during Dock operations.
A rejected request can mean the probe found no compatible target. It does
not indicate a USB interruption.

## Find the requested ports

Use the existing PCB3 host tool from `firmware/dock` in the BL702 checkout.
If starting elsewhere, resolve this skill's real path and go up two directories.
The host tool recognizes earlier probe firmware as well. These commands are passive.

```sh
uv run host/dock.py list
uv run host/dock.py info
uv run host/dock.py map
uv run host/dock.py vio
```

Use `--serial SERIAL` before the command to select among probes. On macOS
and Linux, `map` combines USB paths with SBU readings. HID-only `status`
cannot tell whether a USB peripheral is present. A pair reading `00` can
coexist with a working USB device. Identify control capability from the
device design and profile. USB enumeration alone cannot establish it.

- With J10 at the top, P1/P3/P5/P7 are on the left and P2/P4/P6/P8 on the right.
  RX is a separate USB path without Dock GPIO control.
- Select a single slot by name or combine bits `1 << (port - 1)`.
  For “all trackers”, use the current compatible tracker slots. For example,
  P3 through P8 together give `0xfc`. Recompute after changes. Including an
  absent SBU target can cause firmware to reject the entire mask.
- Keep explicit port exclusions. There is no need to disconnect ordinary
  USB devices or reserve a particular port for them.

## Reset and boot BL702 trackers

The default `bl702` profile uses 2700 mV. Insertion is passive. After 30 ms
of stable `11`, firmware assumes SBU1 reset and SBU2 ISP. For known reversed
placement use `reversed P3` or restore with `normal P3`. These only set the
mapping. Removal or probe reboot clears overrides. **Explicit `detect`
resets selected trackers** while measuring rise times. Skip it for routine
inspection or a known mapping.

For a reset, substitute the requested slot or mask for P3.

```sh
uv run host/dock.py reset P3
uv run host/dock.py map
```

Allow time for re-enumeration. Compare the original USB paths and application
serials, check that reset and ISP are released and inspect the error flags.
Report any unverified reboot separately from a successful pulse.

- `isp P3` requests ROM boot. Identify ROM devices by physical path because
  they may share a serial. `app P3` requests application boot.
- `roundtrip P3` actively enters ISP and returns to the application. It
  checks the selected identities and unselected slot enumeration without
  transferring firmware. Use it for a requested boot-path test.
- A persistent `10` or `01` anywhere blocks BL702 bank operations. Check
  placement, contacts and target type. Avoid swapping targets during drive.
  VIO is shared. Check compatible targets' voltage ratings before changing
  it. Selecting a profile leaves the DAC unchanged.

## SWD with stock OpenOCD

Use a target designed for Dock SWCLK and SWDIO. Production BL702 trackers
use reset and ISP instead. Confirm the wiring and VIO before arming. One
stable high SWDIO and one low SWCLK are required on the selected slot.
Every other SBU pair must read `00`. A bad tracker contact can mimic the
SWD signature.

Use the supplied [OpenOCD configuration](../../openocd.cfg) with unmodified
OpenOCD. Substitute the actual port and target configuration. Chain the
commands so OpenOCD connects within five seconds.

```sh
uv run host/dock.py --profile swd arm-swd P1 && \
  openocd -f openocd.cfg -f target/YOUR_TARGET.cfg
```

For multiple probes also pass `-c 'adapter serial SERIAL'` to OpenOCD before
the target configuration, matching the host tool's `--serial`. OpenOCD
uses CMSIS-DAP v2 USB bulk directly at 100 kHz by default (10–1000 kHz).
There is no separate nRESET, JTAG or SWO. Disconnect, five seconds of
inactivity, USB suspend or `uv run host/dock.py release` restores read mode.
Re-arm after timeout.

For firmware and harness work, consult the [Dock guide](../../README.md)
and [protocol](../../PROTOCOL.md). Run `gmake test-dock` from the repository
root. Preserve passive insertion, explicit arming and the stock OpenOCD
interface. A configuration parse alone cannot verify electrical SWD access.
