# Host tools

Run these from the repository root. Set `PORT` to the serial port of the
device you intend to query.

```sh
uv run --with pyserial python -I tools/cdc_cmds.py "$PORT" 0.8 info
uv run --with hidapi python -I tools/hid_read.py 10
uv run tools/esb_ota.py --list
```

- `cdc_read.py`, `cdc_cmds.py` and `cdc_multi.py` read serial consoles.
  For the macOS `cap_all.sh` and `stat_all.sh` wrappers, set `RX_SERIAL`
  and a space-separated `TRACKER_SERIALS`.
- `hid_read.py` samples motion reports. Pass the receiver serial after the
  duration when multiple receivers are connected.
- `uf2.py` packages images during the build. `app_to_iap.py` reboots a
  device into its USB drive. `esb_ota.py` uses HID for [radio updates](../firmware/receiver/README.md#serial-ports-and-updater-mode).
- `battery_recorder.py` logs battery samples under `logs/battery_drain/`.
  `battery_drain_ctl.sh` manages the optional macOS launch agent.
- [OpenOCD](openocd/) contains FT4232H configurations and debug scripts.
- [Legacy utilities](legacy/) target the retired CDC IAP bootloader and
  bring-up firmware. Some write flash directly. Use the [UF2 guide](../firmware/boot2/README.md)
  for current boards.
