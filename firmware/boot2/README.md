# boot2_isp (DangoFBT: UF2 drive)

DangoFBT boot2 is Bouffalo's boot2_isp with a UF2 drag-and-drop drive in place of the
CDC IAP / eflash-loader-over-USB path (BLFlashCommand and `tools/legacy/b2flash.py` no longer
talk to boot2). The UART eflash loader is unchanged (BL702S has no UART wired); ROM ISP
(hold SW0 / the BOOT strap at reset) stays the last-resort recovery.

## Build

```sh
gmake CHIP=bl702 BOARD=bl702dk BOOT2_BOARD=bl702s   # BL702S tracker -> build_bl702s/
gmake CHIP=bl702 BOARD=bl702dk BOOT2_BOARD=pcb2     # DangoFBT-Receiver -> build_pcb2/
gmake CHIP=bl702 BOARD=bl702dk                      # M0sense -> build/
```

Each build writes `build_out/boot2_isp_bl702.bin` (boot header rewritten with the real body
SHA-256) and `boot2_isp_bl702.uf2` (base 0x0) via `tools/uf2.py --boot2`, which also
fails the build if boot2 outgrows its 0xE000 partition. Host test of the UF2 logic (same `uf2.c`):
see the build line at the top of `tests/uf2_test.c`.

## The drive

USB mass storage, VID/PID FFFF:FFFF, product "DangoFBT UF2", serial `B` + chip ID.
Volume label **BL702BOOT** (4 MB FAT16), one file `INFO_UF2.TXT`. Copy one `.uf2` onto it; boot2 resets about 0.5 s after the file completes (later while SW0 is held, at most 10 s) and ignores anything else written in between, so copy the next file after the drive comes back. Only
UF2 blocks with the family-ID flag and family `0x11de784a` ("M0SENSE BL702") are used;
everything else the host writes (`.fseventsd`, Spotlight, other families) is ignored.
There is no per-board check: an M0sense image copied to a BL702S board is accepted.

| UF2 addresses | Target | Written how |
|---|---|---|
| 0x10000..0x67FFF | app (tracker / receiver) | first sector (boot header) erased on the first block and held in RAM; body sectors erased once and programmed as blocks arrive, any order; header programmed after all `numBlocks` blocks arrived, then reset into the app |
| 0x68000..0x77FFF | RAM OTA engine region (`OTAW`) | same, the OTAW header sector last |
| 0x0..0xDFFF | boot2 itself | staged in RAM; when complete it must pass the ROM checks (BFNP magic, FCFG / PCFG / header CRC32, no sign/encrypt, entry 0x23000000, real body SHA-256). Then an ITCM routine with interrupts off erases 0x0..0xDFFF (sector 0 first), programs and verifies the body, programs and verifies the boot header last, and resets. A refused image never touches flash |
| anything else (0xE000..0xFFFF partition tables, 0x78000.. PSM / factory) | refused | the file never completes |

One file can mix windows (for example app + region). Files: tracker and receiver builds write
`build_out/dangofbt_*_bl702.uf2`, `gmake -C firmware/ram_update OUT=<dir>` writes `region_tracker.uf2` and `region_receiver.uf2`, this build
writes `boot2_isp_bl702.uf2`. A file that is still incomplete or was refused leaves the board in
the drive (the app's header stays erased, so boot2 keeps the drive open on the next boot).

## Entry

| How | HBN_RSV0 | Behaviour |
|---|---|---|
| no bootable app (never flashed, interrupted UF2 copy, RAM OTA engine failure erased the header) | - | drive stays open forever, watchdog fed |
| app: CDC `BOUFFALOLAB5555RESET` (`tools/app_to_iap.py`), tracker SW0 double tap within 3 s of USB attach, M0sense boot2 button (GPIO2) held at reset | `"UF2\0"` = 0x00324655 | explicit: open while a host is present. Falls back to the app (if valid) 10 s after entry if no host configured the drive, or 3 s after the host stops sending SOFs (unplugged, suspended, host asleep) |
| app: stack overflow hook (8 s), `ZC_BOOT_GUARD` (25 s), BL702S `sys_poweroff` (20 s) | `"USB"` + seconds (byte 3, 0 = 20 s, capped at 25 s) | timed: open for that window, extended to 10 s after the last UF2 block while files arrive; leaves early 3 s after a configured host goes away; then boots the app |

boot2 clears HBN_RSV0 when it takes a request. The 30 s boot2 watchdog is fed only inside the
drive's loop, whose every exit is bounded in time.

## LEDs (BL702S, mis-bound D1, `hardware/pcb/tracker/WIRING.md` section 6, measured)

GPIO1 is the common anode (driven high, strongest drive, only while something is lit), GPIO0 the
blue cathode, GPIO14 the green cathode (both active low); red cannot light.

| Colour | Meaning |
|---|---|
| blue | drive open, app valid (flickers while blocks arrive) |
| cyan (blue + green) | drive open, no valid app |
| green blinking 4 Hz, blue off | a file was refused (bad boot2 image, block outside the windows) or a flash write failed |
| off | booting the app; pads restored to their reset state before the jump |

The M0sense build drives no LEDs.

The PCB2 receiver build drives only the active-low red UF2 indicator on GPIO14. It holds
TXEN/RXEN low, leaves UART off the pads and does not probe TCK for a button. Use
`flash_pcb2_full.ini` for initial installation; see [receiver instructions](../receiver/README.md#dangofbt-receiver-pcb2).

## First install and recovery (ROM ISP)

A board still running the CDC-IAP boot2 must get this boot2 through ROM ISP once: hold SW0,
reset or plug in, release, then

```sh
BLFlashCommand-macos --interface=uart --chipname=bl702 --baudrate=2000000 \
  --port=/dev/cu.usbmodem<ROM ISP port> --config=firmware/boot2/flash_bl702s.ini
```

`flash_bl702s.ini` writes boot2 at 0x0 and the 512 KB partition table at 0xE000; the app, the
RAM-engine region, PSM and factory data are left alone. `flash_bl702s_full.ini` also writes the
tracker app. Later boot2 updates go through the drive (`boot2_isp_bl702.uf2`). If power is lost
during a boot2 self-copy, or a bad boot2 was written, use the same ROM ISP step.

---

# boot2_isp (Bouffalo upstream notes)

## Support CHIP

|       CHIP       |     Remark     |
| :---------------: | :-------------: |
|    BL602/BL604    |                |
| BL702/BL704/BL706 |                |
|   BL702L/BL704L   |                |
|    BL616/BL618    |                |
|      BL618DG      | Only for ap CPU |

## Compile

- BL602/BL604

```
make CHIP=bl602 BOARD=bl602dk
```

- BL702/BL704/BL706

```
make CHIP=bl702 BOARD=bl702dk
```

- BL702L/BL704L

```
make CHIP=bl702l BOARD=bl702ldk
```

- BL616/BL618

```
make CHIP=bl616 BOARD=bl616dk
```

- BL618DG

```
make CHIP=bl618dg BOARD=bl618dgdk CPU_ID=ap
```

`CONFIG_APP_ENCRYPT_AFTER_SIGN` enables the `ONL1` image format used by
`APP AES Key per device`. Boot2 configures the APP eFuse AES
region before hashing, verifies the decrypted plaintext, and leaves images
without the `ONL1` marker on the existing path.

The build output must still be packaged with Boot credentials matching the
target's Secure Boot eFuse policy before it is programmed at address zero.

## Flash

```
make flash CHIP=chip_name COMX=xxx # xxx is your com name
```
