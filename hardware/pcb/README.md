# DangoFBT PCB designs

Download [BL702-DangoFBT.epro2](BL702-DangoFBT.epro2) to edit the schematics
and PCB layouts. The project was saved with EasyEDA Pro 4.1.140. Select
**Tracker**, **Receiver** or **Dock** in the project tree.

![The tracker, receiver and dock layouts from the EasyEDA project, scaled independently](board-layouts.webp)

## Schematics

The PDFs below were exported on December 25, 2026. The sheets are listed in
page order.

| Board | Schematic | Sheets | Firmware |
| --- | --- | --- | --- |
| DangoFBT-Tracker (BL702S) | [Tracker PDF](tracker/SCH_Tracker_2026-12-25.pdf) | 1. MCU and RF · 2. Power · 3. Sensors · 4. USB, dock and buttons | [`bl702s`](../../firmware/tracker/README.md) |
| DangoFBT-Receiver (PCB2) | [Receiver PDF](receiver/SCH_Receiver_2026-12-25.pdf) | 1. MCU · 2. RF · 3. USB and power | [`pcb2`](../../firmware/receiver/README.md#dangofbt-receiver-pcb2) |
| DangoFBT-Dock (PCB3) | [Dock PDF](dock/SCH_Dock_2026-12-25.pdf) | 1. USB hubs · 2. Plugs · 3. Probe | [`dangofbt_dock`](../../firmware/dock/README.md) |

## Board notes

- **Tracker** — The [wiring reference](tracker/WIRING.md) records the D1 LED
  pin mapping measured on the assembled trackers and the firmware workaround.
- **Receiver** — Use the [PCB2 pin definitions](receiver/README.md) for the
  RFX2401C front end. The M0sense firmware uses different pins.
- **Dock** — The [port map](../../firmware/dock/README.md#use-the-probe)
  connects P1–P8 to their USB paths and RP2350 pins. Devices without dock
  support use it as an ordinary USB hub. Reset, ISP and DAP signals cannot
  affect their operation.
