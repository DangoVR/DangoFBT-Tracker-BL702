# PCB3 bring-up · 2026-12-13

Bench observations on one 2 MiB RP2350A Dock. USB paths were observed on
macOS. No Tracker image or DAC EEPROM was written.

- The initial MCP4725 register and EEPROM each read 2048. At volatile code
  733 the operator measured **2.702 V** at Dock TP1. The +2 mV reference
  survived a probe reboot and firmware update. There were 100 consecutive
  valid DAC reads at 400 kHz in the RAM test.
- P1 gave SBU1/SBU2 rise times of 526/6 µs in normal orientation and
  6/528 µs reversed. A mixed P1/P2 run gave 6/527 and 533/6 µs. Both
  enumerated in ROM ISP and returned with their application identities.
  P2 retained its USB device entry during P1-only operations.
- Mask `0x37` exercised P1, P2, P3, P5 and P6. Mask `0xc8` covered P4,
  P7 and P8 while P5 and P6 retained their USB entries. These runs
  exercised the eight physical slots across two batches.
- With v1.0.1 installed, P4–P8 retained all USB device entries through
  probe startup. Their masks were present = mapped = default = `0xf8`.
  Explicit detection on P4 measured 534/6 µs and only P4 re-enumerated.
  A batch ISP/application round trip on `0xf8` preserved all five
  application serials. Both DIR lines returned low, with zero error flags.
- One Tracker with an application serial ending in `485F8942` enumerated
  with SBU levels `10` at P3. After exchanging Trackers the same unit
  reported `10` at P4. Flipping that unit produced `01`. This points to
  one Tracker-side signal path. The specific component is undiagnosed.
  Both P3 and P4 passed with other Trackers.
- Stock OpenOCD 0.12 recognized CMSIS-DAP v2 over bulk. The normal build
  denied an unarmed SWD connection. In a temporary RAM test with SWD
  outputs disconnected from the pads, the adapter initialized at 100 kHz
  and the attempted target ID read failed as expected. No SWD target
  was available to verify electrical turnaround or debug access.

The native tests cover all 255 nonempty masks, overrides, passive insertion,
explicit RC classification, ambiguous signals, duplicate requests, timeouts,
release, DAC faults and SWD gating. Hardware coverage still excludes eight
simultaneous Trackers, long endurance, oscilloscope checks, a cable pull
during drive, Windows driver binding and a real SWD target.
