# Dock HID v1

USB interface 0, vendor usage page 0xff00, unnumbered 64-byte IN/OUT.
hidapi writes an extra zero report ID. All multibyte fields are little-endian.
Send one command at a time.

| Offset | Bytes | Field |
| --- | --- | --- |
| 0 | 1 | Version 1 |
| 1 | 1 | Opcode |
| 2 | 1 | Sequence |
| 3 | 1 | Slot mask, zero for global commands |
| 4 | 1 | Flags, zero |
| 5 | 1 | Status, zero in requests |
| 6 | 2 | Payload length, at most 56 |
| 8 | 56 | Payload padded with zeros |

The reply echoes opcode, sequence and mask. A slot argument is mandatory
for 10–14 and 17. Command numbers below are hex. Payloads use Python
`struct` format with the `<` prefix implied.

| Op | Command | Request | Reply on success |
| --- | --- | --- | --- |
| 01 | GET_INFO | — | 7B major, minor, patch, PCB, slot count, max frames, capability bits (wave, VIO, RC, SWD) |
| 02 | GET_STATUS | — | 10B present, mapped, reversed, busy, reset, ISP, SBU1, SBU2, DIR1, DIR2. Then 2H DAC code and nominal mV, 2I uptime ms and sticky errors, 2B SWD slot and default mapping mask |
| 03 | GET_PRESENT | — | B debounced mask |
| 04 | GET_SIGNALS | — | 2B raw SBU1, SBU2 |
| 05 | GET_ORIENTATION | — | 2B mapped and reversed, 16H latest rise times in µs ordered GP0 to GP15, ffff unavailable |
| 10–12 | RESET, ENTER_ISP, BOOT_APP | IH token and expected mV, then 1–3 BH frames | Accepted, poll 16 |
| 13 | DETECT_ORIENTATION | I4H token, expected mV, discharge ms, fast maximum µs, slow minimum µs | Accepted, poll 16. Resets selected targets |
| 14 | SET_ORIENTATION | B reversed subset of the selected mask | — |
| 15 | RELEASE | — | — |
| 16 | GET_RESULT | — | IB last accepted token and result, 8 while running |
| 17 | ARM_SWD | H expected mV, exactly one slot | — |
| 20 | GET_VIO | — | 5H requested mV, DAC readback, nominal mV, EEPROM code, startup code. Then 4B ready, fault, PD, EEPROM PD and 2H saved nominal and measured mV |
| 21 | SET_VIO | H mV | — |
| 22 | RECORD_TP1 | H measured mV within 100 mV of nominal | — |
| 30 | SET_LED | 3B red, green, blue | — |
| 31 | IDENTIFY | — | — |
| 40–41 | REBOOT, ENTER_UF2 | — | Acknowledge then reboot |

In a frame, bit 0 asserts reset, bit 1 asserts ISP, and the following H
is the hold time in ms. The sequencer releases both signals after the final
frame. Poll the result until complete and verify the token. An identical
retry of the last accepted sequence reuses its result even after polling.
Choose a new random 32-bit token for each new operation. A superseding
operation replaces this one-entry cache.

Status values in order from zero are OK, invalid command, invalid mask,
invalid voltage, DAC offline, DAC readback mismatch, target absent,
orientation unknown, busy, timeout or release, signal fault and calibration
write failure. Sticky status uses bit positions equal to error numbers.
`GET_VIO` carries DAC faults inside its payload. Wait for ready after a
setpoint change. Presence and cached orientation are frozen during drive.

USB interface 1 is the independent CMSIS-DAP v2 bulk transport. It requires
an armed SWD slot before connecting. The OpenOCD config uses 64-byte packets
and the probe advertises one outstanding packet.
