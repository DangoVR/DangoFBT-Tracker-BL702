# DangoFBT-Tracker wiring reference

Select **Tracker** in the [EasyEDA Pro project](../BL702-DangoFBT.epro2)
or open the [four-sheet schematic](SCH_Tracker_2026-12-25.pdf).

These firmware notes describe the boards used for bring-up. The pin
assignments come from the pad-net table of the earlier 22 × 22 mm
BL702S board (EasyEDA Pro 4.1, 82 parts). Nets on different sheets connect by name.

> **D1 footprint mismatch on the tested boards.** GPIO1 (LED_B) is the
> common anode, GPIO14 (LED_R) sinks green and GPIO0 (LED_G) sinks blue.
> Red cannot light. See [§6](#6-rgb-led-d1-and-the-mis-binding).

---

## 1. Supply rails

| Net | Source | Nominal | Loads |
|---|---|---|---|
| VBUS | USB-C J1 A4B9/B4A9 | 5 V | U2 nPM1100 VBUS (pin 17), C15 2.2 µF, FB1 |
| VBUS_MCU | VBUS through FB1 (120 Ω @ 100 MHz bead) | 5 V | U1 VDDBUS_USB (pin 6), C13 1 µF |
| VBAT | Battery on J2 (pin 1 +, pin 2 −) | 3.0–4.2 V | U2 VBAT (15), U2 SHPHLD (11), Q2 P-FET source, R22, C18 1 µF |
| VSYS | U2 VSYS (16) | VBUS or VBAT | C16 10 µF, TP5. Also straps U2 VOUTBSET1 and VTERMSET high |
| **2V7** | U2 buck: SW (22) → L2 2.2 µH → VOUTB (1) | **2.8 V** (net name 2V7; owner, 2026-12-03) | Main logic rail: every BL702 VDDIO, AVDD33_AON, IMU, mag, logic ICs, LED anode, pull-ups |
| RF3V3 | U8 TX4310B charge pump from 2V7 (EN tied to 2V7, always on) | ~3.3 V | U1 AVDD33_PA (17), C1 10 µF, C2 10 pF, C20 10 µF |
| DCDC_OUT | BL702 internal DC-DC: SW_DCDC (9) → L1 2.2 µH → DCDC_OUT (8) | ~1.x V (internal) | U1 AVDD_RF (19), C5/C6/C7 |
| AVDD15 | BL702 internal LDO (18) | 1.5 V | C3 2.2 µF, C4 10 pF |
| VDDCORE | BL702 internal (7) | core | C8 2.2 µF |
| DEC | nPM1100 internal (21) | — | C17 10 µF |

Decoupling on 2V7: C9 (2.2 µF), C10/C11/C12 (1 µF), C19 (10 µF), C22/C24/C27/C32/C33 (100 nF), C23 (4.7 µF).

### nPM1100 (U2) hard straps

None of these are under firmware control.

| Pin | Tied to | Effect |
|---|---|---|
| VOUTBSET1 (2) | VSYS (high) | Selects VOUTB = 2.8 V together with SET2 (the net is still named 2V7) |
| VOUTBSET2 (3) | GND (low) | ″ |
| VTERMSET (9) | VSYS (high) | Termination voltage is the high option, 4.2 V |
| ISET (5) | GND | Low input-current-limit option |
| ICHG (12) | R1 11 kΩ → GND | Sets the charge current (see the nPM1100 datasheet table) |
| MODE (7) | GND | Default (auto) buck mode |
| NTC (14) | R18 10 kΩ → GND | Fixed resistor, so there is no real thermistor |
| SHPHLD (11) | VBAT | Ship-mode button not available |
| SHPACT (6) | TP4 only | Ship mode can only be entered from the test pad. Plugging in USB exits it |
| D+ / D− (20/19) | USB_DP / USB_DM | USB port-type detection by the PMIC |
| CHG (8), ERR (10) | BL702 GPIO2 / GPIO27 | Open-drain status outputs, see §2 |

### Always-on loads worth knowing for the sleep budget

- **R19 100 kΩ from 2V7 to GND** draws about **27 µA continuously**.
- R8 4.7 kΩ pull-up on GPIO0 draws about 0.57 mA whenever GPIO0 is driven low.
- R5 + R4 draw about 130 µA while SW0 is held.
- The VBAT divider draws nothing while BAT_SENSE_EN is low (§5).

---

## 2. BL702S (U1, BL702S-A0-Q2I, QFN32): complete pin map

| Pin | BL702 function | Net | Connected to | Firmware use |
|---|---|---|---|---|
| 1 | GPIO0 | LED_G | R11 100 Ω → D1 pad 2, **R8 4.7 kΩ pull-up to 2V7** | LED, active-low by design. **Sinks BLUE on current boards (§6)** |
| 2 | GPIO1 | LED_B | R12 100 Ω → D1 pad 3 | LED, active-low by design. **Is the LED ANODE feed on current boards (§6)** |
| 3 | GPIO2 | CHG_N | U2 CHG (open-drain) | Input with **internal pull-up**. Low = charging |
| 4 | GPIO7 | USB_DP_MCU | R13 22 Ω → USB_DP → J1 A6/B6, U2 D+ | USB device D+ |
| 5 | GPIO8 | USB_DM_MCU | R14 22 Ω → USB_DM → J1 A7/B7, U2 D− | USB device D− |
| 6 | VDDBUS_USB | VBUS_MCU | FB1 from VBUS, C13 | USB PHY supply / VBUS presence |
| 7 | VDDCORE | VDDCORE | C8 | — |
| 8 | DCDC_OUT | DCDC_OUT | L1, C5/C6/C7 | Internal DC-DC output |
| 9 | SW_DCDC | SW_DCDC | L1 | Internal DC-DC switch node (inductor fitted, so the DC-DC can be used) |
| 10 | VDDIO_2 | 2V7 | — | — |
| 11 | GPIO9 | IMU_INT1 | U3 INT1 (pin 4) | IMU interrupt input (EXTI) |
| 12 | XTAL32K_IN | XTAL32K_IN | X2 32.768 kHz, C25 10 pF | Enable the 32 kHz crystal as RTC/LP clock |
| 13 | XTAL32K_OUT | XTAL32K_OUT | X2, C26 10 pF | ″ |
| 14 | AVDD33_AON | 2V7 | — | — |
| 15 | PU_CHIP | RST_N | R2 10 kΩ pull-up, C14 100 nF, TP1, U6 (dock) | Chip enable / reset (low = reset). RC is about 1 ms |
| 16 | ANT | ANT | RF match → ANT1 (§7) | — |
| 17 | AVDD33_PA | RF3V3 | U8 TX4310B | PA supply from the charge pump |
| 18 | AVDD15 | AVDD15 | C3, C4 | — |
| 19 | AVDD_RF | DCDC_OUT | — | — |
| 20 | XTAL_HF_IN | XTAL_HF_IN | X1 pin 1 (32 MHz) | Main crystal, **32 MHz** |
| 21 | XTAL_HF_OUT | XTAL_HF_OUT | R15 22 Ω → X1 pin 3 | ″ |
| 22 | GPIO14 | LED_R | R10 470 Ω → D1 pad 1 | LED, active-low by design. **Sinks GREEN on current boards (§6)** |
| 23 | GPIO15 | BAT_SENSE_EN | Q2 G1 (N-FET), R9 100 kΩ pull-down | Push-pull output. High = connect VBAT divider |
| 24 | GPIO17 | VBAT_SENSE | R20/R21 divider, C28 100 nF | ADC input (check the channel number in the BL702 GPIO function table) |
| 25 | VDDIO_3 | 2V7 | — | — |
| 26 | GPIO23 | IMU_SCK | U3 SCL/SPC (13) | SPI SCLK |
| 27 | GPIO24 | IMU_MOSI | U3 SDA/SDI (14) | SPI MOSI (the BL702 SPI MISO/MOSI swap bit must match) |
| 28 | GPIO25 | IMU_MISO | U3 SDO/SA0 (1) | SPI MISO |
| 29 | GPIO26 | IMU_CS | U3 CS (12) | SPI SS / GPIO chip-select, idle high |
| 30 | GPIO27 | ERR_N | U2 ERR (open-drain) | Input with **internal pull-up**. Low = charger error |
| 31 | GPIO28 | BOOT | R4 20 kΩ pull-down, R5 510 Ω ← BOOT_SRC | Boot strap (high at reset = ROM ISP). Can be read at runtime as the SW0 button, see §4 |
| 32 | VDDIO_1 | 2V7 | — | — |
| 33 | EP | GND | — | — |

**GPIO summary for firmware:**

```
GPIO0  LED_G   out  (board-intended G cathode; really BLUE cathode, R8 4.7k pull-up)
GPIO1  LED_B   out  (board-intended B cathode; really GREEN cathode)
GPIO2  CHG_N   in, pull-up, active low
GPIO7  USB D+
GPIO8  USB D-
GPIO9  IMU_INT1 in, EXTI (LSM6DSV16X INT1)
GPIO14 LED_R   out  (board-intended R cathode; really the common ANODE feed)
GPIO15 BAT_SENSE_EN out, default low
GPIO17 VBAT_SENSE  ADC
GPIO23 SPI SCLK -> IMU
GPIO24 SPI MOSI -> IMU
GPIO25 SPI MISO <- IMU
GPIO26 SPI CS   -> IMU (active low)
GPIO27 ERR_N   in, pull-up, active low
GPIO28 BOOT    strap / SW0 readback (high = pressed)
```

No other GPIOs are bonded out on the BL702S QFN32.

---

## 3. Sensors

### LSM6DSV16X IMU (U3), on 4-wire SPI to the BL702

| U3 pin | Name | Net | MCU / other |
|---|---|---|---|
| 1 | SDO/SA0 | IMU_MISO | GPIO25 |
| 2 | SDx (sensor-hub SDA) | MAG_SDA | U4 SDA, R7 4.7 kΩ to 2V7 |
| 3 | SCx (sensor-hub SCL) | MAG_SCL | U4 SCL, R6 4.7 kΩ to 2V7 |
| 4 | INT1 | IMU_INT1 | GPIO9 |
| 5 | Vdd_IO | 2V7 | |
| 6, 7 | GND | GND | |
| 8 | Vdd | 2V7 | |
| 9 | INT2 | NC | |
| 10 | OCS_Aux | NC | |
| 11 | SDO_Aux | NC | |
| 12 | CS | IMU_CS | GPIO26 |
| 13 | SCL/SPC | IMU_SCK | GPIO23 |
| 14 | SDA/SDI | IMU_MOSI | GPIO24 |

- SPI mode 3 (or mode 0). The LSM6DSV16X accepts both. Up to 10 MHz.
- Because CS is driven, set the IMU's I²C/I3C-disable bit early so the primary bus stays in SPI.
- The only interrupt line is INT1. Route data-ready, FIFO and wake events to INT1. INT2 is not connected.

### MMC5603NJ magnetometer (U4), behind the IMU

| U4 pin | Name | Net |
|---|---|---|
| A1 | VSA | GND |
| A2 | SCL | MAG_SCL |
| B1 | VDD | 2V7 |
| B2 | SDA | MAG_SDA |

**The BL702 has no direct bus to the magnetometer.** Firmware must configure the
LSM6DSV16X **sensor-hub (I²C master)** to talk to the MMC5603NJ at **7-bit
address 0x30**. Use either pass-through mode for setup or sensor-hub slave
slots for periodic reads. The pull-ups R6 and R7 are on the board, so leave the
IMU's internal sensor-hub pull-up disabled.

---

## 4. Boot, reset, button and debug dock

### Nets

| Net | Parts | Behaviour |
|---|---|---|
| RST_N | U1 PU_CHIP, R2 10 kΩ → 2V7, C14 100 nF → GND, TP1, U6.A | Low = BL702 held in reset |
| BOOT | U1 GPIO28, R4 20 kΩ → GND, R5 510 Ω → BOOT_SRC | Default low = boot from flash |
| BOOT_SRC | R5, SW0 pin 2, Q1 drain | Driven to 2V7 by SW0 **or** by Q1 |
| ISP_N | Q1 gate (SI2301 P-FET, source 2V7), R3 10 kΩ → 2V7, U7.A | Low = Q1 on, so BOOT_SRC = 2V7 and the next reset enters ROM ISP |
| DBG_EN | U5 Y (CC1 AND CC2), U6.C, U7.C | High closes both analog switches |
| SBU1 ↔ RST_N | U6 SN74LVC1G66, closed while DBG_EN = 1 | |
| SBU2 ↔ ISP_N | U7 SN74LVC1G66, closed while DBG_EN = 1 | |
| CC1 / CC2 | J1 A5/B5, R16/R17 5.1 kΩ Rd → GND, U5 inputs | Plain USB-C sink. Both high = dock |

### Entering ROM ISP

- **Manual:** hold SW0, then reset (plug in USB, or pull TP1 low and release).
- **Dock:** raise both CC lines above U5's VIH (about 1.4 V at a 2.7 V supply). A
  normal host Rp (56 kΩ to 5 V into the 5.1 kΩ Rd) only reaches about 0.42 V on
  one CC, so normal hosts never trip DBG_EN. Then:
  1. Drive ISP_N low through SBU2.
  2. Pulse RST_N low through SBU1, at least a few ms because of the C14 RC.
  3. Release RST_N. The BL702 boots the ROM ISP, and you flash it over the same USB D+/D−.
  4. Release ISP_N and pulse RST_N to run the application.
- Dock signals must stay within 0–2.7 V. Open-drain pulls to GND are ideal,
  because R2 and R3 pull up on the board.
- **SBU1 and SBU2 swap with plug orientation.** The dock must either use a keyed
  connection or determine which SBU line is RST and which is ISP.

### SW0 as a user button

GPIO28 sits at 0 V (R4) and reads **high while SW0 is pressed** (2V7 through
510 Ω). Once the application is running, configure GPIO28 as an input without
a pull and use it as the user button. A press during reset still selects ISP,
which is intended. Q1 also drives this net, so it reads high while a dock asserts ISP_N.

For normal operation, see the [SW0 sleep and wake gesture](../../../firmware/tracker/README.md#bl702s-button-power).

---

## 5. Battery voltage measurement

```
VBAT ──┬── Q2 S2 (P-FET)   D2 ── VBAT_SW ── R20 47k ──┬── VBAT_SENSE ──> GPIO17 (ADC)
       │        G2                                    ├── R21 33k ── GND
       └─ R22 1M ─┤  BAT_GATE                         └── C28 100n ── GND
                  │
           Q2 D1 (N-FET)  G1 ── BAT_SENSE_EN ── GPIO15 (R9 100k pull-down)
                  S1 ── GND
```

- GPIO15 low (the default, because of the R9 pull-down): the P-FET is off and the divider draws nothing.
- GPIO15 high: the N-FET pulls BAT_GATE low, the P-FET turns on, and by the schematic VBAT_SENSE = VBAT × 33/80.
- **The BL702 itself pulls VBAT_SENSE toward the 2V8 rail after a power-on reset**: the always-on pad pull
  (`HBN_IRQ_MODE` bit 16, `HBN_REG_EN_HW_PU_PD`), about 23 kΩ on this pin. With it on (tracker 3, 2026-12-03,
  3.98 V at the cell) the pin read 1.65 V with GPIO15 low instead of 0, and 2.18 V with it high instead of
  1.64 V (gain corrected). **The firmware switches it off at every boot** (the setting outlives resets, and
  the SDK's hibernate entry clears it too). With it off the pin reads 20 to 40 mV with GPIO15 low
  on trackers 1 and 3 and 0 on the three cell-less boards (2026-12-05). R21 measures 30 kΩ in circuit on the four cell-less boards (owner).
- Firmware samples the rail (ADC internal VDD/2 channel, which also removes the ADC's gain error: it
  read 1.47 V for 1.40 V) and VBAT_SENSE with GPIO15 high: `VBAT = on × 80/33`, in units of the rail
  (2.8 V). **Not yet fitted to a scope with the pull off.** On USB with the charge complete (4.2 V
  termination) trackers 1 and 3 read 4.15 V and 4.11 V (2026-12-05), so the reading may be 1 to 2 % low.
  The fit made with the pull on (a three-sample formula with 36 for the 33, 44 mV rms against a scope,
  2026-12-04) does not carry over.
- The source impedance is about 19.4 kΩ against 100 nF, so τ is about 2 ms.
  **Wait at least 10 ms after raising GPIO15** (the firmware waits 20 ms) before sampling, then drop it low again.
- The divider draws about 4 µA through R22 plus about 52 µA through the divider, and only while enabled.

Charger status: GPIO2 (CHG_N) and GPIO27 (ERR_N) are open-drain lows from the
nPM1100. They need internal pull-ups and can be used as edge interrupts. VBUS
presence can be inferred from USB enumeration or charger activity. There is no
dedicated VBUS-sense GPIO.

---

## 6. RGB LED (D1) and the mis-binding

### As designed (schematic / library)

D1 LTST-S310EGBW-HV, a side-view common-anode RGB LED. The library device was
built as R cathode = 1, G = 2, B = 3, common anode = 4:

| Footprint pad | Intended function | Net | Driver |
|---|---|---|---|
| 1 | R cathode | LED_R_K | R10 **470 Ω** → GPIO14 |
| 2 | G cathode | LED_G_K | R11 100 Ω → GPIO0 (+ R8 4.7 kΩ pull-up) |
| 3 | B cathode | LED_B_K | R12 100 Ω → GPIO1 |
| 4 | Common anode | 2V7 | — |

The intended scheme was active-low cathode drive: GPIO low = colour on.

### What is actually on the board

The real part's pinout does not match the library. Measured on a board with the
three pins as plain outputs (2026-12-03):

| GPIO14 | GPIO0 | GPIO1 | D1 |
|---|---|---|---|
| high | high | high | dark |
| **low** | high | high | **green** |
| high | **low** | high | **blue** |
| high | high | **low** | dark |
| low | low | high | cyan |
| low | high | low | dark |
| low | low | low | dark |

So the physical function at each pad is:

| Pad | Net (unchanged copper) | **Real LED terminal** |
|---|---|---|
| 1 | LED_R_K → R10 470 Ω → **GPIO14** | **Green cathode** |
| 2 | LED_G_K → R11 100 Ω → **GPIO0** | **Blue cathode** |
| 3 | LED_B_K → R12 100 Ω → **GPIO1** | **Common anode** |
| 4 | **2V7** | Red cathode (inferred: red never lights) |

Consequences:

- **Red is dead.** Its cathode sits on 2V7 and the anode can only reach 2.7 V
  (GPIO1 high), so it never gets forward bias. White, yellow and magenta are
  impossible too.
- **Green and blue work** with GPIO1 as the anode supply. The headroom is
  2.7 V minus the InGaN forward voltage, so they are dim; green also has R10
  (470 Ω) in its path.
- **The names are all wrong:** LED_B (GPIO1) is the anode, LED_R (GPIO14) is
  green, LED_G (GPIO0) is blue.
- Nothing is over-stressed. The worst reverse bias is 2.7 V.

An earlier version of this section had GPIO14 as the anode and GPIO1 as green.
Firmware built on that drove the LED backwards (green between blinks, dark
during them).

### Firmware drive table for current boards

| Colour | GPIO1 (anode) | GPIO14 | GPIO0 |
|---|---|---|---|
| Off | high | high | high |
| Green | high | **low** | high |
| Blue | high | high | **low** |
| Cyan (G+B) | high | **low** | **low** |
| Red / white | impossible | | |

- The firmware drives GPIO1 high once at boot (strongest drive) and never
  changes it. Everything shown is done on the sinks, GPIO14 and GPIO0, which
  are active low on PWM pads (GPIO n = PWM channel n % 5: channels 4 and 0).
- At reset all three are high-Z, so the LED is off. R8 also pulls GPIO0 high.
- boot2 uses GPIO14 as its UART0 TX, which idles high: green stays off.
- `ZC_BL702S_LED_MIRRORED=0` selects the intended scheme for a fixed footprint.

### Fixing it

- **Next revision (correct fix):** in the team-library footprint for
  LTST-S310EGBW-HV, renumber pads 1↔4 and 2↔3, or swap the symbol's pin numbers.
  Then update the PCB from the schematic and re-route the four LED nets. The
  intended firmware scheme (anode on 2V7, three active-low cathodes) then works
  with no code changes.
- **Existing boards, optional brightness bodge:** replacing R12 (100 Ω, now in
  the common anode path) with 0 Ω raises green and blue a little; replacing R10
  (470 Ω, in the green cathode path) with 100 Ω raises green. The InGaN forward voltage keeps the current low, so the GPIO is not at
  risk. Red still cannot work without cutting pad 4 away from 2V7. A 180°
  rotation of a side-view LED would aim it into the board, so that is only
  viable if the light direction does not matter.

---

## 7. RF path

```
U1 ANT(16) ──┬── Z2 0Ω ── RF_MATCH ──┬── Z4 0Ω ── ANT_FEED ──┬── ANT1 pin 1 (ANT8010LL04R2400A chip antenna)
             Z1 (DNP)                Z3 (DNP)               Z5 (DNP)
             │                       │                      │
            GND                     GND                    GND
```

- Z2 and Z4 are 0 Ω series links and are fitted. Z1, Z3 and Z5 are shunt
  positions marked *Add into BOM = no* (DNP). These five positions form a
  tunable π/ladder match. **Never populate a shunt with 0 Ω.**
- ANT1 pin 2 is NC (mechanical pad).
- RF3V3 from the TX4310B powers the PA. If TX power looks low, check that rail first.

---

## 8. USB-C (J1)

| J1 pad | Net |
|---|---|
| A1B12, B1A12, 13, 14 (shell) | GND |
| A4B9, B4A9 | VBUS |
| A5 / B5 | CC1 / CC2 (5.1 kΩ Rd each, plus U5) |
| A6 + B6 | USB_DP (both rows tied, so it works in either orientation) |
| A7 + B7 | USB_DM |
| A8 / B8 | SBU1 / SBU2 (to the dock switches) |

The board is a USB 2.0 full-speed device on GPIO7/GPIO8 with 22 Ω series
resistors. The PMIC also watches D+/D− for charger detection on attach.

---

## 9. Test points and pads

| Ref | Net | Use |
|---|---|---|
| TP1 | RST_N | Reset (pull to GND) |
| TP2 | 2V7 | Main rail probe / external supply for bring-up |
| TP3 | GND | |
| TP4 | SHPACT | Pull high to put the nPM1100 in ship mode. USB wakes it |
| TP5 | VSYS | |
| J2 | VBAT (+) / GND (−) | Battery wires |

---

## 10. Full netlist (from PCB pads)

```
2V7        : C9 C10 C11 C12 C19 C22 C23 C24 C27 C32 C33 (.1)  D1.4  L2.2  Q1.2(S)  R2.2 R3.2 R6.2 R7.2 R8.2 R19.1
             SW0.1  TP2  U1.10 U1.14 U1.25 U1.32  U2.1(VOUTB)  U3.5 U3.8  U4.B1  U5.5  U6.6  U7.6  U8.3(EN) U8.5(VDD)
ANT        : U1.16  Z1.1  Z2.1
ANT_FEED   : ANT1.1  Z4.2  Z5.1
AVDD15     : C3.1  C4.1  U1.18
BAT_GATE   : Q2.5(G2)  Q2.6(D1)  R22.1
BAT_SENSE_EN: Q2.2(G1)  R9.1  U1.23(GPIO15)
BOOT       : R4.1  R5.2  U1.31(GPIO28)
BOOT_SRC   : Q1.3(D)  R5.1  SW0.2
CC1        : J1.A5  R16.1  U5.1
CC2        : J1.B5  R17.1  U5.2
CHG_N      : U1.3(GPIO2)  U2.8
CP_N / CP_P: C21  U8.4 / U8.6
DBG_EN     : U5.4  U6.4  U7.4
DCDC_OUT   : C5.1 C6.1 C7.1  L1.2  U1.8  U1.19
DEC        : C17.1  U2.21
ERR_N      : U1.30(GPIO27)  U2.10
ICHG       : R1.1  U2.12
IMU_CS     : U1.29(GPIO26)  U3.12
IMU_INT1   : U1.11(GPIO9)   U3.4
IMU_MISO   : U1.28(GPIO25)  U3.1
IMU_MOSI   : U1.27(GPIO24)  U3.14
IMU_SCK    : U1.26(GPIO23)  U3.13
ISP_N      : Q1.1(G)  R3.1  U7.1
LED_B      : R12.2  U1.2(GPIO1)
LED_B_K    : D1.3  R12.1
LED_G      : R8.1  R11.2  U1.1(GPIO0)
LED_G_K    : D1.2  R11.1
LED_R      : R10.2  U1.22(GPIO14)
LED_R_K    : D1.1  R10.1
MAG_SCL    : R6.1  U3.3  U4.A2
MAG_SDA    : R7.1  U3.2  U4.B2
NPM_SW     : L2.1  U2.22
NTC        : R18.1  U2.14
RF3V3      : C1.1 C2.1 C20.1  U1.17  U8.1(VOUT)
RF_MATCH   : Z2.2  Z3.1  Z4.1
RST_N      : C14.1  R2.1  TP1  U1.15(PU_CHIP)  U6.1
SBU1       : J1.A8  U6.2
SBU2       : J1.B8  U7.2
SHPACT     : TP4  U2.6
SW_DCDC    : L1.1  U1.9
USB_DM     : J1.A7 J1.B7  R14.1  U2.19
USB_DM_MCU : R14.2  U1.5(GPIO8)
USB_DP     : J1.A6 J1.B6  R13.1  U2.20
USB_DP_MCU : R13.2  U1.4(GPIO7)
VBAT       : C18.1  J2.1  Q2.4(S2)  R22.2  U2.11(SHPHLD)  U2.15
VBAT_SENSE : C28.1  R20.2  R21.1  U1.24(GPIO17)
VBAT_SW    : Q2.3(D2)  R20.1
VBUS       : C15.1  FB1.1  J1.A4B9 J1.B4A9  U2.17
VBUS_MCU   : C13.1  FB1.2  U1.6
VDDCORE    : C8.1  U1.7
VSYS       : C16.1  TP5  U2.2(VOUTBSET1)  U2.9(VTERMSET)  U2.16
XTAL32K_IN : C25.1  U1.12  X2.1
XTAL32K_OUT: C26.1  U1.13  X2.2
XTAL_HF_IN : U1.20  X1.1
XTAL_HF_OUT: R15.2  U1.21
XTAL_HF_X  : R15.1  X1.3
GND        : all capacitor pin 2s, J1 GND/shell, J2.2, Q2.1, R1 R4 R9 R16 R17 R18 R19 R21 (.2), SW0.3/.4, TP3,
             U1.33(EP), U2.3/.4/.5/.7/.23/.25, U3.6/.7, U4.A1, U5.3, U6.3, U7.3, U8.2, X1.2/.4, Z1.2 Z3.2 Z5.2 (DNP)
NC         : ANT1.2, U2.13/.18/.24, U3.9(INT2)/.10/.11, U6.5, U7.5
```
