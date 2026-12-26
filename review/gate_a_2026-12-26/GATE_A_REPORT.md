# GATE A — Placement Review: MachCanhBang FC (REV A)

**Date:** 2026-12-26  
**Board:** `MachCanhBang.kicad_pcb` (`100.0 × 80.0 mm`, `R = 3.0 mm` rounded corners, 4-layer JLCPCB)  
**Stackup:** `F.Cu` (Sig) / `In1.Cu` (Solid GND plane) / `In2.Cu` (PWR + Sig) / `B.Cu` (GND + short breakouts), 1.6 mm, 1 oz outer  
**Net classes:** `Default` (`0.20 / 0.20 mm`, via `0.50 / 0.30 mm`), `Power` (`0.50 / 0.25 mm`, via `0.60 / 0.30 mm`)  
**Tooling:** KiCad `10.0.9`, `jlc_rules.py` (35 multilayer rules + SMD courtyard spacing), `layout_audit.py`

---

## 1. Pre-Layout Schematic Updates (Verified)
- **`D2` protection order & symbol:** Moved `D2` (`SMAJ5.0A`) downstream of `F1` (`1.5A` polyfuse): `J1 -> VIN_5V -> F1 -> VIN_F -> D2 (to GND) & D1 (SS34) -> +5V`. Switched `D2` symbol from bidirectional `Device:D_TVS` to unidirectional `Diode:SMAJ5.0A`.
- **`J5` (`GPS_COMPASS`) pinout:** Reordered to Pixhawk / MicoAir MGA01 6-pin JST-GH standard (`1:+5V, 2:USART2_TX, 3:USART2_RX, 4:I2C4_SCL, 5:I2C4_SDA, 6:GND`).
- **Mounting holes:** Added `H1..H4` (`MountingHole:MountingHole_3.2mm_M3`, 3.2 mm NPTH) in the 4 corners (`91.0 × 71.0 mm` pitch, `4.5 mm` from edges).
- **Verification:** `kicad-cli sch erc` = 0 errors; `netlist_diff.py` confirmed 234/240 pins untouched, only `D2.1` + `J5.2..6` moved and `H1..H4` added (54 → 58 components).

---

## 2. Gate A Checks (Pre-Routing)

| Check | Result | Note |
|---|---|---|
| JLC 4-layer rules (`jlc_rules.py check`) | **0 errors**, 1 warning | 35 rules loaded; warning is JLC floor `min_text_height=0.8` (all board silkscreen is `1.0 mm`) |
| Courtyard overlaps (`courtyards_overlap`) | **0** | All 58 parts clear with JLC SMD spacing |
| Copper / hole edge clearance | **0** | All copper/holes inside margin |
| Schematic vs PCB parity | **0 real issues** | 6 benign `Sim.Pins` field strings only; 0 net/pad/footprint mismatches |
| `layout_audit.py` ERROR / WARNING | **0 / 0** | 0 tight courtyards, 0 upside-down/small silkscreen |
| Silkscreen (`silk_overlap` / `silk_over_copper`) | 18 / 3 | Deferred to S6 (final silkscreen polish after routing) |
| Unconnected items | 130 | Expected pre-routing |

---

## 3. Block Placement Table

| Block | Parts | Position (board mm) | Side | Why it is there |
|---|---|---|---|---|
| Mounting Holes | `H1..H4` (M3) | `(4.5, 4.5)`, `(95.5, 4.5)`, `(4.5, 75.5)`, `(95.5, 75.5)` | THT | Symmetric `91 × 71 mm` corner pattern, 4.5 mm from edges for strong M3 standoff support |
| MCU Core | `U2` (WeAct H562) | Center `(50.0, 39.5)` | Top (THT) | MicroSD accessible near nose (`-Y`); USB-C & right-angle SWD header unobstructed at tail (`+Y`) |
| IMU (SPI1) | `U1` (GY-601N1), `C1` | Upper-left `(14.5, 24.0)`, `180°` | Top | SPI pins 1–8 face directly toward `U2.L11..L16` (`SPI1`); isolated from power/servo noise over solid `In1.Cu` GND |
| Barometer (I2C1) | `U3` (BMP388), `C2`, `R14`, `R15`, `R1` | Upper-right `(86.5, 23.0)`, `270°` | Top | 1×7 header faces directly toward `U2.R13/R14` (`PB6/PB7` I2C1); nose cleanly inside right edge |
| Power Input & Protection | `J1`, `F1`, `D2`, `D1`, `C3`, `C4` | Bottom-right `(73.5..81.5, 47.5..72.0)` | Top | Straight-line `J1 -> F1 -> D2 -> D1 -> C3/C4` right beside `U2.R41/R42` (`+5V`); uniform polarity (K/+ left, A/- right) |
| Battery Sense (ADC1) | `J2`, `R2`, `R3`, `C5`, `R4`, `C6` | Top-left `(13.0..26.5, 4.5..14.5)` | Top | Right beside `U2.L1/L2` (`PC0/PC1` ADC1); short analog filter path away from power input |
| Comms Ports | `J7` (RC_RX), `J5` (GPS), `J8` (Airspeed), `J9` (AUX), `J6` (Telem), `R16`, `R17` | Lower-left `(7.5..21.0, 42.0..69.5)` | Top | 2 neat vertical columns with ~7 mm grip gap; close to `U2` left-side UART4/USART2/USART3/UART7/I2C4 pins |
| Servo PDB & ESC Out | `J3`, `R5..R10`, `R12`, `R13`, `C7`, `J4`, `R11` | Right edge `(89.5..95.5, 36.5..66.6)` | Top | Clean right-edge PWM bank; 100 Ω resistors aligned 1:1 on 2.54 mm pitch with `J3`/`J4` pins |
| Status LEDs | `D4`, `D5`, `D6`, `D7`, `D8`, `D3`, `R18`, `R19`, `R21..R24` | Top-right `(73.5..87.0, 4.5..9.0)` | Top | Single aligned indicator row; all 6 LEDs same polarity (`270°`, K up / A down) |
| Buzzer Driver | `J11`, `Q1`, `R20` | Mid-right `(73.5..79.5, 36.5..42.0)` | Top | Close to `U2` and `+5V` rail, away from IMU |

---

## 4. Measured Critical Pair Distances (Pad-to-Pad)

| Critical Pair | Distance (mm) |
|---|---|
| `C1.1` → `U1.1` (IMU `+3V3` decoupling) | **4.40 mm** |
| `U1.3` (SCK) → `U2.L12` (`PA5` SPI1_SCK) | **10.35 mm** |
| `C2.1` → `U3.1` (Baro `+3V3` decoupling) | **5.88 mm** |
| `U3.3` (SCL) → `U2.R13` (`PB6` I2C1_SCL) | **13.15 mm** |
| `J1.1` → `F1.1` (`+5V` in → Polyfuse) | **6.60 mm** |
| `F1.2` → `D2.1` (Polyfuse → TVS Cathode) | **6.88 mm** |
| `D2.1` → `D1.2` (TVS Cathode → SS34 Anode) | **6.80 mm** |
| `D1.1` → `C4.1` (SS34 Cathode → 100n `+5V`) | **6.05 mm** |
| `C4.1` → `U2.R41` (`+5V` → WeAct 5V input) | **10.13 mm** |
| `R5.2` → `J3.1` (Servo series resistor → `J3`) | **5.18 mm** |

---

## 5. Assembly & Height Notes
- **Assembly side:** 100% **Top side** (bottom side completely flat for foam tape / M3 standoffs).
- **SMT (JLCPCB top-side or reflow):** 0603 R/C/LEDs (`36` parts), `SOT-23` `Q1`, `D_SMA` `D1/D2`, `1812` `F1`, `CP_Elec` `C3`, JST-GH `J5/J6/J7/J9`.
- **Hand-soldered THT:** 3 breakout modules (`U1`, `U2`, `U3` on 2.54 mm headers), `J1/J2` (JST-XH), `J8` (PicoBlade THT), `J3/J4/J11` (2.54 mm pin headers). All THT pins have >= 2 mm soldering iron clearance; zero SMD parts hidden under `U2`.
- **Tallest component:** `U2` WeAct core board on female headers (~15–18 mm total height), followed by `C3` (`7.7 mm`) and `J1/J2` JST-XH (~7 mm).

---

## 6. Images in this Pack
- Top placement SVG: `gate_a_top.svg`
- Bottom placement SVG: `gate_a_bottom.svg`
- Top 3D render: `gate_a_top_3d.png`
- Bottom 3D render: `gate_a_bottom_3d.png`
