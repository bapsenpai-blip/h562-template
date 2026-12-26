# GATE A v2 — Compact Stacked-Cavity Placement: MachCanhBang FC (REV A)

**Date:** 2026-12-26  
**Board:** `86.0 × 80.0 mm` (`R = 3.0 mm` corners, 4-layer JLCPCB) — **14% narrower** than Gate A v1 (`100 × 80 mm`)  
**Stackup:** `F.Cu` (Sig) / `In1.Cu` (Solid GND plane) / `In2.Cu` (PWR + Sig) / `B.Cu` (GND + short breakouts), 1.6 mm, 1 oz outer  
**Mechanical stacking:** `U2` (WeAct H562) plugged into **8.5 mm female 2×22 headers** (`~11.0 mm` underside clearance); `U1` (IMU, `5.00 mm` tall) + `U3` (Baro, `5.05 mm` tall) soldered directly with standard 2.54 mm male pins inside `U2`'s `27.94 mm` inter-header cavity (`~6.0 mm` vertical air gap).

---

## 1. Changes Since Gate A v1
- **Picked up user's schematic update:** `J8` (`AIRSPEED_I2C`) switched from Molex PicoBlade to `JST_GH_BM04B-GHS-TBT_1x04` (all 5 left-edge comms ports are now unified JST-GH).
- **Nested `U1` (IMU) + `U3` (BMP388) inside `U2` cavity:** `U1` centered on aircraft X-axis (`bx = 41.5, by = 22.5, 0°`) with SPI pins 1–8 facing left into `U2.L11..L16`; `U3` sheltered right below (`bx = 41.5, by = 46.5, 90°`) with 1×7 header facing right toward `U2` right header (`3.8 mm` clear of `U1`, `3.6 mm` clear of `U2`'s SWD header).
- **Board shrunk `100 × 80 mm` → `86 × 80 mm`:** Corner M3 mounting holes (`H1..H4`) now at symmetric **`77.0 × 71.0 mm`** pitch (`4.5 mm` from edges).
- **Unified left comms edge:** All 5 JST-GH connectors (`J7` RC_RX, `J9` AUX, `J5` GPS/MAG, `J6` TELEM, `J8` AIRSPD) lined up in one clean vertical column along the left edge.

---

## 2. Gate A v2 Checks (Working Copy `/tmp/fc-work/MachCanhBang.kicad_pcb`)

| Check | Result | Note |
|---|---|---|
| JLC 4-layer rules (`jlc_rules.py check`) | **0 errors** | 35 multilayer rules + SMD spacing active |
| Unintended courtyard overlaps | **0** | 5 intentional stacked-cavity overlaps under `U2` (`U1`, `U3`, `C1`, `C2`, `R1`) only |
| Copper / hole edge clearance | **0** | All copper & holes clear |
| Schematic vs PCB parity | **0 real issues** | 240/240 pins match latest `kicad/MachCanhBang.kicad_sch` (`J8` JST-GH picked up); 6 benign `Sim.Pins` field strings |
| `layout_audit.py` ERROR / WARNING | **0 / 0** | Clean |
| Silkscreen (`silk_overlap` / `silk_over_copper`) | 21 / 2 | Deferred to Step S6 after routing |

---

## 3. Measured Critical Pad-to-Pad Distances

| Critical Pair | Distance (mm) |
|---|---|
| `C1.1` → `U1.1` (IMU `+3V3` decoupling) | **3.68 mm** |
| `U1.6` (CS) → `U2.L11` (`PA4` IMU_CS) | **7.66 mm** |
| `U1.5` (MISO) → `U2.L13` (`PA6` SPI1_MISO) | **8.75 mm** |
| `U1.3` (SCK) → `U2.L12` (`PA5` SPI1_SCK) | **12.25 mm** |
| `C2.1` → `U3.1` (Baro `+3V3` decoupling) | **3.30 mm** |
| `J1.1` → `F1.1` (`+5V` in → Polyfuse) | **7.09 mm** |
| `F1.2` → `D2.1` (Polyfuse → TVS K) | **6.88 mm** |
| `D2.1` → `D1.2` (TVS K → SS34 A) | **6.80 mm** |
| `D1.1` → `C4.1` (SS34 K → 100n `+5V`) | **3.58 mm** |
| `C4.1` → `U2.R41` (`+5V` → WeAct 5V) | **9.36 mm** |
| `R5.2` → `J3.1` (Servo series R → `J3`) | **5.18 mm** |

---

## 4. Images in this Pack
- Cutaway cavity 3D render (without `U2` body): `gate_a_v2_cavity_3d.png`
- Full assembled 3D render: `gate_a_v2_top_3d.png`
- Placement SVG: `gate_a_v2_top.svg`
