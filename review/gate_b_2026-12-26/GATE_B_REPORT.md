# GATE B Delivery Report — MachCanhBang Fixed-Wing Flight Controller (`REV A`)

- **Date:** 2026-12-26
- **Board:** `/home/jangcena/h562-template/kicad/MachCanhBang.kicad_pcb` (`86.0 × 80.0 mm`, `R = 3.0 mm` rounded corners, 4-layer JLCPCB)
- **Tools & Versions:** KiCad `10.0.9` (`kicad-cli`, `pcbnew`), `layout_audit.py`, `jlc_rules.py`, `pour_audit.py`, `zone_islands.py`, `pin1_dir.py`, `verify_netlist_parity.py`
- **Verification Basis:** All numbers and images below were generated from a **fresh full copy** of `/home/jangcena/h562-template/kicad/` (`/tmp/fc-fresh-verify/`), byte-verified against the working build (`/tmp/fc-work/`). Pre-Gate-A backup preserved at `kicad/backup/pre_gate_a_v2_2026-12-26/`.

---

## 1. Verification Numbers Table

| Check | Result | Target / Notes |
|---|---|---|
| **DRC (`--severity-all --schematic-parity --refill-zones`) — Copper / Clearance / Shorts / Edge / Holes / Thermals** | **0 errors, 0 warnings** | 0 (`clearance`, `shorting_items`, `tracks_crossing`, `copper_edge_clearance`, `hole_clearance`, `starved_thermal`, `via_dangling`, `track_dangling`, `isolated_copper` all **0**) |
| **DRC — Silkscreen (`silk_overlap`, `silk_over_copper`, `silk_edge_clearance`)** | **0 errors, 0 warnings** | 0 |
| **DRC — Unconnected items (`--refill-zones`)** | **0** | 0 (100% of 55 multi-pad nets connected) |
| **DRC — Courtyard overlap** | **5** *(all intentional)* | Exclusively `U2` (mounted on 8.5 mm female headers) over nested cavity parts `U1`, `U3`, `C1`, `C2`, `R1` (~6.0 mm physical vertical clearance) |
| **DRC — Schematic parity** | **6 info** *(0 real mismatches)* | 6 benign `Sim.Pins` field differences on `D1..D8` / `Q1` |
| **Pad-by-pad netlist comparison (`verify_netlist_parity.py`)** | **240/240 pins OK (0 wrong, 0 missing, 0 extra)** | Independent XML netlist vs PCB pad-net proof |
| **JLCPCB 4-layer floor (`jlc_rules.py check --drc`)** | **0 errors, 1 warning** | Canary rule caught 199 track segments (proves KiCad reads `.kicad_dru`). Warning: `min_text_height=0.8 < 1.0` JLC floor (all board silkscreen uses `0.85–1.0 mm` with `0.15 mm` stroke) |
| **`layout_audit.py` — ERROR level (all 8 categories)** | **0** | `acute_angle=0`, `off_45=0`, `micro_segment=0`, `dangling=0`, `silk_text_small=0`, `silk_text_upside_down=0`, `track_between_pads=0`, `courtyard_tight=0` |
| **`layout_audit.py` — Pad entry (`off_center` / `oblique`)** | **0 / 0** | Clean axial center entry on all 0603, SOT-23, SMA, 1812, JST-GH, and square pin-1 THT pads |
| **`layout_audit.py` — `collinear_unmerged` / `t_junction` / `net_many_widths`** | **0 / 0 / 0** | Clean merged segments, max 2 widths per net |
| **`layout_audit.py` — `corner_90`** | **4** *(low-speed 50 Hz PWM)* | 4 corners at `R5.1..R8.1` (`PWM_S1..S4`, 50 Hz servo signals) kept outside the 0603 pad body (`0` on SPI, I2C, UART, ADC, power) — see Section 5 |
| **`layout_audit.py` — `signal_via_no_return` (`<= 1.0 mm`)** | **4 / 48 signal vias** *(0 on high-speed nets)* | 44/48 signal vias have a dedicated GND return via `<= 0.98 mm`. Remaining 4 are low-speed 50 Hz PWM/DC LED (`PWM_S1`, `PWM_S2`, `PWM_AUX2`, `LED1`); **0** on SPI1, I2C1, I2C4, UARTs, ADC |
| **Zones (`pour_audit.py` + `zone_islands.py`)** | **0 flags** | `In1.Cu` GND: **1 island** (`6090.7 mm²`); `In2.Cu` `+5V`: **1 island** (`1899.4 mm²`); `In2.Cu` `+3V3`: **1 island** (`1918.5 mm²`); `B.Cu` GND: `5288.9 mm²`. All zones Thermal relief + Island removal = Always |
| **Polarity check (`pin1_dir.py`)** | **0 CHECK flags** | All 23 polarized parts (`C3`, `D1`, `D2`, `D3..D8`, `Q1`, `J1..J11`, `U1..U3`) match schematic polarity |
| **Teardrops** | **Flagged on 250 pads + 213 vias; 0 generated zones** | KiCad 10 CLI/Python sets teardrop properties but does not run the GUI teardrop polygon generator (`teardrops = 0`). See Open Question #1 |

**Board Stats:** 58 footprints, 491 track segments (0 arcs), 213 vias (48 signal, 13 power, 152 GND including 43 return vias + 90 perimeter/internal stitching vias + 19 local pad GND vias), 4 copper zones.

---

## 2. Visual Evidence Pack (`review/gate_b_2026-12-26/`)

- **3D Renders (High Quality):**
  - Top assembled view (`U2` at `Z = +8.5 mm` socket height): `gate_b_3d_top.png`
  - Bottom view (`B.Cu` routing, GND pour, stitching vias, silkscreen legend): `gate_b_3d_bottom.png`
  - Isometric perspective view: `gate_b_3d_iso.png`
  - Cutaway top view (`U2` 3D body hidden, revealing nested `U1` IMU + `U3` Baro): `gate_b_3d_cavity.png`
- **S3 Critical Block Close-ups:**
  - IMU & Baro stacked cavity (`U1`, `U3`, `C1`, `C2`, `R1`, SPI1): `closeup_s3_imu_baro_cavity.png`
  - Power input protection chain (`J1 → F1 → D2 → D1 → C3/C4`) & Servo/ESC outputs: `closeup_s3_power_chain.png`
  - Left comms column (`J7, J9, J5, J6, J8`) & Battery ADC (`J2, R2..C6`): `closeup_s3_comms_adc.png`
- **Copper & Silkscreen Layer SVGs:**
  - Composite top (`F.Cu + F.SilkS + Edge.Cuts`): `gate_b_top_composite.svg`
  - Composite bottom (`B.Cu + B.SilkS + Edge.Cuts`, mirrored): `gate_b_bottom_composite.svg`
  - Individual layers in `svg/`: `MachCanhBang-F_Cu.svg`, `MachCanhBang-In1_Cu.svg`, `MachCanhBang-In2_Cu.svg`, `MachCanhBang-B_Cu.svg`, `MachCanhBang-F_Silkscreen.svg`, `MachCanhBang-B_Silkscreen.svg`

---

## 3. Layer Usage Table (4-Layer JLCPCB Stackup)

| Layer | Role | Contents | Forbidden |
|---|---|---|---|
| **`F.Cu`** | Top signal & local power | Component pads, high-current input chain (`J1→F1→D2→D1→C3/C4` at `0.8–1.0 mm`), `C1→U1.1` & `C2→U3.1` pad-through decoupling, IMU inner SPI1 (`CS, INT1`), local ADC / Servo / LED / Buzzer fanouts | Fragmented GND copper pours |
| **`In1.Cu`** | Solid Ground Plane | **Unbroken 1-island GND plane** (`6090.7 mm²`), Thermal relief on all pads, Island removal = Always | **0 signal or power tracks** |
| **`In2.Cu`** | Split Power Planes | Non-overlapping 1-island **`+3V3` pour** (`1918.5 mm²`, center cavity `U2.L41/42/S8`, `U1/C1`, `U3/C2`, `R16/R17`) and 1-island U-shaped **`+5V` pour** (`1899.4 mm²`, `J5..J9`, `U2.R41/42`, `D1/C3/C4`, `J11.1`, `R19.1`), separated by `>= 1.0 mm` | Signal tracks, sense-only pours |
| **`B.Cu`** | Bottom signal & GND shield | Secondary 45° signal buses (`IMU_MISO/SCK/MOSI/INT2`, `BARO_INT`, `I2C1_SDA`, `VSERVO_ADC`, `PWM_S1..S4/AUX1/AUX2`, `UART*_TX`, `LED1..4`) routed cleanly around `U2` top/bottom corridors (`0` tracks between any two adjacent pins!) + secondary GND copper pour (`5288.9 mm²`) stitched to `In1.Cu` | Tracks passing between adjacent pads of any component |

---

## 4. Changes Since GATE A v2

| Part / File | Change | Reason |
|---|---|---|
| `R12` (20k 0603, non-polarized) | Rotated `180°` in place at `(75.5, 31.24)` | Faces `R12.1` (`VX_SENSE`) directly toward `J3.7` (straight 5.18 mm shot) and aligns `R12.2` (`VSERVO_ADC`) vertically above `R13.1` and `C7.1` |
| `C7` (100n 0603) | Nudged `-0.04 mm` in X (`75.50 → 75.46`) | Exact vertical collinearity (`X = 74.68 mm`) of `R12.2`, `R13.1`, and `C7.1` |
| `U2` 3D model instance | Set `Z` offset to `+8.5 mm` on PCB instance | Matches physical height of WeAct CoreBoard seated in 8.5 mm female headers above `U1` (5.00 mm) and `U3` (5.05 mm) |
| `footprints/` & `3dmodels/` | Moved from repo root into `kicad/` | Resolves `${KIPRJMOD}/footprints/...` and `${KIPRJMOD}/3dmodels/...` cleanly in KiCad GUI |

---

## 5. Decisions Taken by Agent & Accepted Warnings

1. **Zero `track_between_pads` across the entire board (0 waivers):** Rather than routing signals through the `0.84 mm` gaps between `U2`'s 2.54 mm THT pins (which increases hand-soldering bridge risk), outer-row pins exit outward and inner-row pins route cleanly inside the cavity and around `U2`'s top (`Y = 10.0..11.4` / `Y = 1.5..5.5`) and bottom (`Y = 67.5..69.0` / `Y = 73.5..78.0`) corridors.
2. **`IMU_SCK` / `IMU_MOSI` / `IMU_INT2` routed on `B.Cu` (0 vias) over solid `In1.Cu` GND:** Total lengths ~34–42 mm over a continuous unbroken ground plane (`0` vias, `0` pass-throughs, well below the ~100 mm critical length at 24 MHz SPI).
3. **4 `corner_90` warnings on 50 Hz servo signals (`PWM_S1..S4`) entering `R5.1..R8.1`:** Retained to guarantee `0` `pad_entry_off_center`, `0` `pad_entry_oblique`, and `0` `micro_segment` on those 0603 pads. At 50 Hz servo PWM (1–2 ms pulses), a 90° bend has zero electrical effect.
4. **4 low-speed signal vias without a GND return via within `1.0 mm`:** `PWM_S1`, `PWM_S2`, `PWM_AUX2` (50 Hz servo PWM) and `LED1` (DC status LED) sit in dense clusters where a GND via within 1.0 mm would breach `Power` netclass clearance (`0.25 mm`); nearest GND vias are ~1.3–1.8 mm away. All high-speed / sensitive nets (`SPI1`, `I2C1`, `I2C4`, `UARTs`, `ADC`) have **0** missing return vias.
5. **Reproducible script pipeline preserved in `scripts/`:** `pcb_setup_and_place.py`, `route_s3_s4.py`, `zones_s5.py`, `silkscreen_s6.py`, `build_fc_pcb.py`, `verify_netlist_parity.py`. Any Gate B review tweak rebuilds the entire board deterministically in ~15 seconds.

---

## 6. Cannot Be Verified by Tools (Reviewer / Bench Check Required)

- **EMI / High-speed SPI1 signal integrity** on the ~34–42 mm `IMU_SCK`/`MOSI` runs (verify clean 12–24 MHz SPI clock edge on oscilloscope on Rev A prototype).
- **Power input surge / thermal behavior** under worst-case 1.5 A polyfuse trip and `D2` (`SMAJ5.0A`) transient clamping; voltage drop across `F1` + `D1` (`SS34`) under full servo/GPS/telemetry load (~4.5–4.6 V at `+5V`).
- **Vibration / acoustic coupling** of the socketed `U2` board and directly soldered `U1` (`GY-601N1`) IMU inside the airframe; verify foam/tape isolation over `U3` (`BMP388`) baro port if needed.
- **Physical clearance** of mating JST-GH / JST-XH / servo plugs and WeAct USB-C cable / SWD plug inside your fuselage bay.

---

## 7. Open Questions for GATE B Approval

1. **Teardrops (`teardrops = 0`):** All 250 pads and 213 vias have teardrops enabled in KiCad properties, but KiCad 10 CLI/Python cannot generate teardrop polygons automatically. Before fab export, would you like to open `kicad/MachCanhBang.kicad_pcb` in KiCad GUI and click **Edit → Edit Teardrops… → OK** (then save), or ship without teardrops?
2. **Board stackup / fab spec confirmation for JLCPCB (`kicad-jlc-fab` next):** Confirm **4-layer, 1.6 mm thickness, green solder mask, HASL lead-free (or ENIG?), 1 oz outer / 0.5 oz inner copper, top-side SMT assembly only** (hand-solder `U2` 2×22 female headers, `U1`, `U3`, `J1..J4`, `J11`)?
3. **GATE B Sign-off:** Do you approve **GATE B** as-is (proceed directly to `kicad-design-review` + `kicad-jlc-fab` JLCPCB order package), or are there any layout/silkscreen tweaks you want before Gate C?
