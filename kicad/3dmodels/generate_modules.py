#!/usr/bin/env python3
"""Generate / align STEP AP214 3D models for MachCanhBang modules in h562-template.

Models generated (all aligned 1:1 to their matching .kicad_mod footprints):
  1. WeAct_STM32H5xxVxT6_CoreBoard.step
     Re-originated from WeAct Studio's official V10 3D STEP model
     (38.62 x 69.10 mm, 2x22 headers at X=+/-15.24/+/-17.78, Y in [-26.67, +26.67],
     2x4 SWD/UART header, 4x M3 holes at (+/-16.51, +/-31.75)).
  2. GY-601N1.step
     Purple 17.8 x 20.6 mm ICM-45686 + MCU IMU module:
     Left 1x8 header at X=-7.62 mm (Y in [-8.89, +8.89], pin 1 VCC at top +Y_3d),
     Right 1x6 unpopulated/populated row at X=+7.62 mm (Y in [-6.35, +6.35], 600 mil width).
  3. BMP388_CJMCU-390.step
     Purple 18.7 x 19.1 mm T-shaped CJMCU-390 / BMP388 barometer module:
     Bottom 1x7 header at Y_3d=-8.00 mm (X in [-7.62, +7.62], pin 1 VCC on left),
     Top sensor peninsula (+Y_3d) with metal-lid BMP388 & vent port, right M3 hole.

Coordinate convention (KiCad 3D):
  +X = right, +Y = up (y_3d = -y_fp), +Z = up out of carrier PCB F.Cu.
  Male pin header insulator bottom sits at Z = 0.0 mm; pins descend into -Z.

Run with:
  ~/.local/share/kicad-3d-venv/bin/python /home/jangcena/h562-template/3dmodels/generate_modules.py
"""

from __future__ import annotations

import sys
from pathlib import Path

SKILL_SCRIPTS = Path("/home/jangcena/.gemini/config/skills/kicad-3d-model/scripts")
sys.path.insert(0, str(SKILL_SCRIPTS))

import build123d as bd  # noqa: E402
from primitives import (  # noqa: E402
    colored,
    export_assembly,
    ic_qfn,
    pcb_polygon,
    pcb_rect,
    pin_header,
    place,
    smd_chip,
    sot23,
    unpopulated_pads,
)

OUT_DIR = Path(__file__).resolve().parent
WEACT_OFFICIAL_STEP = Path("/tmp/weact_h5_repo/Hardware/WeAct-STM32H5xxVxTxCoreBoard_V10 3D.step")


# ---------------------------------------------------------------------------
# 1. WeAct Studio STM32H562VGT6 CoreBoard (re-origin official STEP)
# ---------------------------------------------------------------------------
def build_weact_official(out_path: Path) -> Path:
    if not WEACT_OFFICIAL_STEP.exists():
        raise FileNotFoundError(
            f"Official WeAct STEP not found at {WEACT_OFFICIAL_STEP}. "
            "Clone https://github.com/WeActStudio/WeActStudio.STM32H5_100Pin_CoreBoard first."
        )
    shape = bd.import_step(str(WEACT_OFFICIAL_STEP))
    # Locate the exact PCB solid (38.62 x 69.10 mm) to compute exact center
    pcb = [s for s in shape.solids() if s.bounding_box().size.X > 35 and s.bounding_box().size.Y > 65][0]
    pbb = pcb.bounding_box()
    cx = (pbb.min.X + pbb.max.X) / 2.0
    cy = (pbb.min.Y + pbb.max.Y) / 2.0
    # In WeAct official STEP: PCB bottom = -1.6914, header insulator bottom = -4.1914 (2.50 mm thick).
    # Shift Z by +4.1914 so header insulator bottom rests cleanly at Z = 0.000 on carrier F.Cu.
    z_shift = -pbb.min.Z + 2.50
    moved = bd.Pos(-cx, -cy, z_shift) * shape
    bd.export_step(moved, str(out_path))
    bb = moved.bounding_box()
    print(
        f"Exported OFFICIAL {out_path} ({out_path.stat().st_size / 1024:.1f} KB) | "
        f"X=[{bb.min.X:.2f}, {bb.max.X:.2f}] ({bb.size.X:.2f} mm), "
        f"Y=[{bb.min.Y:.2f}, {bb.max.Y:.2f}] ({bb.size.Y:.2f} mm), "
        f"Z=[{bb.min.Z:.2f}, {bb.max.Z:.2f}] ({bb.size.Z:.2f} mm)"
    )
    return out_path


# ---------------------------------------------------------------------------
# 2. GY-601N1 (Purple 17.8 x 20.6 mm ICM-45686 + MCU module)
#    Orientation matches footprint & product photo:
#      Left  1x8 header (pins 1..8 VCC..INT2) at X = -7.62 mm, Y_3d in [+8.89..-8.89]
#      Right 1x6 row    (pins 9..14 V..P)     at X = +7.62 mm, Y_3d in [+6.35..-6.35]
#      Exact 15.24 mm (600 mil) breadboard spacing between left & right columns.
# ---------------------------------------------------------------------------
GY601_CFG = {
    "pcb_w": 17.8,
    "pcb_h": 20.6,
    "pcb_t": 1.6,
    "seating_z": 2.54,
    "col_x": 7.62,            # Left at -7.62 mm, Right at +7.62 mm (15.24 mm = 600 mil)
    "mount_x": 4.1,
    "mount_y": 7.62,          # Two M2.5 holes at (+4.1, +7.62) and (+4.1, -7.62)
    "mount_drill": 2.5,
    "populate_right_hdr": False,  # User soldered only left 1x8; right 1x6 left as gold pads
}


def build_gy601n1(out_path: Path) -> Path:
    c = GY601_CFG
    z_bot = c["seating_z"]
    z_top = z_bot + c["pcb_t"]

    # Right 1x6 pad coords (3D: y_3d = +6.35 down to -6.35)
    right_pads = [(c["col_x"], 6.35 - j * 2.54) for j in range(6)]
    mount_coords = [(c["mount_x"], c["mount_y"]), (c["mount_x"], -c["mount_y"])]
    all_holes = [(x, y, c["mount_drill"]) for x, y in mount_coords] + [(x, y, 0.95) for x, y in right_pads]

    parts: list[bd.Shape] = []
    parts += pcb_rect(
        c["pcb_w"],
        c["pcb_h"],
        t=c["pcb_t"],
        z_bot=z_bot,
        corner_r=0.3,
        holes=all_holes,
        color="pcb_purple",
        label="GY601N1_PCB",
    )
    parts += unpopulated_pads(
        mount_coords,
        pcb_z_bot=z_bot,
        pcb_t=c["pcb_t"],
        drill=c["mount_drill"],
        od=4.3,
        color="gold",
        label="MountRings",
    )
    if c["populate_right_hdr"]:
        parts += place(
            pin_header(
                cols=6,
                rows=1,
                pitch=2.54,
                direction="down",
                pcb_z_bot=z_bot,
                pcb_t=c["pcb_t"],
                insulator_h=c["seating_z"],
                pin_protrude=6.0,
                label="Hdr_1x6",
            ),
            x=c["col_x"],
            y=0.0,
            rz=90.0,
        )
    else:
        parts += unpopulated_pads(
            right_pads,
            pcb_z_bot=z_bot,
            pcb_t=c["pcb_t"],
            drill=0.95,
            od=1.7,
            color="gold",
            label="RightPads_1x6",
        )

    # Left 1x8 downward male pin header (rotated 90 deg so 8 pins run along Y)
    parts += place(
        pin_header(
            cols=8,
            rows=1,
            pitch=2.54,
            direction="down",
            pcb_z_bot=z_bot,
            pcb_t=c["pcb_t"],
            insulator_h=c["seating_z"],
            pin_protrude=6.0,
            label="Hdr_1x8",
        ),
        x=-c["col_x"],
        y=0.0,
        rz=90.0,
    )

    # SOT-23-5 LDO near top (VCC/GND)
    parts += place(sot23(z_base=z_top, pins=5, label="LDO_3V3"), x=-0.6, y=8.2)

    # Companion MCU QFN (4.0x4.0 mm) upper-right of center
    parts += place(ic_qfn(4.0, 4.0, 0.85, z_base=z_top, label="MCU_QFN"), x=1.9, y=1.6)

    # ICM-45686 IMU LGA-14 (3.0x2.5 mm) lower-center
    parts += place(ic_qfn(3.0, 2.5, 0.85, z_base=z_top, label="ICM45686"), x=0.2, y=-3.4)

    # Power LED near bottom (INT2)
    parts += place(smd_chip("0603", "led", z_base=z_top, label="LED_PWR"), x=-0.2, y=-8.4)

    # Decoupling MLCCs & resistors (matching uploaded product photo)
    for idx, (cx, cy, rot, kind, pkg) in enumerate(
        [
            (-1.2, 5.4, 0.0, "cap", "0603"),
            (-1.2, 4.3, 0.0, "cap", "0603"),
            (-1.2, 3.0, 0.0, "res", "0402"),
            (-1.2, 2.1, 0.0, "res", "0402"),
            (1.2, 4.8, 90.0, "res", "0402"),
            (2.2, 4.8, 90.0, "res", "0402"),
            (3.4, 4.8, 90.0, "res", "0402"),
            (2.9, -1.6, 0.0, "res", "0402"),
            (2.9, -2.6, 0.0, "res", "0402"),
            (2.9, -3.6, 0.0, "res", "0402"),
            (-2.3, -1.8, 90.0, "res", "0402"),
            (-2.3, -3.4, 90.0, "res", "0402"),
            (-2.3, -5.0, 90.0, "res", "0402"),
        ]
    ):
        parts += place(smd_chip(pkg, kind, z_base=z_top, label=f"P{idx+1}"), x=cx, y=cy, rz=rot)

    path, _ = export_assembly(parts, out_path, label="GY-601N1")
    return path


# ---------------------------------------------------------------------------
# 3. BMP388_CJMCU-390 (Purple 18.7 x 19.1 mm T-shaped Barometer module)
#    Orientation matches footprint & orthographic product photo:
#      Bottom 1x7 header (pins 1..7 VCC..INT left-to-right) at Y_3d = -8.00 mm
#      Top sensor peninsula (+Y_3d) holding metal-lid BMP388 w/ vent port
#      Right M3 mounting hole at X = +6.2 mm, Y_3d = +1.6 mm
# ---------------------------------------------------------------------------
BMP388_CFG = {
    "body_w": 18.7,
    "body_h": 14.1,
    "tab_w": 6.7,
    "tab_h": 5.0,
    "chamfer": 2.0,
    "pcb_t": 1.6,
    "seating_z": 2.54,
    "hdr_y_3d": -8.0,         # y_fp = +8.00 mm (1.55 mm from bottom edge)
    "mount_x": 6.2,
    "mount_y_3d": 1.6,        # y_fp = -1.60 mm
    "mount_drill": 3.0,
}


def build_bmp388_cjmcu390(out_path: Path) -> Path:
    c = BMP388_CFG
    z_bot = c["seating_z"]
    z_top = z_bot + c["pcb_t"]

    total_h = c["body_h"] + c["tab_h"]
    y_top = total_h / 2.0               # +9.55 mm (top of peninsula)
    y_step = y_top - c["tab_h"]         # +4.55 mm (shoulder line)
    y_bot = -total_h / 2.0              # -9.55 mm (bottom edge)
    hw = c["body_w"] / 2.0
    tw = c["tab_w"] / 2.0
    ch = c["chamfer"]

    # T-shaped polygon with peninsula UP (+Y_3d) and 45-deg top shoulder chamfers
    outline = [
        (-hw, y_bot),
        (hw, y_bot),
        (hw, y_step - ch),
        (hw - ch, y_step),
        (tw, y_step),
        (tw, y_top),
        (-tw, y_top),
        (-tw, y_step),
        (-hw + ch, y_step),
        (-hw, y_step - ch),
    ]

    parts: list[bd.Shape] = []
    parts += pcb_polygon(
        outline,
        t=c["pcb_t"],
        z_bot=z_bot,
        holes=[(c["mount_x"], c["mount_y_3d"], c["mount_drill"])],
        hole_ring_od=4.8,
        ring_color="silver",
        color="pcb_purple",
        label="BMP388_PCB",
    )

    # Bottom 1x7 downward male pin header (Pin 1 VCC at X=-7.62 -> Pin 7 INT at X=+7.62)
    parts += place(
        pin_header(
            cols=7,
            rows=1,
            pitch=2.54,
            direction="down",
            pcb_z_bot=z_bot,
            pcb_t=c["pcb_t"],
            insulator_h=c["seating_z"],
            pin_protrude=6.0,
            label="Hdr_1x7",
        ),
        x=0.0,
        y=c["hdr_y_3d"],
    )

    # BMP388 / BMP390 metal-lid LGA-10 (2.0 x 2.0 x 0.75 mm) on top peninsula
    parts += place(
        ic_qfn(2.0, 2.0, 0.75, z_base=z_top, metal_lid=True, port_hole=True, label="BMP388_Sensor"),
        x=0.0,
        y=y_top - 2.3,
    )

    # 2 decoupling MLCC caps right below sensor
    parts += place(smd_chip("0603", "cap", z_base=z_top, label="C1"), x=0.0, y=y_step - 0.6)
    parts += place(smd_chip("0603", "cap", z_base=z_top, label="C2"), x=0.0, y=y_step - 1.9)

    # 6-pin I2C level-shifter (SOT-363)
    parts += place(ic_qfn(2.1, 1.3, 0.9, z_base=z_top, label="LevelShifter"), x=0.0, y=y_step - 3.9)

    # 4-resistor 10k network (3.2 x 1.6 mm) below level shifter
    parts.append(
        colored(bd.Pos(0.0, y_step - 6.2, z_top + 0.35) * bd.Box(3.2, 1.6, 0.7), "resistor", "RN1_103")
    )

    # SOT-23-5 LDO regulator on left + 0603 cap
    parts += place(sot23(z_base=z_top, pins=5, label="LDO_3V3"), x=-4.4, y=y_step - 6.2, rz=90.0)
    parts += place(smd_chip("0603", "cap", z_base=z_top, label="C3"), x=-7.0, y=y_step - 6.2, rz=90.0)

    # Two 0603 10k pull-up resistors right of RN1 (below mounting hole)
    parts += place(smd_chip("0603", "res", z_base=z_top, label="R1"), x=4.4, y=y_step - 6.2, rz=90.0)
    parts += place(smd_chip("0603", "res", z_base=z_top, label="R2"), x=6.0, y=y_step - 6.2, rz=90.0)

    path, _ = export_assembly(parts, out_path, label="BMP388_CJMCU-390")
    return path


def main() -> int:
    build_weact_official(OUT_DIR / "WeAct_STM32H5xxVxT6_CoreBoard.step")
    build_gy601n1(OUT_DIR / "GY-601N1.step")
    build_bmp388_cjmcu390(OUT_DIR / "BMP388_CJMCU-390.step")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
