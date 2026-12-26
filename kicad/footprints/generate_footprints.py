#!/usr/bin/env python3
"""Generate KiCad 10 .kicad_mod footprints for MachCanhBang modules in h562-template.

All footprints match the exact Footprint library:name strings and pin numbers in
`/home/jangcena/h562-template/MachCanhBang.kicad_sch` and link their matching STEP
models in `${KIPRJMOD}/3dmodels/` with zero offset/rotation.
"""

from __future__ import annotations

from pathlib import Path

PROJECT_DIR = Path("/home/jangcena/h562-template")
FP_ROOT = PROJECT_DIR / "footprints"


def _fmt_line(x1: float, y1: float, x2: float, y2: float, layer: str, width: float) -> str:
    return (
        f'\t(fp_line\n'
        f'\t\t(start {x1:.4g} {y1:.4g})\n'
        f'\t\t(end {x2:.4g} {y2:.4g})\n'
        f'\t\t(stroke (width {width:g}) (type solid))\n'
        f'\t\t(layer "{layer}")\n'
        f'\t)'
    )


def _fmt_rect(x1: float, y1: float, x2: float, y2: float, layer: str, width: float) -> str:
    return (
        f'\t(fp_rect\n'
        f'\t\t(start {x1:.4g} {y1:.4g})\n'
        f'\t\t(end {x2:.4g} {y2:.4g})\n'
        f'\t\t(stroke (width {width:g}) (type solid))\n'
        f'\t\t(fill none)\n'
        f'\t\t(layer "{layer}")\n'
        f'\t)'
    )


def _fmt_poly(pts: list[tuple[float, float]], layer: str, width: float) -> str:
    lines = []
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        lines.append(_fmt_line(x1, y1, x2, y2, layer, width))
    return "\n".join(lines)


def _fmt_text(txt: str, x: float, y: float, layer: str, size: float = 1.0, rot: float = 0.0) -> str:
    at = f"{x:.4g} {y:.4g} {rot:g}" if rot else f"{x:.4g} {y:.4g}"
    return (
        f'\t(fp_text user "{txt}"\n'
        f'\t\t(at {at})\n'
        f'\t\t(layer "{layer}")\n'
        f'\t\t(effects (font (size {size:g} {size:g}) (thickness {max(0.15, size*0.15):.2g})))\n'
        f'\t)'
    )


def _fmt_tht_pad(num: str, x: float, y: float, shape: str = "circle", size: float = 1.7, drill: float = 1.0) -> str:
    extra = "\n\t\t(roundrect_rratio 0.25)" if shape == "roundrect" else ""
    return (
        f'\t(pad "{num}" thru_hole {shape}\n'
        f'\t\t(at {x:.4g} {y:.4g})\n'
        f'\t\t(size {size:g} {size:g})\n'
        f'\t\t(drill {drill:g})\n'
        f'\t\t(layers "*.Cu" "*.Mask"){extra}\n'
        f'\t)'
    )


def _fmt_npth(x: float, y: float, drill: float) -> str:
    return (
        f'\t(pad "" np_thru_hole circle\n'
        f'\t\t(at {x:.4g} {y:.4g})\n'
        f'\t\t(size {drill:g} {drill:g})\n'
        f'\t\t(drill {drill:g})\n'
        f'\t\t(layers "*.Cu" "*.Mask")\n'
        f'\t)'
    )


def _wrap_footprint(
    name: str,
    descr: str,
    tags: str,
    ref_y: float,
    val_y: float,
    body_items: list[str],
    model_rel: str,
) -> str:
    body = "\n".join(body_items)
    return f"""(footprint "{name}"
\t(version 20241229)
\t(generator "kicad_3d_model_generator")
\t(generator_version "1.0")
\t(layer "F.Cu")
\t(descr "{descr}")
\t(tags "{tags}")
\t(property "Reference" "U**"
\t\t(at 0 {ref_y:.4g})
\t\t(layer "F.SilkS")
\t\t(effects (font (size 1 1) (thickness 0.15)))
\t)
\t(property "Value" "{name}"
\t\t(at 0 {val_y:.4g})
\t\t(layer "F.Fab")
\t\t(effects (font (size 1 1) (thickness 0.15)))
\t)
\t(property "Datasheet" ""
\t\t(at 0 0)
\t\t(unlocked yes)
\t\t(layer "F.Fab")
\t\t(hide yes)
\t\t(effects (font (size 1.27 1.27) (thickness 0.15)))
\t)
\t(property "Description" "{descr}"
\t\t(at 0 0)
\t\t(unlocked yes)
\t\t(layer "F.Fab")
\t\t(hide yes)
\t\t(effects (font (size 1.27 1.27) (thickness 0.15)))
\t)
\t(attr through_hole)
{body}
\t(model "${{KIPRJMOD}}/{model_rel}"
\t\t(offset (xyz 0 0 0))
\t\t(scale (xyz 1 1 1))
\t\t(rotate (xyz 0 0 0))
\t)
)
"""


def make_weact_stm32h562() -> Path:
    items: list[str] = []
    # Official V10 board outline: 38.62 x 69.10 mm
    hw, hh = 38.62 / 2.0, 69.10 / 2.0
    items.append(_fmt_rect(-hw, -hh, hw, hh, "F.Fab", 0.10))
    # USB-C connector outline on bottom (+Y_fp) edge
    items.append(_fmt_rect(-4.5, hh - 6.0, 4.5, hh + 1.5, "F.Fab", 0.10))
    # MicroSD slot outline on top (-Y_fp) edge
    items.append(_fmt_rect(-9.0, -hh - 0.5, 5.5, -hh + 14.0, "F.Fab", 0.10))

    # Silkscreen outline (0.12 mm outside fab) + orientation text (clear of pads)
    items.append(_fmt_rect(-(hw + 0.12), -(hh + 0.12), hw + 0.12, hh + 0.12, "F.SilkS", 0.12))
    items.append(_fmt_text("MicroSD", -2.0, -hh + 3.2, "F.SilkS", 1.0))
    items.append(_fmt_text("USB-C", 3.2, hh - 3.2, "F.SilkS", 1.0))
    items.append(_fmt_text("L1", -12.6, -26.67, "F.SilkS", 0.9))
    items.append(_fmt_text("R1", 12.6, -26.67, "F.SilkS", 0.9))
    items.append(_fmt_text("S1", -0.2, 21.59, "F.SilkS", 0.9))

    # Courtyard (0.25 mm margin including USB-C bottom overhang)
    items.append(_fmt_rect(-(hw + 0.25), -(hh + 0.75), hw + 0.25, hh + 1.75, "F.CrtYd", 0.05))

    # Left 2x22 header: L1..L44 (odd inner X=-15.24, even outer X=-17.78, Y=-26.67..+26.67)
    for i in range(22):
        y = -26.67 + i * 2.54
        p_odd = f"L{2*i + 1}"
        p_even = f"L{2*i + 2}"
        items.append(_fmt_tht_pad(p_odd, -15.24, y, shape="roundrect" if i == 0 else "circle"))
        items.append(_fmt_tht_pad(p_even, -17.78, y, shape="circle"))

    # Right 2x22 header: R1..R44 (odd outer X=+17.78, even inner X=+15.24, Y=-26.67..+26.67)
    for i in range(22):
        y = -26.67 + i * 2.54
        p_odd = f"R{2*i + 1}"
        p_even = f"R{2*i + 2}"
        items.append(_fmt_tht_pad(p_odd, 17.78, y, shape="roundrect" if i == 0 else "circle"))
        items.append(_fmt_tht_pad(p_even, 15.24, y, shape="circle"))

    # 2x4 SWD / UART debug header: S1..S8 (exact coords from WeAct official STEP)
    swd_map = [
        ("S1", -2.54, 21.59, "roundrect"),
        ("S2", -2.54, 24.13, "circle"),
        ("S3", -5.08, 21.59, "circle"),
        ("S4", -5.08, 24.13, "circle"),
        ("S5", -7.62, 21.59, "circle"),
        ("S6", -7.62, 24.13, "circle"),
        ("S7", -10.16, 21.59, "circle"),
        ("S8", -10.16, 24.13, "circle"),
    ]
    for num, x, y, shp in swd_map:
        items.append(_fmt_tht_pad(num, x, y, shape=shp))

    # 4x M3 NPTH mounting holes at (+/-16.51, +/-31.75)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            items.append(_fmt_npth(sx * 16.51, sy * 31.75, 3.2))

    name = "WeAct_STM32H5xxVxT6_CoreBoard"
    out = FP_ROOT / f"{name}.pretty" / f"{name}.kicad_mod"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        _wrap_footprint(
            name=name,
            descr="WeAct Studio STM32H562VGT6 100-Pin CoreBoard V1.0 (38.62x69.10mm, 2x22+2x22+2x4 headers, 4xM3)",
            tags="WeAct STM32H562VGT6 CoreBoard 100Pin",
            ref_y=-(hh + 1.8),
            val_y=hh + 2.8,
            body_items=items,
            model_rel="3dmodels/WeAct_STM32H5xxVxT6_CoreBoard.step",
        ),
        encoding="utf-8",
    )
    return out


def make_gy601n1() -> Path:
    items: list[str] = []
    hw, hh = 17.8 / 2.0, 20.6 / 2.0
    items.append(_fmt_rect(-hw, -hh, hw, hh, "F.Fab", 0.10))
    items.append(_fmt_rect(-(hw + 0.12), -(hh + 0.12), hw + 0.12, hh + 0.12, "F.SilkS", 0.12))
    items.append(_fmt_rect(-(hw + 0.25), -(hh + 0.25), hw + 0.25, hh + 0.25, "F.CrtYd", 0.05))

    # Pin-1 chevron & clear silkscreen labels
    items.append(_fmt_text("1:VCC", -3.5, -8.89, "F.SilkS", 0.8))
    items.append(_fmt_text("9:V", 4.5, -4.4, "F.SilkS", 0.8))
    items.append(_fmt_text("GY-601N1", 0.0, 0.0, "F.SilkS", 0.9))

    # Left 1x8 header: 1..8 (VCC..INT2) at X=-7.62, Y=-8.89..+8.89
    for i in range(8):
        y = -8.89 + i * 2.54
        items.append(_fmt_tht_pad(str(i + 1), -7.62, y, shape="roundrect" if i == 0 else "circle"))

    # Right 1x6 header: 9..14 (V,G,R,T,I,P) at X=+7.62, Y=-6.35..+6.35 (600 mil breadboard spacing)
    for j in range(6):
        y = -6.35 + j * 2.54
        items.append(_fmt_tht_pad(str(9 + j), 7.62, y, shape="roundrect" if j == 0 else "circle"))

    # 2x M2.5 mounting holes (NPTH)
    items.append(_fmt_npth(4.10, -7.62, 2.5))
    items.append(_fmt_npth(4.10, 7.62, 2.5))

    name = "GY-601N1"
    out = FP_ROOT / f"{name}.pretty" / f"{name}.kicad_mod"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        _wrap_footprint(
            name=name,
            descr="GY-601N1 ICM-45686 6-Axis IMU Module (17.8x20.6mm, 1x8 + 1x6 @ 2.54mm, 15.24mm row spacing)",
            tags="GY-601N1 ICM-45686 IMU 6DOF breakout",
            ref_y=-(hh + 1.5),
            val_y=hh + 1.5,
            body_items=items,
            model_rel="3dmodels/GY-601N1.step",
        ),
        encoding="utf-8",
    )
    return out


def make_bmp388_cjmcu390() -> Path:
    items: list[str] = []
    # T-shaped outline in KiCad 2D coords (+Y down, peninsula UP at -Y_fp)
    hw = 18.7 / 2.0      # 9.35
    tw = 6.7 / 2.0       # 3.35
    y_top = -19.1 / 2.0  # -9.55 (peninsula tip)
    y_step = y_top + 5.0 # -4.55 (shoulder)
    y_bot = 19.1 / 2.0   # +9.55 (pin header edge)
    ch = 2.0

    poly = [
        (-hw, y_bot),
        (hw, y_bot),
        (hw, y_step + ch),
        (hw - ch, y_step),
        (tw, y_step),
        (tw, y_top),
        (-tw, y_top),
        (-tw, y_step),
        (-hw + ch, y_step),
        (-hw, y_step + ch),
    ]
    items.append(_fmt_poly(poly, "F.Fab", 0.10))
    # Sensor outline on peninsula
    items.append(_fmt_rect(-1.0, y_top + 1.3, 1.0, y_top + 3.3, "F.Fab", 0.10))

    # Silkscreen T-outline + orientation text
    items.append(_fmt_poly(poly, "F.SilkS", 0.12))
    items.append(_fmt_text("1:VCC", -6.0, 5.2, "F.SilkS", 0.8))
    items.append(_fmt_text("BMP388", -2.2, 0.8, "F.SilkS", 0.9))

    # Courtyard bounding full T-shape + 0.25 mm
    items.append(_fmt_rect(-(hw + 0.25), y_top - 0.25, hw + 0.25, y_bot + 0.25, "F.CrtYd", 0.05))

    # Bottom 1x7 header: 1..7 (VCC, GND, SCL, SDA, SDO, CSB, INT) at Y_fp = +8.00
    for i in range(7):
        x = -7.62 + i * 2.54
        items.append(_fmt_tht_pad(str(i + 1), x, 8.00, shape="roundrect" if i == 0 else "circle"))

    # 1x M3 mounting hole on right shoulder
    items.append(_fmt_npth(6.20, -1.60, 3.0))

    name = "BMP388_CJMCU-390"
    out = FP_ROOT / f"{name}.pretty" / f"{name}.kicad_mod"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        _wrap_footprint(
            name=name,
            descr="BMP388 / CJMCU-390 Barometric Pressure Sensor Module (18.7x19.1mm T-shape, 1x7 @ 2.54mm)",
            tags="BMP388 BMP390 CJMCU-390 barometer pressure sensor",
            ref_y=y_top - 1.5,
            val_y=y_bot + 1.5,
            body_items=items,
            model_rel="3dmodels/BMP388_CJMCU-390.step",
        ),
        encoding="utf-8",
    )
    return out


def write_fp_lib_table() -> Path:
    libs = [
        ("WeAct_STM32H5xxVxT6_CoreBoard", "WeAct Studio STM32H562VGT6 100-Pin CoreBoard"),
        ("GY-601N1", "GY-601N1 ICM-45686 6-Axis IMU breakout"),
        ("BMP388_CJMCU-390", "BMP388 / CJMCU-390 Barometer breakout"),
    ]
    rows = [
        f'  (lib (name "{name}")(type "KiCad")(uri "${{KIPRJMOD}}/footprints/{name}.pretty")(options "")(descr "{descr}"))'
        for name, descr in libs
    ]
    content = "(fp_lib_table\n  (version 7)\n" + "\n".join(rows) + "\n)\n"
    out = PROJECT_DIR / "fp-lib-table"
    out.write_text(content, encoding="utf-8")
    return out


def main() -> int:
    for fn in (make_weact_stm32h562, make_gy601n1, make_bmp388_cjmcu390):
        p = fn()
        print(f"Wrote footprint: {p}")
    tbl = write_fp_lib_table()
    print(f"Wrote library table: {tbl}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
