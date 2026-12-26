#!/usr/bin/env python3
"""
MachCanhBang Fixed-Wing Flight Controller — Step S1 (Setup) + S2 (Placement v2)
Compact 86.0 x 80.0 mm 4-layer carrier board with U1 (GY-601N1 IMU) and U3 (BMP388)
nested inside the 27.94 mm cavity beneath U2 (WeAct STM32H562 on 8.5 mm female headers).
"""

import argparse
import json
import math
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
import pcbnew

REPO_DIR = "/home/jangcena/h562-template"
PROJ_DIR = os.path.join(REPO_DIR, "kicad")
PROJ_NAME = "MachCanhBang"
ROOT_UUID = "ad77d02e-89a0-41ac-ba73-f28e63bcf61c"

CFG_DIR = "/tmp/kicad-cfg"

# Board geometry: 86.0 x 80.0 mm, rounded corners R = 3.0 mm
OX, OY = 105.0, 65.0
BW, BH = 86.0, 80.0
CORNER_R = 3.0


def mm(x, y):
    return pcbnew.VECTOR2I(pcbnew.FromMM(OX + x), pcbnew.FromMM(OY + y))


def ensure_kicad_env():
    cfg10 = os.path.join(CFG_DIR, "kicad", "10.0")
    os.makedirs(cfg10, exist_ok=True)
    for tbl in ("sym-lib-table", "fp-lib-table"):
        src = f"/usr/share/kicad/template/{tbl}"
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(cfg10, tbl))
    env = os.environ.copy()
    env["XDG_CONFIG_HOME"] = CFG_DIR
    return env


def write_kicad_pro(pro_path):
    """Create a clean KiCad 10 .kicad_pro with 4-layer net classes and matching root UUID."""
    template_pro = "/usr/share/kicad/demos/interf_u/interf_u.kicad_pro"
    with open(template_pro, "r", encoding="utf-8") as f:
        pro = json.load(f)

    pro["meta"]["filename"] = f"{PROJ_NAME}.kicad_pro"
    pro["sheets"] = [[ROOT_UUID, "Root"]]
    pro["schematic"] = pro.get("schematic", {})
    pro["schematic"]["top_level_sheets"] = [{"filename": f"{PROJ_NAME}.kicad_sch", "uuid": ROOT_UUID}]

    ds = pro["board"]["design_settings"]
    ds["drc_exclusions"] = []
    ds["defaults"]["board_outline_line_width"] = 0.1
    ds["defaults"]["copper_line_width"] = 0.2
    ds["defaults"]["courtyard_line_width"] = 0.05
    ds["defaults"]["silk_line_width"] = 0.15
    ds["defaults"]["silk_text_size_h"] = 1.0
    ds["defaults"]["silk_text_size_v"] = 1.0
    ds["defaults"]["silk_text_thickness"] = 0.15
    ds["defaults"]["silk_text_upright"] = True
    ds["defaults"]["zones"]["min_clearance"] = 0.25

    rules = ds.setdefault("rules", {})
    rules["min_clearance"] = 0.15
    rules["min_track_width"] = 0.15
    rules["min_via_diameter"] = 0.45
    rules["min_via_annular_width"] = 0.15
    rules["min_through_hole_diameter"] = 0.30
    rules["min_hole_clearance"] = 0.25
    rules["min_hole_to_hole"] = 0.25
    rules["min_copper_edge_clearance"] = 0.30
    rules["min_silk_clearance"] = 0.15
    rules["min_text_height"] = 1.0
    rules["min_text_thickness"] = 0.15
    rules["solder_mask_clearance"] = 0.05
    rules["solder_mask_min_width"] = 0.10

    pro["net_settings"] = {
        "classes": [
            {
                "bus_width": 12,
                "clearance": 0.2,
                "diff_pair_gap": 0.25,
                "diff_pair_via_gap": 0.25,
                "diff_pair_width": 0.2,
                "line_style": 0,
                "microvia_diameter": 0.3,
                "microvia_drill": 0.1,
                "name": "Default",
                "pcb_color": "rgba(0, 0, 0, 0.000)",
                "priority": 2147483647,
                "schematic_color": "rgba(0, 0, 0, 0.000)",
                "track_width": 0.2,
                "via_diameter": 0.5,
                "via_drill": 0.3,
                "wire_width": 6,
            },
            {
                "bus_width": 12,
                "clearance": 0.25,
                "diff_pair_gap": 0.25,
                "diff_pair_via_gap": 0.25,
                "diff_pair_width": 0.2,
                "line_style": 0,
                "microvia_diameter": 0.3,
                "microvia_drill": 0.1,
                "name": "Power",
                "pcb_color": "rgba(0, 0, 0, 0.000)",
                "priority": 1,
                "schematic_color": "rgba(0, 0, 0, 0.000)",
                "track_width": 0.5,
                "via_diameter": 0.6,
                "via_drill": 0.3,
                "wire_width": 6,
            },
        ],
        "meta": {"version": 4},
        "net_colors": None,
        "netclass_assignments": {
            "/+5V": ["Power"],
            "/+3V3": ["Power"],
            "/VIN_5V": ["Power"],
            "/VIN_F": ["Power"],
            "/GND": ["Power"],
        },
        "netclass_patterns": [],
    }

    with open(pro_path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(pro, f, indent=2)
        f.write("\n")
    print("Wrote", pro_path)


def build_footprint_dir_map():
    fp_base = os.path.join(PROJ_DIR, "footprints")
    if not os.path.isdir(fp_base):
        fp_base = os.path.join(REPO_DIR, "footprints")
    fp_dirs = {
        "WeAct_STM32H5xxVxT6_CoreBoard": os.path.join(fp_base, "WeAct_STM32H5xxVxT6_CoreBoard.pretty"),
        "GY-601N1": os.path.join(fp_base, "GY-601N1.pretty"),
        "BMP388_CJMCU-390": os.path.join(fp_base, "BMP388_CJMCU-390.pretty"),
    }
    sys_fp = "/usr/share/kicad/footprints"
    for d in os.listdir(sys_fp):
        if d.endswith(".pretty"):
            fp_dirs[d[:-7]] = os.path.join(sys_fp, d)
    return fp_dirs


def add_rounded_rect_outline(board, w, h, r):
    def seg(x1, y1, x2, y2):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(pcbnew.FromMM(0.1))
        s.SetStart(mm(x1, y1))
        s.SetEnd(mm(x2, y2))
        board.Add(s)

    def arc(cx, cy, a1_deg, a2_deg):
        a1 = math.radians(a1_deg)
        a2 = math.radians(a2_deg)
        am = 0.5 * (a1 + a2)
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_ARC)
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(pcbnew.FromMM(0.1))
        s.SetArcGeometry(
            mm(cx + r * math.cos(a1), cy + r * math.sin(a1)),
            mm(cx + r * math.cos(am), cy + r * math.sin(am)),
            mm(cx + r * math.cos(a2), cy + r * math.sin(a2)),
        )
        board.Add(s)

    seg(r, 0, w - r, 0)
    seg(w, r, w, h - r)
    seg(w - r, h, r, h)
    seg(0, h - r, 0, r)
    arc(w - r, r, -90, 0)
    arc(w - r, h - r, 0, 90)
    arc(r, h - r, 90, 180)
    arc(r, r, 180, 270)


# ==============================================================================
# PLACEMENT TABLE v2 (board-local mm: X in [0..86], Y in [0..80], rot deg CCW)
# Nose / Forward = TOP (-Y), Tail / USB-C + SWD = BOTTOM (+Y)
# U1 (IMU) & U3 (Baro) nested inside the 27.94 mm cavity beneath socketed U2!
# ==============================================================================
PLACEMENT = {
    # --- Corner M3 Mounting Holes (77.0 x 71.0 mm pitch, 4.5 mm from edges) ---
    "H1": (4.5, 4.5, 0),
    "H2": (81.5, 4.5, 0),
    "H3": (4.5, 75.5, 0),
    "H4": (81.5, 75.5, 0),

    # --- MCU Core Board (Center, mounted on 8.5 mm female 2x22 sockets) ---
    "U2": (41.5, 39.5, 0),      # Courtyard X: 21.94..61.06; inner cavity X: 27.53..55.47

    # --- NESTED UNDER U2: IMU (GY-601N1, 5.0 mm tall) centered on aircraft X-axis ---
    "U1": (41.5, 22.5, 0),      # Pins 1..8 at X=33.88 face LEFT directly to U2.L11..L16 SPI1
    "C1": (30.6, 14.5, 90),     # 100n decoupling 3.3 mm from U1.1 VCC & U1.2 GND

    # --- NESTED UNDER U2: Barometer (BMP388, 5.05 mm tall) sheltered under MCU ---
    "U3": (41.5, 46.5, 90),     # 1x7 header at X=49.5 faces RIGHT toward U2 right header (I2C1)
    "C2": (52.8, 53.5, 90),     # 100n decoupling 3.3 mm from U3.1 VCC & U3.2 GND
    "R1": (52.8, 44.0, 90),     # 0R BARO_SDO -> GND right next to U3.5 SDO

    # --- LEFT WING (X: 0..21.9): Battery ADC (top-left) + Single-Column Comms Edge ---
    "J2": (13.0, 6.0, 0),       # BATT_SENSE JST-XH 3p (clear of H1 and U2)
    "R2": (17.5, 13.0, 0),      # 10k VBAT top
    "R3": (17.5, 15.5, 0),      # 1k VBAT bot
    "C5": (17.5, 18.0, 0),      # 100n BAT_V_ADC filter
    "R4": (17.5, 20.5, 0),      # 1k CURR_IN series
    "C6": (17.5, 23.0, 0),      # 100n BAT_I_ADC filter

    # Single crisp left-edge column of all 5 JST-GH comms connectors (clear of H1 & H3)
    "J7": (6.5, 16.5, 90),      # RC_RX (UART4, JST-GH 4p)
    "J9": (6.5, 28.0, 90),      # AUX_UART (UART7, JST-GH 4p)
    "J5": (6.5, 41.0, 90),      # GPS_COMPASS (USART2 + I2C4, Pixhawk/MGA01 6p JST-GH)
    "J6": (6.5, 54.0, 90),      # TELEM (USART3, JST-GH 4p)
    "J8": (6.5, 65.5, 90),      # AIRSPEED_I2C (I2C4, JST-GH 4p; 1.7 mm clear of H3!)
    "R16": (17.5, 64.5, 0),     # 2.2k I2C4_SCL pull-up (between J5/J8 and U2.L39)
    "R17": (17.5, 67.0, 0),     # 2.2k I2C4_SDA pull-up

    # --- RIGHT WING (X: 61.1..86.0): LEDs, I2C1 pull-ups, Buzzer, Servos/ESC, Power ---
    # Status LED bank (top-right, uniform polarity: K up / A down)
    "D4": (63.5, 4.5, 270),     # +5V power LED
    "D5": (65.9, 4.5, 270),     # +3V3 power LED
    "D6": (68.3, 4.5, 270),     # LED1 (PB4)
    "D7": (70.7, 4.5, 270),     # LED2 (PB5)
    "D8": (73.1, 4.5, 270),     # LED3 (PD7)
    "D3": (75.5, 4.5, 270),     # LED4 (PB3)
    "R19": (63.5, 9.0, 90),     # 1k for D4 (+5V)
    "R21": (65.9, 9.0, 90),     # 1k for D5 (+3V3)
    "R24": (68.3, 9.0, 90),     # 1k for D6 (LED1)
    "R23": (70.7, 9.0, 90),     # 1k for D7 (LED2)
    "R22": (73.1, 9.0, 90),     # 1k for D8 (LED3)
    "R18": (75.5, 9.0, 90),     # 1k for D3 (LED4)

    # I2C1 pull-ups right beside U2.R13/R14 (PB6/PB7 at Y=28.07)
    "R14": (65.5, 27.0, 0),     # 2.2k I2C1_SCL pull-up
    "R15": (65.5, 29.5, 0),     # 2.2k I2C1_SDA pull-up

    # Buzzer driver (upper-mid right, clear of LEDs & power)
    "J11": (64.5, 16.5, 0),     # BUZZER (1x2 2.54mm)
    "Q1": (69.5, 18.0, 0),      # 2N7002 low-side switch
    "R20": (69.5, 22.0, 0),     # 10k gate pull-down

    # Servo PDB & ESC Output Bank along Right Edge
    "J3": (81.5, 16.0, 0),      # TO_SERVO_PDB (1x8 2.54mm; pin1=16.0 -> pin8=33.78)
    "R5": (75.5, 16.0, 0),      # 100R S1
    "R6": (75.5, 18.54, 0),     # 100R S2
    "R7": (75.5, 21.08, 0),     # 100R S3
    "R8": (75.5, 23.62, 0),     # 100R S4
    "R9": (75.5, 26.16, 0),     # 100R S5 (AUX1)
    "R10": (75.5, 28.70, 0),    # 100R S6 (AUX2)
    "R12": (75.5, 31.24, 180),  # 20k VX_SENSE top (180 deg so pad1 faces J3.7 directly!)
    "R13": (75.5, 33.78, 0),    # 10k VX_SENSE bot
    "C7": (75.46, 36.32, 0),    # 100n VSERVO_ADC filter (aligned X=74.68 with R12.2/R13.1)
    "J4": (81.5, 42.5, 0),      # ESC (1x3 2.54mm; pin1=42.5 -> pin3=47.58)
    "R11": (75.5, 42.5, 0),     # 100R ESC_OUT

    # Bottom-Right: Power Input Protection Chain (J1 -> F1 -> D2 -> D1 -> C3/C4)
    "J1": (68.0, 71.5, 0),      # BUCK_5V_IN JST-XH 2p (shroud fully inside bottom edge)
    "F1": (69.0, 64.5, 0),      # 1.5A Polyfuse 1812 (first after J1!)
    "D2": (69.0, 59.0, 0),      # SMAJ5.0A TVS SMA (K=VIN_F left, A=GND right)
    "D1": (69.0, 53.5, 0),      # SS34 Schottky SMA (K=+5V left, A=VIN_F right)
    "C3": (68.0, 46.0, 0),      # 100u/16V bulk (+ left, - right — uniform polarity!)
    "C4": (63.5, 53.5, 90),     # 100n +5V decoupling right next to D1 & U2.R41/R42
}


def build_board(work_dir, hide_u2_3d=False, out_name=None):
    env = ensure_kicad_env()
    os.makedirs(work_dir, exist_ok=True)
    sch_src = os.path.join(PROJ_DIR, f"{PROJ_NAME}.kicad_sch")
    sch_copy = os.path.join(work_dir, f"{PROJ_NAME}.kicad_sch")
    if os.path.abspath(sch_src) != os.path.abspath(sch_copy):
        shutil.copy2(sch_src, sch_copy)

    netlist_xml = os.path.join(work_dir, "netlist.xml")
    subprocess.run(
        ["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml", "-o", netlist_xml, sch_copy],
        env=env, check=True
    )

    pro_path = os.path.join(work_dir, f"{PROJ_NAME}.kicad_pro")
    out_path = os.path.join(work_dir, out_name or f"{PROJ_NAME}.kicad_pcb")
    if out_name is None:
        write_kicad_pro(pro_path)

    board = pcbnew.NewBoard(out_path)
    board.SetCopperLayerCount(4)
    board.SetLayerName(pcbnew.F_Cu, "F.Cu")
    board.SetLayerName(pcbnew.In1_Cu, "In1.Cu")
    board.SetLayerName(pcbnew.In2_Cu, "In2.Cu")
    board.SetLayerName(pcbnew.B_Cu, "B.Cu")

    tb = board.GetTitleBlock()
    tb.SetTitle("MachCanhBang - Fixed-Wing Autopilot Carrier Board")
    tb.SetRevision("REV A")
    tb.SetDate("2026-12-26")
    tb.SetComment(0, "4-Layer JLCPCB (Sig+Pwr / GND / GND / Sig+Pwr), 86x80mm")
    tb.SetComment(1, "MCU: WeAct STM32H562 (8.5mm sockets) | IMU+Baro nested under MCU")

    add_rounded_rect_outline(board, BW, BH, CORNER_R)

    tree = ET.parse(netlist_xml)
    root = tree.getroot()

    net_objs = {}
    for net_el in root.findall("./nets/net"):
        nname = net_el.attrib["name"]
        ni = pcbnew.NETINFO_ITEM(board, nname)
        board.Add(ni)
        net_objs[nname] = ni

    pad_net_map = {}
    for net_el in root.findall("./nets/net"):
        nname = net_el.attrib["name"]
        for nd in net_el.findall("node"):
            pad_net_map[(nd.attrib["ref"], nd.attrib["pin"])] = nname

    fp_dirs = build_footprint_dir_map()
    io = pcbnew.PCB_IO_KICAD_SEXPR()

    comps = root.findall("./components/comp")
    assert len(comps) == len(PLACEMENT), f"Netlist has {len(comps)} comps, PLACEMENT has {len(PLACEMENT)}"

    for comp in comps:
        ref = comp.attrib["ref"]
        val = comp.findtext("value") or ""
        fp_id = comp.findtext("footprint") or ""
        tstamp = comp.findtext("tstamp") or ""
        lib, fp_name = fp_id.split(":", 1)

        fp = io.FootprintLoad(fp_dirs[lib], fp_name)
        fp.SetFPID(pcbnew.LIB_ID(lib, fp_name))
        fp.SetReference(ref)
        fp.SetValue(val)
        if tstamp:
            fp.SetPath(pcbnew.KIID_PATH(f"/{ROOT_UUID}/{tstamp}"))

        if hide_u2_3d and ref == "U2":
            fp.Models().clear()
        elif ref == "U2":
            # U2 mounts on 8.5 mm female 2x22 sockets above U1 (5.00 mm) and U3 (5.05 mm)
            for m in fp.Models():
                m.m_Offset.z = 8.5

        bx, by, rot = PLACEMENT[ref]
        fp.SetPosition(mm(bx, by))
        fp.SetOrientationDegrees(rot)

        ref_txt = fp.Reference()
        ref_txt.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(1.0), pcbnew.FromMM(1.0)))
        ref_txt.SetTextThickness(pcbnew.FromMM(0.15))
        ref_txt.SetKeepUpright(True)
        ref_txt.SetVisible(True)

        if ref in ("R5", "R6", "R7", "R8", "R9", "R10", "R12", "R13", "C7", "R11"):
            ref_txt.SetPosition(mm(bx - 3.6, by))
        elif ref in ("R2", "R3", "C5", "R4", "C6", "R16", "R17"):
            ref_txt.SetPosition(mm(bx - 3.3, by))
        elif ref in ("D4", "D5", "D6", "D7", "D8", "D3"):
            ref_txt.SetPosition(mm(bx, by - 2.3))
            ref_txt.SetTextAngleDegrees(90)
        elif ref in ("R19", "R21", "R24", "R23", "R22", "R18"):
            ref_txt.SetPosition(mm(bx, by + 2.6))
            ref_txt.SetTextAngleDegrees(90)
        elif ref in ("R14", "R15"):
            ref_txt.SetPosition(mm(bx - 3.0, by))
        elif ref in ("C1", "C2", "R1"):
            ref_txt.SetPosition(mm(bx, by - 2.3))
        elif ref == "C4":
            ref_txt.SetPosition(mm(bx, by - 2.3))
        elif ref == "U2":
            ref_txt.SetPosition(mm(bx + 15.0, by - 36.2))
        elif ref == "U1":
            ref_txt.SetPosition(mm(bx, by - 11.4))
        elif ref == "U3":
            ref_txt.SetPosition(mm(bx, by - 10.6))
        elif ref in ("J7", "J9", "J5", "J6", "J8"):
            dy = -6.8 if ref == "J5" else -5.5
            ref_txt.SetPosition(mm(bx, by + dy))
        elif ref == "J2":
            ref_txt.SetPosition(mm(bx + 2.5, by - 3.8))
        elif ref == "J1":
            ref_txt.SetPosition(mm(bx + 6.5, by))
        elif ref == "H1":
            ref_txt.SetPosition(mm(bx + 4.5, by))
        elif ref == "H2":
            ref_txt.SetPosition(mm(bx - 4.5, by))
        elif ref == "H3":
            ref_txt.SetPosition(mm(bx + 4.5, by))
        elif ref == "H4":
            ref_txt.SetPosition(mm(bx - 4.5, by))

        val_txt = fp.Value()
        val_txt.SetLayer(pcbnew.F_Fab)
        val_txt.SetVisible(False)

        desc = comp.findtext("description") or ""
        dsh = comp.findtext("datasheet") or ""
        if desc and fp.HasField("Description"):
            fp.SetField("Description", desc)
            fld = fp.GetField("Description")
            fld.SetLayer(pcbnew.F_Fab)
            fld.SetVisible(False)
        if dsh and fp.HasField("Datasheet"):
            fp.SetField("Datasheet", dsh)
            fld = fp.GetField("Datasheet")
            fld.SetLayer(pcbnew.F_Fab)
            fld.SetVisible(False)

        for pad in fp.Pads():
            pnum = pad.GetNumber()
            if (ref, pnum) in pad_net_map:
                pad.SetNet(net_objs[pad_net_map[(ref, pnum)]])

        board.Add(fp)

    def add_silk_text(text, bx, by, size_mm=1.0, thickness_mm=0.15, layer=pcbnew.F_SilkS):
        t = pcbnew.PCB_TEXT(board)
        t.SetText(text)
        t.SetPosition(mm(bx, by))
        t.SetLayer(layer)
        t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size_mm), pcbnew.FromMM(size_mm)))
        t.SetTextThickness(pcbnew.FromMM(thickness_mm))
        t.SetKeepUpright(True)
        board.Add(t)

    add_silk_text("MachCanhBang FC REV A  2026-12-26", 42.5, 2.2, 1.0, 0.15)
    add_silk_text("FWD ^", 24.5, 2.2, 1.0, 0.16)
    add_silk_text("BATT", 14.5, 10.6, 1.0, 0.15)
    add_silk_text("RC_RX", 11.8, 16.5, 1.0, 0.15)
    add_silk_text("AUX", 11.8, 28.0, 1.0, 0.15)
    add_silk_text("GPS/MAG", 13.0, 41.0, 1.0, 0.15)
    add_silk_text("TELEM", 12.4, 54.0, 1.0, 0.15)
    add_silk_text("AIRSPD", 12.2, 65.5, 1.0, 0.15)
    add_silk_text("5V IN", 63.0, 71.5, 1.0, 0.15)
    add_silk_text("BUZ", 64.5, 12.8, 1.0, 0.15)

    pcbnew.SaveBoard(out_path, board)
    print(f"Saved 4-layer board ({BW}x{BH} mm, {len(comps)} footprints) -> {out_path}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--work-dir", default="/tmp/fc-work", help="Output/working directory (safe when KiCad is open)")
    args = ap.parse_args()
    build_board(args.work_dir)
    build_board(args.work_dir, hide_u2_3d=True, out_name="MachCanhBang_cutaway.kicad_pcb")
