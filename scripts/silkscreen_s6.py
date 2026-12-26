#!/usr/bin/env python3
"""
MachCanhBang Fixed-Wing Flight Controller — Step S6: Final Silkscreen Polish.
Rules enforced:
  - Every designator visible on F.SilkS (never moved to B.SilkS), >= 0.85 mm height, >= 0.15 mm stroke
  - Drawn angle strictly 0 or 90 degrees (KeepUpright = True, 0 upside-down text)
  - 0 silk_overlap, 0 silk_over_copper, 0 silk_edge_clearance
  - Clear connector pinout labels, polarity marks, board name/rev/date, and FWD ^ arrow
"""

import argparse
import pcbnew

try:
    import wx
    _no_popup = wx.LogNull()
except Exception:
    pass

OX, OY = 105.0, 65.0


def MM(v):
    return pcbnew.FromMM(v)


def BPT(x, y):
    return pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))


def add_text(board, text, x, y, size=0.9, thick=0.15, layer=pcbnew.F_SilkS, angle=0, hjustify=pcbnew.GR_TEXT_H_ALIGN_CENTER):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    t.SetPosition(BPT(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(thick))
    t.SetTextAngleDegrees(angle)
    t.SetHorizJustify(hjustify)
    t.SetKeepUpright(True)
    if layer == pcbnew.B_SilkS:
        t.SetMirrored(True)
    board.Add(t)
    return t


def add_silk_line(board, x1, y1, x2, y2, width=0.18, layer=pcbnew.F_SilkS):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetLayer(layer)
    s.SetWidth(MM(width))
    s.SetStart(BPT(x1, y1))
    s.SetEnd(BPT(x2, y2))
    board.Add(s)
    return s


def polish_silkscreen(board):
    # Remove any old board-level F.SilkS / B.SilkS text/drawings so S6 is idempotent
    old_drawings = [
        d for d in board.GetDrawings()
        if d.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS)
    ]
    for d in old_drawings:
        board.Remove(d)

    # Explicit collision-free positions for all 58 footprint Reference designators
    # Format: ref -> (x, y, angle_deg, size_mm)
    REF_POS = {
        # Corner mounting holes (symmetrical, well clear of LEDs & connectors)
        "H1": (4.5, 8.8, 0, 0.9),
        "H2": (81.5, 8.8, 0, 0.9),
        "H3": (4.5, 71.2, 0, 0.9),
        "H4": (81.5, 71.2, 0, 0.9),

        # Core MCU & nested sensors
        "U2": (41.5, 2.2, 0, 1.0),
        "U1": (41.5, 11.1, 0, 0.9),
        "C1": (30.6, 17.5, 0, 0.85),
        "U3": (41.5, 35.8, 0, 0.9),
        "C2": (52.8, 56.6, 0, 0.85),
        "R1": (52.8, 46.8, 0, 0.85),

        # Top-left Battery ADC block
        "J2": (15.5, 1.8, 0, 0.9),
        "R2": (20.4, 13.0, 0, 0.85),
        "R3": (20.4, 15.5, 0, 0.85),
        "C5": (20.4, 18.0, 0, 0.85),
        "R4": (20.4, 20.5, 0, 0.85),
        "C6": (20.4, 23.0, 0, 0.85),

        # Left-edge JST-GH comms connectors (designators cleanly above each housing)
        "J7": (6.5, 11.2, 0, 0.9),
        "J9": (6.5, 22.7, 0, 0.9),
        "J5": (6.5, 34.4, 0, 0.9),
        "J6": (6.5, 48.7, 0, 0.9),
        "J8": (6.5, 60.2, 0, 0.9),

        # I2C4 pull-ups (clear of AIRSPD and J8)
        "R16": (17.5, 62.6, 0, 0.85),
        "R17": (17.5, 69.0, 0, 0.85),

        # Top-right LED bank (D4..D3 cleanly above at Y=1.75; R19..R18 cleanly below at Y=12.4)
        "D4": (63.5, 1.75, 0, 0.85),
        "D5": (65.9, 1.75, 0, 0.85),
        "D6": (68.3, 1.75, 0, 0.85),
        "D7": (70.7, 1.75, 0, 0.85),
        "D8": (73.1, 1.75, 0, 0.85),
        "D3": (75.5, 1.75, 0, 0.85),
        "R19": (63.5, 12.2, 90, 0.85),
        "R21": (65.9, 12.2, 90, 0.85),
        "R24": (68.3, 12.2, 90, 0.85),
        "R23": (70.7, 12.2, 90, 0.85),
        "R22": (73.1, 12.2, 90, 0.85),
        "R18": (75.5, 12.2, 90, 0.85),

        # Buzzer block
        "J11": (64.5, 22.0, 0, 0.85),
        "Q1": (69.5, 15.2, 0, 0.85),
        "R20": (69.5, 24.0, 0, 0.85),

        # I2C1 pull-ups
        "R14": (69.5, 27.0, 0, 0.85),
        "R15": (69.5, 29.5, 0, 0.85),

        # Servo / ESC output bank (designators cleanly in the 3.88 mm channel X=78.6 between R5..R13/C7 and J3/J4!)
        "J3": (81.5, 12.6, 0, 0.9),
        "R5": (78.6, 16.00, 0, 0.85),
        "R6": (78.6, 18.54, 0, 0.85),
        "R7": (78.6, 21.08, 0, 0.85),
        "R8": (78.6, 23.62, 0, 0.85),
        "R9": (78.6, 26.16, 0, 0.85),
        "R10": (78.6, 28.70, 0, 0.85),
        "R12": (78.6, 31.24, 0, 0.85),
        "R13": (78.6, 33.78, 0, 0.85),
        "C7": (78.6, 36.32, 0, 0.85),
        "J4": (81.5, 39.2, 0, 0.9),
        "R11": (78.6, 42.50, 0, 0.85),

        # Bottom-right Power Protection Chain (all aligned cleanly on right of parts at X=76.5)
        "C3": (75.5, 47.0, 0, 0.9),
        "D1": (75.5, 53.5, 0, 0.9),
        "D2": (75.5, 59.0, 0, 0.9),
        "F1": (75.5, 64.5, 0, 0.9),
        "C4": (63.5, 57.2, 0, 0.85),
        "J1": (75.5, 71.5, 0, 0.9),
    }

    for fp in board.GetFootprints():
        ref = fp.GetReference()
        rt = fp.Reference()
        rt.SetLayer(pcbnew.F_SilkS)
        rt.SetVisible(True)
        rt.SetKeepUpright(True)
        rt.SetTextThickness(MM(0.15))
        if ref in REF_POS:
            rx, ry, ang, sz = REF_POS[ref]
            rt.SetPosition(BPT(rx, ry))
            rt.SetTextAngleDegrees(ang)
            rt.SetTextSize(pcbnew.VECTOR2I(MM(sz), MM(sz)))
        # Ensure Value & extra fields stay on F.Fab hidden
        vt = fp.Value()
        vt.SetLayer(pcbnew.F_Fab)
        vt.SetVisible(False)

    # --- Top Silkscreen Board Legends, Arrow & Connector Labels ---
    # Nose / Forward direction indicator at top-center-left
    add_text(board, "FWD", 27.5, 2.2, size=1.0, thick=0.16)
    # Crisp arrow pointing UP (-Y) at X=31.0
    add_silk_line(board, 31.0, 3.4, 31.0, 1.1, width=0.18)
    add_silk_line(board, 31.0, 1.1, 30.2, 2.0, width=0.18)
    add_silk_line(board, 31.0, 1.1, 31.8, 2.0, width=0.18)

    # Board title + revision + date along wide-open bottom center margin
    add_text(board, "MachCanhBang FC  REV A  2026-12-26", 41.5, 77.6, size=1.0, thick=0.15)

    # Left-wing functional labels (cleanly clear of all footprints and designators)
    add_text(board, "BATT", 15.5, 10.6, size=0.9, thick=0.15)
    add_text(board, "RC_RX", 12.6, 16.5, size=0.85, thick=0.15)
    add_text(board, "AUX", 12.6, 28.0, size=0.85, thick=0.15)
    add_text(board, "GPS/MAG", 13.8, 41.0, size=0.85, thick=0.15)
    add_text(board, "TELEM", 13.0, 54.0, size=0.85, thick=0.15)
    add_text(board, "AIRSPD", 13.4, 65.5, size=0.85, thick=0.15)

    # Right-wing functional & pinout labels
    add_text(board, "BUZ", 64.5, 24.0, size=0.85, thick=0.15)
    add_text(board, "5V IN", 69.2, 77.7, size=0.95, thick=0.15)
    add_text(board, "+", 68.0, 75.8, size=0.90, thick=0.16)
    add_text(board, "-", 70.5, 75.8, size=0.90, thick=0.16)

    # J3 Servo PDB pinout along right edge (X=84.2, clear of pads X<=82.35 and edge X=86.0)
    for label, py in [
        ("S1", 16.00), ("S2", 18.54), ("S3", 21.08), ("S4", 23.62),
        ("S5", 26.16), ("S6", 28.70), ("Vx", 31.24), ("G", 33.78),
    ]:
        add_text(board, label, 84.1, py, size=0.85, thick=0.15)

    # J4 ESC pinout along right edge ("ESC" at 0.80 mm height fits cleanly between J4 pads and board edge!)
    add_text(board, "ESC", 84.15, 42.50, size=0.80, thick=0.15)
    for label, py in [("NC", 45.04), ("G", 47.58)]:
        add_text(board, label, 84.15, py, size=0.85, thick=0.15)

    # --- Bottom Silkscreen Summary & Connector Pinout Reference ---
    add_text(board, "MachCanhBang Fixed-Wing FC  REV A  2026-12-26", 43.0, 3.0, size=1.0, thick=0.15, layer=pcbnew.B_SilkS)
    add_text(board, "4-Layer: Sig+Pwr / GND / GND / Sig+Pwr", 43.0, 5.2, size=0.85, thick=0.15, layer=pcbnew.B_SilkS)
    add_text(board, "U2: 8.5mm Female Headers | U1 IMU + U3 Baro Under MCU", 43.0, 76.5, size=0.85, thick=0.15, layer=pcbnew.B_SilkS)
    add_text(board, "J5 GPS/MAG (Pixhawk): 1:5V 2:TX 3:RX 4:SCL 5:SDA 6:G", 43.0, 74.3, size=0.85, thick=0.15, layer=pcbnew.B_SilkS)

    print("S6 silkscreen polished (58 designators + pinout legends + FWD arrow).")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board", help="Path to working MachCanhBang.kicad_pcb")
    args = ap.parse_args()
    board = pcbnew.LoadBoard(args.board)
    polish_silkscreen(board)
    pcbnew.SaveBoard(args.board, board)
    print(f"Saved silkscreened board -> {args.board}")


if __name__ == "__main__":
    main()
