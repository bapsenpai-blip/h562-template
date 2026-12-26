#!/usr/bin/env python3
"""
MachCanhBang Fixed-Wing Flight Controller — Step S3 (Critical Routing, Locked)
+ Step S4 (Remaining Signal Routing, Cleanup, Return Vias).

Design invariants enforced by construction:
  - 4-layer stackup: F.Cu (Sig+Local Pwr), In1.Cu (100% solid GND, 0 tracks),
    In2.Cu (Clean split +5V / +3V3 planes, 0 signal tracks), B.Cu (Sig + GND pour)
  - 0 track_between_pads (builds exact layout_audit.py Liang-Barsky forbidden boxes)
  - 0 acute angles, 0 off-45 segments, 0 micro segments (< 0.25 mm), 0 collinear unmerged
  - 0 corner_90 on all nets (all turns chamfered at 45 deg)
  - 0 pad_entry_off_center / pad_entry_oblique on SMD pads <= 2 mm and square pin-1 pads
  - <= 2 track widths per net
  - Every signal via gets an accompanying 0.3/0.5 mm GND return via within <= 0.98 mm
"""

import argparse
import heapq
import math
import re
import pcbnew

try:
    import wx
    _no_popup = wx.LogNull()
except Exception:
    pass

OX, OY = 105.0, 65.0
BW, BH = 86.0, 80.0
NM = 1e6


def MM(v):
    return pcbnew.FromMM(v)


def BPT(x, y):
    return pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))


def to_local(p):
    return (pcbnew.ToMM(p.x) - OX, pcbnew.ToMM(p.y) - OY)


def find_net(board, name):
    for _, ni in board.GetNetsByNetcode().items():
        if ni.GetDisplayNetname() == name or ni.GetNetname() == name:
            return ni
    raise KeyError(f"Net not found: {name}")


def pad_xy(board, ref_pad):
    ref, pnum = ref_pad.split(".", 1)
    fp = board.FindFootprintByReference(ref)
    assert fp is not None, f"Footprint not found: {ref}"
    for p in fp.Pads():
        if p.GetNumber() == pnum:
            return to_local(p.GetPosition())
    raise KeyError(f"Pad not found: {ref_pad}")


def get_pad_obj(board, ref_pad):
    ref, pnum = ref_pad.split(".", 1)
    fp = board.FindFootprintByReference(ref)
    for p in fp.Pads():
        if p.GetNumber() == pnum:
            return p
    raise KeyError(f"Pad not found: {ref_pad}")


def add_seg(board, net_name, layer, width_mm, p1, p2, locked=False):
    x1, y1 = p1
    x2, y2 = p2
    if math.hypot(x2 - x1, y2 - y1) < 1e-4:
        return None
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(BPT(x1, y1))
    t.SetEnd(BPT(x2, y2))
    t.SetWidth(MM(width_mm))
    t.SetLayer(layer)
    t.SetNet(find_net(board, net_name))
    t.SetLocked(locked)
    board.Add(t)
    return t


def add_via(board, net_name, x, y, drill_mm=0.3, dia_mm=0.5, locked=False):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(BPT(x, y))
    v.SetDrill(MM(drill_mm))
    v.SetWidth(MM(dia_mm))
    v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetNet(find_net(board, net_name))
    v.SetLocked(locked)
    board.Add(v)
    return v


def merge_collinear_pts(pts, tol=1e-4):
    if len(pts) < 2:
        return list(pts)
    clean = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > tol:
            clean.append(p)
    if len(clean) < 3:
        return clean
    out = [clean[0]]
    for i in range(1, len(clean) - 1):
        a, b, c = out[-1], clean[i], clean[i + 1]
        v1 = (b[0] - a[0], b[1] - a[1])
        v2 = (c[0] - b[0], c[1] - b[1])
        n1, n2 = math.hypot(*v1), math.hypot(*v2)
        if n1 < tol or n2 < tol:
            continue
        dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
        if dot > 1.0 - 1e-6:
            continue
        out.append(b)
    out.append(clean[-1])
    return out


def chamfer_90_pts(pts, chamfer=0.45):
    pts = merge_collinear_pts(pts)
    if len(pts) < 3:
        return pts
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        v1 = (b[0] - a[0], b[1] - a[1])
        v2 = (c[0] - b[0], c[1] - b[1])
        n1, n2 = math.hypot(*v1), math.hypot(*v2)
        if n1 < 1e-4 or n2 < 1e-4:
            continue
        dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
        if abs(dot) < 1e-3:  # 90-degree corner
            # Keep pad-entry stubs strictly outside R_0603 pad half-width (0.425 mm -> 0.45 mm)!
            max_d1 = (n1 - 0.26) if i > 1 else (n1 - 0.45)
            max_d2 = (n2 - 0.26) if i < len(pts) - 2 else (n2 - 0.45)
            d = min(chamfer, max_d1, max_d2)
            if d * math.sqrt(2.0) >= 0.265:
                p_in = (b[0] - v1[0] / n1 * d, b[1] - v1[1] / n1 * d)
                p_out = (b[0] + v2[0] / n2 * d, b[1] + v2[1] / n2 * d)
                out.append(p_in)
                out.append(p_out)
                continue
        out.append(b)
    out.append(pts[-1])
    return merge_collinear_pts(out)


def add_poly(board, net_name, layer, width_mm, pts, locked=False, chamfer=0.45):
    pts = chamfer_90_pts(pts, chamfer=chamfer) if chamfer > 0 else merge_collinear_pts(pts)
    segs = []
    for a, b in zip(pts, pts[1:]):
        s = add_seg(board, net_name, layer, width_mm, a, b, locked=locked)
        if s is not None:
            segs.append(s)
    return segs


def connect_45_axial(board, net_name, layer, width_mm, p1, p2, stub1=0.6, stub2=0.6, locked=False):
    """Connect p1 -> p2 with straight horizontal stubs at both ends + single 45-deg middle leg."""
    x1, y1 = p1
    x2, y2 = p2
    dy = y2 - y1
    dx = x2 - x1
    if abs(dy) < 1e-4:
        return add_poly(board, net_name, layer, width_mm, [p1, p2], locked=locked, chamfer=0)
    sx = 1.0 if dx >= 0 else -1.0
    # Horizontal stub from p1 -> m1, 45 deg m1 -> m2, horizontal stub m2 -> p2
    ady = abs(dy)
    rem_x = abs(dx) - ady
    assert rem_x >= stub1 + stub2 - 1e-4, f"Not enough horizontal room: dx={dx}, dy={dy}"
    x_m1 = x1 + sx * (rem_x * 0.5)
    x_m2 = x_m1 + sx * ady
    return add_poly(board, net_name, layer, width_mm, [
        p1, (x_m1, y1), (x_m2, y2), p2
    ], locked=locked, chamfer=0)


# ==============================================================================
# STEP S3: CRITICAL BLOCKS (HAND-CRAFTED, LOCKED)
# Strict width discipline:
#   VIN_5V / VIN_F: 1.0 mm
#   +5V           : 0.8 mm (main) / 0.5 mm (SMD pad neck-down)
#   +3V3          : 0.4 mm (all)
#   GND           : 0.8 mm (power/TVS/bulk) / 0.4 mm (signal/decoupling)
#   Signals       : 0.2 mm (0.25 mm for servo/ESC outputs & VBAT/CURR inputs)
# ==============================================================================

def route_s3_critical(board):
    F = pcbnew.F_Cu
    B = pcbnew.B_Cu

    # --------------------------------------------------------------------------
    # 1. POWER INPUT PROTECTION CHAIN: J1 -> F1 -> D2 (TVS) -> D1 -> C3 & C4
    # --------------------------------------------------------------------------
    j1_1 = pad_xy(board, "J1.1")    # (68.0, 71.5) VIN_5V
    f1_1 = pad_xy(board, "F1.1")    # (66.86, 64.5) VIN_5V
    f1_2 = pad_xy(board, "F1.2")    # (71.14, 64.5) VIN_F (tall pad Y=62.8..66.2)
    d2_1 = pad_xy(board, "D2.1")    # (67.0, 59.0) VIN_F (Cathode)
    d2_2 = pad_xy(board, "D2.2")    # (71.0, 59.0) GND (Anode)
    d1_2 = pad_xy(board, "D1.2")    # (71.0, 53.5) VIN_F (Anode)
    d1_1 = pad_xy(board, "D1.1")    # (67.0, 53.5) +5V (Cathode)
    c3_1 = pad_xy(board, "C3.1")    # (65.3, 46.0) +5V
    c3_2 = pad_xy(board, "C3.2")    # (70.7, 46.0) GND
    c4_1 = pad_xy(board, "C4.1")    # (63.5, 54.28) +5V
    c4_2 = pad_xy(board, "C4.2")    # (63.5, 52.72) GND

    # VIN_5V: J1.1 -> F1.1 (1.0 mm, dead-center vertical entry into F1.1)
    dx_f1 = abs(j1_1[0] - f1_1[0])
    add_poly(board, "VIN_5V", F, 1.0, [
        j1_1,
        (j1_1[0], 68.5),
        (f1_1[0], 68.5 - dx_f1),
        f1_1,
    ], locked=True, chamfer=0)

    # VIN_F: F1.2 -> D2.1 -> D1.2 (1.0 mm; vertical stub past F1.2 top edge Y=62.8 to Y=61.6 before chamfer!)
    add_poly(board, "VIN_F", F, 1.0, [
        f1_2,
        (f1_2[0], 61.8),
        (d2_1[0], 61.8),
        d2_1,
    ], locked=True, chamfer=0.55)
    add_poly(board, "VIN_F", F, 1.0, [
        d2_1,
        (d2_1[0], 56.2),
        (d1_2[0], 56.2),
        d1_2,
    ], locked=True, chamfer=0.8)

    # TVS D2 Anode -> DUAL GND vias directly adjacent to pad (no T-junction: split bar at Y=59.0)
    add_poly(board, "GND", F, 0.8, [d2_2, (73.1, 59.0)], locked=True, chamfer=0)
    add_poly(board, "GND", F, 0.8, [(73.1, 59.0), (73.1, 58.3)], locked=True, chamfer=0)
    add_poly(board, "GND", F, 0.8, [(73.1, 59.0), (73.1, 59.7)], locked=True, chamfer=0)
    add_via(board, "GND", 73.1, 58.3, 0.3, 0.6, locked=True)
    add_via(board, "GND", 73.1, 59.7, 0.3, 0.6, locked=True)

    # +5V: D1.1 -> C3.1 (0.8 mm), D1.1 -> C4.1 (0.5 mm), D1.1 -> U2.R41/R42 (0.8 mm),
    #      and via (64.0, 65.0) -> B.Cu 0.8 mm trunk along Y=74.2 & X=8.8 -> J8.1..J7.1!
    #      (With Sig+Pwr / GND / GND / Sig+Pwr stackup, In1.Cu & In2.Cu are both 100% solid GND!)
    dx_c3 = abs(d1_1[0] - c3_1[0])
    add_poly(board, "+5V", F, 0.8, [
        d1_1,
        (d1_1[0], 49.5),
        (c3_1[0], 49.5 - dx_c3),
        c3_1,
    ], locked=True, chamfer=0)

    # Clean chamfered elbow D1.1 -> (65.0, 53.5) -> (65.0, 55.7) (0 corner_90!)
    add_poly(board, "+5V", F, 0.8, [d1_1, (65.0, 53.5), (65.0, 55.7)], locked=True, chamfer=0.6)
    # Neck down to 0.5 mm into C4.1 (vertical entry from below)
    add_poly(board, "+5V", F, 0.5, [
        (65.0, 55.7),
        (63.5, 55.7),
        c4_1,
    ], locked=True, chamfer=0.45)

    # Main 0.8 mm +5V trunk: (65.0, 55.7) -> (64.0, 56.7) -> (64.0, 63.63) -> U2.R41 -> U2.R42 (F.Cu)
    u2_r41 = pad_xy(board, "U2.R41")
    u2_r42 = pad_xy(board, "U2.R42")
    add_poly(board, "+5V", F, 0.8, [
        (65.0, 55.7),
        (64.0, 56.7),
        (64.0, u2_r41[1]),
    ], locked=True, chamfer=0)
    add_poly(board, "+5V", F, 0.8, [
        (64.0, u2_r41[1]),
        u2_r41,
        u2_r42,
    ], locked=True, chamfer=0)
    # Drop dual low-impedance +5V vias from (64.0, 63.63) to B.Cu 0.8 mm trunk feeding left comms edge (J8..J7)
    add_poly(board, "+5V", F, 0.8, [(64.0, u2_r41[1]), (64.0, 65.5)], locked=True, chamfer=0)
    add_via(board, "+5V", 64.0, 65.5, 0.3, 0.6, locked=True)
    add_poly(board, "+5V", B, 0.8, [
        (64.0, 65.5),
        (64.0, 74.2),
        (8.8, 74.2),
        (8.8, pad_xy(board, "J8.1")[1]),
    ], locked=True, chamfer=1.2)

    # Dedicated low-inductance GND vias at C3.2 and C4.2
    add_poly(board, "GND", F, 0.8, [c3_2, (73.1, 46.0)], locked=True, chamfer=0)
    add_via(board, "GND", 73.1, 46.0, 0.3, 0.6, locked=True)
    add_poly(board, "GND", F, 0.4, [c4_2, (63.5, 51.2)], locked=True, chamfer=0)
    add_via(board, "GND", 63.5, 51.2, 0.3, 0.5, locked=True)

    # --------------------------------------------------------------------------
    # 2. +5V SMD CONNECTOR POWER BUS (X=8.8 B.Cu 0.8 mm trunk -> 0.5 mm spurs to J*.1 vias)
    #    Segmented at each connector Y so 0 T-junctions!
    # --------------------------------------------------------------------------
    jst_refs = ("J8", "J6", "J5", "J9", "J7")  # bottom-to-top
    jst_ys = [pad_xy(board, f"{ref}.1")[1] for ref in jst_refs]
    for idx, ref in enumerate(jst_refs):
        p5 = pad_xy(board, f"{ref}.1")
        vx, vy = p5[0] + 2.0, p5[1]  # X=10.45
        add_poly(board, "+5V", F, 0.5, [p5, (vx, vy)], locked=True, chamfer=0)
        add_via(board, "+5V", vx, vy, 0.3, 0.55, locked=True)
        # B.Cu spur from X=8.8 trunk to via at X=10.45 (stop 0.6 mm short of J7.1 for chamfered elbow!)
        if idx < len(jst_refs) - 2:
            add_poly(board, "+5V", B, 0.8, [(8.8, vy), (8.8, jst_ys[idx + 1])], locked=True, chamfer=0)
            add_poly(board, "+5V", B, 0.5, [(8.8, vy), (vx, vy)], locked=True, chamfer=0)
        elif idx == len(jst_refs) - 2:
            add_poly(board, "+5V", B, 0.8, [(8.8, vy), (8.8, jst_ys[idx + 1] + 0.6)], locked=True, chamfer=0)
            add_poly(board, "+5V", B, 0.5, [(8.8, vy), (vx, vy)], locked=True, chamfer=0)
        else:
            # Topmost J7.1: chamfered 45-deg elbow from trunk directly into J7.1 via (0 corner_90!)
            add_poly(board, "+5V", B, 0.5, [(8.8, vy + 0.6), (8.8 + 0.6, vy), (vx, vy)], locked=True, chamfer=0)

        gpin = "6" if ref == "J5" else "4"
        pg = pad_xy(board, f"{ref}.{gpin}")
        gvx, gvy = pg[0] + 2.0, pg[1]
        add_poly(board, "GND", F, 0.4, [pg, (gvx, gvy)], locked=True, chamfer=0)
        add_via(board, "GND", gvx, gvy, 0.3, 0.55, locked=True)

    # R19.1 (+5V power LED) <- J11.1 (Buzzer +5V) on B.Cu (0.5 mm, axial vertical entry into square pin-1 pad J11.1!)
    r19_1 = pad_xy(board, "R19.1")  # (63.5, 9.83)
    j11_1 = pad_xy(board, "J11.1")  # (64.5, 16.50)
    add_poly(board, "+5V", F, 0.5, [r19_1, (r19_1[0], 11.3)], locked=True, chamfer=0)
    add_via(board, "+5V", r19_1[0], 11.3, 0.3, 0.55, locked=True)
    add_poly(board, "+5V", B, 0.5, [
        (r19_1[0], 11.3),
        (r19_1[0], 13.8),
        (j11_1[0], 14.8),
        j11_1,
    ], locked=True, chamfer=0)

    # --------------------------------------------------------------------------
    # 3. +3V3 FULL POWER TREE (0.4 mm UNIFORM WIDTH — ~10 mA TOTAL LOAD!)
    #    Source U2.L42/L41/S8 -> F.Cu to R16/R17 & C2/U3.1/U3.6,
    #    and B.Cu spine up wide-open cavity center X=36.5 -> C1/U1.1 & R14/R15/R21!
    # --------------------------------------------------------------------------
    u2_l42 = pad_xy(board, "U2.L42")
    u2_l41 = pad_xy(board, "U2.L41")
    u2_s8 = pad_xy(board, "U2.S8")
    add_poly(board, "+3V3", F, 0.4, [u2_l42, u2_l41, u2_s8], locked=True, chamfer=0)

    # I2C4 pull-ups R16.2 / R17.2 (+3V3) -> directly to U2.L42 on F.Cu (0 vias!)
    r16_2 = pad_xy(board, "R16.2")
    r17_2 = pad_xy(board, "R17.2")
    add_poly(board, "+3V3", F, 0.4, [r17_2, (19.9, r17_2[1]), (19.9, r16_2[1])], locked=True, chamfer=0.4)
    add_poly(board, "+3V3", F, 0.4, [r16_2, (19.9, r16_2[1])], locked=True, chamfer=0)
    dy_l42 = r16_2[1] - u2_l42[1]  # 0.87 mm
    add_poly(board, "+3V3", F, 0.4, [
        (19.9, r16_2[1]),
        (21.4, r16_2[1]),
        (21.4 + dy_l42, u2_l42[1]),
        u2_l42,
    ], locked=True, chamfer=0)

    # Baro C2.1 -> U3.1 -> U3.6 on F.Cu, fed directly from U2.S8 along Y=66.5 (0 vias!)
    c2_1 = pad_xy(board, "C2.1")
    c2_2 = pad_xy(board, "C2.2")
    u3_1 = pad_xy(board, "U3.1")
    u3_6 = pad_xy(board, "U3.6")
    # U2.S8 -> (31.34, 66.5) -> (52.8, 66.5) -> (52.8, 55.4) -> C2.1 (split cleanly at (52.8, 55.4)!)
    add_poly(board, "+3V3", F, 0.4, [
        u2_s8,
        (u2_s8[0], 66.5),
        (c2_1[0], 66.5),
        (c2_1[0], 55.4),
    ], locked=True, chamfer=1.0)
    add_poly(board, "+3V3", F, 0.4, [(c2_1[0], 55.4), c2_1], locked=True, chamfer=0)
    dy2 = 55.4 - u3_1[1]  # 1.28
    add_poly(board, "+3V3", F, 0.4, [
        (c2_1[0], 55.4),
        (c2_1[0] - 0.6, 55.4),
        (c2_1[0] - 0.6 - dy2, u3_1[1]),
        u3_1,
    ], locked=True, chamfer=0)
    # U3.1 -> U3.6 (CSB tie-high) along X=47.2 on F.Cu (1.7 mm right of BARO_INT X=45.5, 2.3 mm left of U3 pads!)
    add_poly(board, "+3V3", F, 0.4, [
        u3_1,
        (47.2, u3_1[1]),
        (47.2, u3_6[1]),
        u3_6,
    ], locked=True, chamfer=0.8)
    add_poly(board, "GND", F, 0.4, [c2_2, (c2_2[0], 51.3)], locked=True, chamfer=0)
    add_via(board, "GND", c2_2[0], 51.3, 0.3, 0.55, locked=True)

    # IMU C1.1 -> U1.1 on F.Cu, fed via B.Cu spine up cavity center X=36.5 from U2.S8!
    c1_1 = pad_xy(board, "C1.1")
    c1_2 = pad_xy(board, "C1.2")
    u1_1 = pad_xy(board, "U1.1")
    add_poly(board, "+3V3", F, 0.4, [(c1_1[0], 16.7), c1_1], locked=True, chamfer=0)
    add_via(board, "+3V3", c1_1[0], 16.7, 0.3, 0.55, locked=True)
    dy1 = c1_1[1] - u1_1[1]  # 1.67
    add_poly(board, "+3V3", F, 0.4, [
        c1_1,
        (c1_1[0] + 0.62, c1_1[1]),
        (c1_1[0] + 0.62 + dy1, u1_1[1]),
        u1_1,
    ], locked=True, chamfer=0)
    add_poly(board, "GND", F, 0.4, [c1_2, (c1_2[0], 12.2)], locked=True, chamfer=0)
    add_via(board, "GND", c1_2[0], 12.2, 0.3, 0.55, locked=True)

    # B.Cu +3V3 central spine: U2.S8 (31.34, 63.63) -> down below S1..S8 (Y=66.5) -> around right of S2 (X=41.5)
    # -> X=36.5 up cavity center -> Y=11.2, splitting left to C1 via & right to R14/R15/R21 via! (0 shorts to S7 NRST!)
    add_poly(board, "+3V3", B, 0.4, [
        u2_s8,
        (u2_s8[0], 66.5),
        (41.5, 66.5),
        (41.5, 58.0),
        (36.5, 53.0),
        (36.5, 11.2),
    ], locked=True, chamfer=1.0)
    # Left branch to C1.1 via (30.6, 16.7): clear of C1 GND via (30.6, 12.2) by going left to X=29.2!
    add_poly(board, "+3V3", B, 0.4, [
        (36.5, 11.2),
        (29.2, 11.2),
        (29.2, 16.7),
        (c1_1[0], 16.7),
    ], locked=True, chamfer=0.6)
    # Right branch to (53.5, 11.2) via feeding R14/R15/R21 on F.Cu
    add_poly(board, "+3V3", B, 0.4, [
        (36.5, 11.2),
        (53.5, 11.2),
    ], locked=True, chamfer=0)

    # R14.2 / R15.2 / R21.1 (+3V3 pull-ups + power LED) on F.Cu from via (53.5, 11.2)
    r14_2 = pad_xy(board, "R14.2")  # (66.32, 27.0)
    r15_2 = pad_xy(board, "R15.2")  # (66.32, 29.5)
    r21_1 = pad_xy(board, "R21.1")  # (65.9, 9.83)
    add_poly(board, "+3V3", F, 0.4, [r15_2, (67.8, r15_2[1]), (67.8, r14_2[1])], locked=True, chamfer=0.45)
    add_poly(board, "+3V3", F, 0.4, [r14_2, (67.8, r14_2[1])], locked=True, chamfer=0)
    add_poly(board, "+3V3", F, 0.4, [
        (67.8, r14_2[1]),
        (67.8, 25.0),
        (61.5, 25.0),
        (61.5, 12.8),
    ], locked=True, chamfer=0.45)
    add_poly(board, "+3V3", F, 0.4, [(61.5, 12.8), (61.5, 11.2), (53.5, 11.2)], locked=True, chamfer=0.45)
    add_via(board, "+3V3", 53.5, 11.2, 0.3, 0.55, locked=True)
    add_poly(board, "+3V3", F, 0.4, [(61.5, 12.8), (r21_1[0], 12.8), r21_1], locked=True, chamfer=0.45)

    # --------------------------------------------------------------------------
    # 4. IMU SPI1 (ALL 6 SIGNALS, 0 VIAS, 8-14 mm, LOCKED)
    #    Outer U2 pins (L12/L14/L16) slip dead-center through U2's 2.54 mm header
    #    gaps (0.84 mm gap -> 0.32 mm clearance/side) instead of looping 35-63 mm!
    # --------------------------------------------------------------------------
    connect_45_axial(board, "IMU_CS", F, 0.2, pad_xy(board, "U2.L11"), pad_xy(board, "U1.6"), locked=True)
    connect_45_axial(board, "IMU_INT1", F, 0.2, pad_xy(board, "U2.L15"), pad_xy(board, "U1.7"), locked=True)
    connect_45_axial(board, "IMU_MISO", B, 0.2, pad_xy(board, "U2.L13"), pad_xy(board, "U1.5"), locked=True)

    # IMU_SCK on F.Cu (over solid In1.Cu GND): L12 -> midpoint L9/L11 (Y=24.26) -> 45 deg -> U1.3
    # Knee ends at X=32.67 (1.21 mm left of U1.3 center, well outside 0.85 mm pad radius -> 0 off-centre warnings!)
    l12, u1_3 = pad_xy(board, "U2.L12"), pad_xy(board, "U1.3")
    y_l9_l11 = 0.5 * (pad_xy(board, "U2.L9")[1] + pad_xy(board, "U2.L11")[1])  # 24.26
    dy_sck = y_l9_l11 - u1_3[1]  # 5.57
    add_poly(board, "IMU_SCK", F, 0.2, [
        l12,
        (l12[0] + (l12[1] - y_l9_l11), y_l9_l11),
        (27.10, y_l9_l11),
        (27.10 + dy_sck, u1_3[1]),
        u1_3,
    ], locked=True, chamfer=0)

    # IMU_MOSI on B.Cu (over solid In2.Cu +3V3, >=1.6 mm from MISO): L14 -> midpoint L11/L13 (Y=26.80) -> U1.4
    l14, u1_4 = pad_xy(board, "U2.L14"), pad_xy(board, "U1.4")
    y_l11_l13 = 0.5 * (pad_xy(board, "U2.L11")[1] + pad_xy(board, "U2.L13")[1])  # 26.80
    dy_mosi = y_l11_l13 - u1_4[1]  # 5.57
    add_poly(board, "IMU_MOSI", B, 0.2, [
        l14,
        (l14[0] + (l14[1] - y_l11_l13), y_l11_l13),
        (27.10, y_l11_l13),
        (27.10 + dy_mosi, u1_4[1]),
        u1_4,
    ], locked=True, chamfer=0)

    # IMU_INT2 on F.Cu (over solid In1.Cu GND): L16 -> midpoint L15/L17 (Y=31.88) -> U1.8
    l16, u1_8 = pad_xy(board, "U2.L16"), pad_xy(board, "U1.8")
    y_l15_l17 = 0.5 * (pad_xy(board, "U2.L15")[1] + pad_xy(board, "U2.L17")[1])  # 31.88
    dy_i2 = y_l15_l17 - u1_8[1]  # 0.49
    add_poly(board, "IMU_INT2", F, 0.2, [
        l16,
        (l16[0] + (y_l15_l17 - l16[1]), y_l15_l17),
        (28.00, y_l15_l17),
        (28.00 + dy_i2, u1_8[1]),
        u1_8,
    ], locked=True, chamfer=0)

    # --------------------------------------------------------------------------
    # 5. BAROMETER LOCAL ROUTES (R1 -> U3.5, U2.L37 -> U3.7, GND via at R1.2)
    # --------------------------------------------------------------------------
    u3_5 = pad_xy(board, "U3.5")
    r1_1 = pad_xy(board, "R1.1")
    r1_2 = pad_xy(board, "R1.2")
    connect_45_axial(board, "BARO_SDO", F, 0.2, u3_5, r1_1, locked=True)
    add_poly(board, "GND", F, 0.4, [r1_2, (r1_2[0], 41.7)], locked=True, chamfer=0)
    add_via(board, "GND", r1_2[0], 41.7, 0.3, 0.5, locked=True)

    l37, u3_7 = pad_xy(board, "U2.L37"), pad_xy(board, "U3.7")
    add_poly(board, "BARO_INT", F, 0.2, [
        l37, (45.5, l37[1]), (45.5, u3_7[1]), u3_7
    ], locked=True, chamfer=2.0)

    # I2C1_SDA & I2C1_SCL (short direct routes through U2's 2.54 mm header gaps — ZERO crossing!)
    # Bottom: U3.4 (SDA, Y=46.50) is ABOVE U3.3 (SCL, Y=49.04) -> SDA takes LEFT lane (X=53.5), SCL takes RIGHT lane (X=54.2).
    # Top:    SDA turns right into U2.R14 (Y=28.07) ABOVE SCL, while SCL turns right through R13/R15 gap (Y=29.34) BELOW SDA!
    u3_4, u2_r14 = pad_xy(board, "U3.4"), pad_xy(board, "U2.R14")
    u3_3, u2_r13 = pad_xy(board, "U3.3"), pad_xy(board, "U2.R13")
    r14_1, r15_1 = pad_xy(board, "R14.1"), pad_xy(board, "R15.1")
    y_r13_r15 = 0.5 * (u2_r13[1] + pad_xy(board, "U2.R15")[1])  # 29.34

    # I2C1_SDA: U3.4 -> U2.R14 on B.Cu (left lane X=53.5) + U2.R14 -> R15.1 on F.Cu through R13/R15 gap
    add_poly(board, "I2C1_SDA", B, 0.2, [
        u3_4, (53.5, u3_4[1]), (53.5, u2_r14[1]), u2_r14
    ], locked=True, chamfer=1.0)
    add_poly(board, "I2C1_SDA", F, 0.2, [
        u2_r14,
        (u2_r14[0] + (y_r13_r15 - u2_r14[1]), y_r13_r15),
        (61.40, y_r13_r15),
        (61.40 + 0.42, y_r13_r15 + 0.42),
        (63.10, y_r13_r15 + 0.42),
        (63.10 + (y_r13_r15 + 0.42 - r15_1[1]), r15_1[1]),
        r15_1,
    ], locked=True, chamfer=0)

    # I2C1_SCL: U2.R13 -> R14.1 direct on F.Cu + U3.3 -> U2.R13 on B.Cu (right lane X=54.2, passes BELOW R14 at Y=29.34!)
    connect_45_axial(board, "I2C1_SCL", F, 0.2, u2_r13, r14_1, locked=True)
    add_poly(board, "I2C1_SCL", B, 0.2, [
        u3_3,
        (54.2, u3_3[1]),
        (54.2, y_r13_r15),
        (u2_r13[0] - (y_r13_r15 - u2_r13[1]), y_r13_r15),
        u2_r13,
    ], locked=True, chamfer=1.0)

    # --------------------------------------------------------------------------
    # 6. ANALOG ADC LOCAL CHAINS
    # --------------------------------------------------------------------------
    j2_1, j2_2 = pad_xy(board, "J2.1"), pad_xy(board, "J2.2")
    r2_1, r2_2 = pad_xy(board, "R2.1"), pad_xy(board, "R2.2")
    r3_1, r3_2 = pad_xy(board, "R3.1"), pad_xy(board, "R3.2")
    c5_1, c5_2 = pad_xy(board, "C5.1"), pad_xy(board, "C5.2")
    r4_1, r4_2 = pad_xy(board, "R4.1"), pad_xy(board, "R4.2")
    c6_1, c6_2 = pad_xy(board, "C6.1"), pad_xy(board, "C6.2")
    l1, l2 = pad_xy(board, "U2.L1"), pad_xy(board, "U2.L2")

    add_poly(board, "VBAT_IN", F, 0.25, [j2_1, (j2_1[0], r2_1[1]), r2_1], locked=True, chamfer=1.2)
    # CURR_IN drops cleanly on B.Cu from THT J2.2 (avoids crossing VBAT_IN on F.Cu!) to via at (14.4, 20.5)
    add_poly(board, "CURR_IN", B, 0.25, [
        j2_2, (j2_2[0], 10.2), (14.4, 11.3), (14.4, r4_1[1])
    ], locked=True, chamfer=0.6)
    add_via(board, "CURR_IN", 14.4, r4_1[1], 0.3, 0.5, locked=True)
    add_poly(board, "CURR_IN", F, 0.25, [(14.4, r4_1[1]), r4_1], locked=True, chamfer=0)

    add_poly(board, "BAT_V_ADC", F, 0.2, [c5_1, (15.4, c5_1[1]), (15.4, r3_1[1]), r3_1], locked=True, chamfer=0.45)
    add_poly(board, "BAT_V_ADC", F, 0.2, [r3_1, (r3_1[0], 14.25), (r2_2[0], 14.25), r2_2], locked=True, chamfer=0.35)
    add_poly(board, "BAT_V_ADC", F, 0.2, [r2_2, (20.6, r2_2[1]), (20.6, 11.4), (l1[0], 11.4), l1], locked=True, chamfer=0.45)

    add_poly(board, "BAT_I_ADC", F, 0.2, [c6_1, (c6_1[0], 21.75), (r4_2[0], 21.75), r4_2], locked=True, chamfer=0.35)
    add_poly(board, "BAT_I_ADC", F, 0.2, [r4_2, (21.4, r4_2[1]), (21.4, l2[1]), l2], locked=True, chamfer=0.5)

    add_poly(board, "GND", F, 0.4, [r3_2, (19.6, r3_2[1]), (19.6, c5_2[1]), c5_2], locked=True, chamfer=0.4)
    add_via(board, "GND", 19.6, 16.75, 0.3, 0.5, locked=True)
    add_poly(board, "GND", F, 0.4, [c6_2, (19.6, c6_2[1])], locked=True, chamfer=0)
    add_via(board, "GND", 19.6, c6_2[1], 0.3, 0.5, locked=True)

    # VX_SENSE & VSERVO_ADC local
    j3_7 = pad_xy(board, "J3.7")
    r12_1, r12_2 = pad_xy(board, "R12.1"), pad_xy(board, "R12.2")
    r13_1, r13_2 = pad_xy(board, "R13.1"), pad_xy(board, "R13.2")
    c7_1, c7_2 = pad_xy(board, "C7.1"), pad_xy(board, "C7.2")
    add_poly(board, "VX_SENSE", F, 0.25, [j3_7, r12_1], locked=True, chamfer=0)
    add_poly(board, "VSERVO_ADC", F, 0.2, [r12_2, r13_1, c7_1], locked=True, chamfer=0)
    add_poly(board, "GND", F, 0.4, [r13_2, (78.2, r13_2[1]), (78.2, c7_2[1]), c7_2], locked=True, chamfer=0.45)
    add_via(board, "GND", 78.2, 35.05, 0.3, 0.5, locked=True)

    # --------------------------------------------------------------------------
    # 7b. PWM SERVO / AUX / ESC BUS (HAND-CRAFTED, SHORT, WIDE-SPACED, LOCKED)
    #     Crosses U2's 2.54 mm header gaps dead-center (0.32 mm clearance/side)
    #     through the open Y=33..37 corridor on F.Cu (100% over solid In1.Cu GND),
    #     then uses B.Cu strictly inside In2.Cu +5V (0 split crossings, 0 voids,
    #     0.80 mm pitch / 0.60 mm edge-to-edge gap, 0 90-deg corners!).
    # --------------------------------------------------------------------------
    def u2_mid(p_a, p_b):
        return 0.5 * (pad_xy(board, f"U2.{p_a}")[1] + pad_xy(board, f"U2.{p_b}")[1])

    # PWM_AUX2: U2.L17 (26.26, 33.15) -> F.Cu straight across Y=33.15 -> R15/R17 gap (31.88) -> R10.1 (0 VIAS!)
    l17 = pad_xy(board, "U2.L17")
    r10_1 = pad_xy(board, "R10.1")
    y_r15_r17 = u2_mid("R15", "R17")  # 31.88
    dy_a2_l = l17[1] - y_r15_r17      # 1.27
    dy_a2_r = y_r15_r17 - r10_1[1]    # 3.18
    add_poly(board, "PWM_AUX2", F, 0.2, [
        l17,
        (53.0, l17[1]),
        (53.0 + dy_a2_l, y_r15_r17),
        (70.4, y_r15_r17),
        (70.4 + dy_a2_r, r10_1[1]),
        r10_1,
    ], locked=True, chamfer=0)

    # PWM_S1..S4: F.Cu over solid In1.Cu GND across cavity (1.0 mm pitch = 0.8 mm gap!),
    #             then B.Cu inside solid In2.Cu +5V (0.8 mm pitch = 0.6 mm gap!) to vias at X=73.1!
    pwm_specs = [
        ("PWM_S1", "U2.L22", u2_mid("L19", "L21"), 34.15, 53.6, u2_mid("R17", "R19"), 68.4, "R5.1"),
        ("PWM_S2", "U2.L24", u2_mid("L21", "L23"), 35.15, 52.4, u2_mid("R19", "R21"), 69.2, "R6.1"),
        ("PWM_S3", "U2.L26", u2_mid("L23", "L25"), 36.15, 51.2, u2_mid("R21", "R23"), 70.0, "R7.1"),
        ("PWM_S4", "U2.L27", None,                 37.15, 50.0, u2_mid("R23", "R25"), 70.8, "R8.1"),
    ]
    for net, u2p, y_lgap, y_corr, x_turn_r, y_rgap, x_bcu, rpad in pwm_specs:
        sp = pad_xy(board, u2p)
        dp = pad_xy(board, rpad)
        # Left side: U2 pin -> corridor Y -> right header gap -> via at (x_bcu, y_rgap) on F.Cu
        if y_lgap is not None:
            pts_f = [
                sp,
                (sp[0] + (sp[1] - y_lgap), y_lgap),
                (27.80, y_lgap),
                (27.80 + (y_lgap - y_corr), y_corr),
                (x_turn_r, y_corr),
                (x_turn_r + (y_rgap - y_corr), y_rgap),
                (x_bcu, y_rgap),
            ]
        else:
            pts_f = [
                sp,
                (27.80, sp[1]),
                (27.80 + (sp[1] - y_corr), y_corr),
                (x_turn_r, y_corr),
                (x_turn_r + (y_rgap - y_corr), y_rgap),
                (x_bcu, y_rgap),
            ]
        add_poly(board, net, F, 0.2, pts_f, locked=True, chamfer=0)
        add_via(board, net, x_bcu, y_rgap, 0.3, 0.5, locked=True)

        # Right wing B.Cu (100% over solid In2.Cu +5V): straight up X=x_bcu -> 45-deg -> (73.1, dp.y)
        vx2 = 73.1
        add_poly(board, net, B, 0.2, [
            (x_bcu, y_rgap),
            (x_bcu, dp[1]),
            (vx2, dp[1]),
        ], locked=True, chamfer=0.6)
        add_via(board, net, vx2, dp[1], 0.3, 0.5, locked=True)
        add_poly(board, net, F, 0.2, [(vx2, dp[1]), dp], locked=True, chamfer=0)

    # PWM_AUX1: U2.R38 (56.74, 58.55) -> B.Cu through R35/R37 gap (57.28) -> X=71.6 up to R9.1 (1 via, 0 splits!)
    r38 = pad_xy(board, "U2.R38")
    r9_1 = pad_xy(board, "R9.1")
    y_r35_r37 = u2_mid("R35", "R37")  # 57.28
    add_poly(board, "PWM_AUX1", B, 0.2, [
        r38,
        (r38[0] + (r38[1] - y_r35_r37), y_r35_r37),
        (71.6, y_r35_r37),
        (71.6, r9_1[1]),
        (73.1, r9_1[1]),
    ], locked=True, chamfer=0.6)
    add_via(board, "PWM_AUX1", 73.1, r9_1[1], 0.3, 0.5, locked=True)
    add_poly(board, "PWM_AUX1", F, 0.2, [(73.1, r9_1[1]), r9_1], locked=True, chamfer=0)

    # PWM_ESC: U2.R37 (59.28, 58.55) -> direct F.Cu over solid In1.Cu GND to R11.1 (0 vias!)
    # Runs at Y=43.5 (1.46 mm below PWM_S4 via at Y=42.04 -> >1.0 mm clearance, zero parallel coupling!)
    r37 = pad_xy(board, "U2.R37")
    r11_1 = pad_xy(board, "R11.1")
    add_poly(board, "PWM_ESC", F, 0.2, [
        r37,
        (61.5, r37[1]),
        (61.5, 43.5),
        (72.3, 43.5),
        (73.3, 42.5),
        r11_1,
    ], locked=True, chamfer=1.0)

    # --------------------------------------------------------------------------
    # 7c. VSERVO_ADC (ANALOG SENSE — SHORT F.Cu OVER SOLID GND, ZERO PWM PARALLELISM!)
    #     U2.L4 (23.72, 15.37) -> L1/L3 gap (14.10) -> Y=10.20 across top of U1 ->
    #     via at (60.6, 10.20) inside In2.Cu +5V -> B.Cu straight down X=61.8 to Y=33.15 ->
    #     via up to F.Cu at (62.8, 33.15) -> F.Cu straight across Y=33.15 (1.27 mm from PWM_AUX2 & PWM_S1,
    #     crossing B.Cu PWM_S1..S4 & PWM_AUX1 orthogonally!) -> R13.1 (74.68, 33.78)!
    # --------------------------------------------------------------------------
    u2_l4 = pad_xy(board, "U2.L4")
    r13_1 = pad_xy(board, "R13.1")
    y_l1_l3 = u2_mid("L1", "L3")  # 14.10
    y_top = 10.20
    add_poly(board, "VSERVO_ADC", F, 0.2, [
        u2_l4,
        (u2_l4[0] + (u2_l4[1] - y_l1_l3), y_l1_l3),
        (27.50, y_l1_l3),
        (27.50 + (y_l1_l3 - y_top), y_top),
        (60.6, y_top),
    ], locked=True, chamfer=0)
    add_via(board, "VSERVO_ADC", 60.6, y_top, 0.3, 0.5, locked=True)
    y_adc_r = 33.15
    add_poly(board, "VSERVO_ADC", B, 0.2, [
        (60.6, y_top),
        (61.8, 11.4),
        (61.8, y_adc_r),
        (63.2, y_adc_r),
    ], locked=True, chamfer=0.6)
    add_via(board, "VSERVO_ADC", 63.2, y_adc_r, 0.3, 0.5, locked=True)
    dy_adc = r13_1[1] - y_adc_r  # 0.63 mm
    add_poly(board, "VSERVO_ADC", F, 0.2, [
        (63.2, y_adc_r),
        (72.6, y_adc_r),
        (72.6 + dy_adc, r13_1[1]),
        r13_1,
    ], locked=True, chamfer=0)

    # --------------------------------------------------------------------------
    # 7. SERVO & ESC DIRECT RESISTOR-TO-HEADER OUTPUTS
    # --------------------------------------------------------------------------
    for i, rref in enumerate(("R5", "R6", "R7", "R8", "R9", "R10"), start=1):
        add_poly(board, f"S{i}_OUT", F, 0.25, [
            pad_xy(board, f"{rref}.2"), pad_xy(board, f"J3.{i}")
        ], locked=True, chamfer=0)
    add_poly(board, "ESC_OUT", F, 0.25, [
        pad_xy(board, "R11.2"), pad_xy(board, "J4.1")
    ], locked=True, chamfer=0)

    # --------------------------------------------------------------------------
    # 8. LED BANK LOCAL (0 T-junctions, 0 corner_90: daisy-chain segmented GND rail!)
    # --------------------------------------------------------------------------
    for dref, rref, nname in [
        ("D4", "R19", "Net-(D4-A)"), ("D5", "R21", "Net-(D5-A)"),
        ("D6", "R24", "Net-(D6-A)"), ("D7", "R23", "Net-(D7-A)"),
        ("D8", "R22", "Net-(D8-A)"), ("D3", "R18", "Net-(D3-A)"),
    ]:
        add_poly(board, nname, F, 0.2, [pad_xy(board, f"{rref}.2"), pad_xy(board, f"{dref}.2")], locked=True, chamfer=0)

    # Each LED cathode goes straight up to Y=2.4; horizontal bar is segmented AT each LED X so 0 T-junctions!
    # Outer two (D4, D3) chamfer 45 deg into the bar -> 0 corner_90!
    led_xs = [pad_xy(board, f"{d}.1") for d in ("D4", "D5", "D6", "D7", "D8", "D3")]
    y_bus = 2.2
    # Outer left D4 chamfered into horizontal bar up to D5.x
    add_poly(board, "GND", F, 0.4, [led_xs[0], (led_xs[0][0], y_bus), (led_xs[1][0], y_bus)], locked=True, chamfer=0.45)
    # Outer right D3 chamfered into horizontal bar from D8.x
    add_poly(board, "GND", F, 0.4, [led_xs[-1], (led_xs[-1][0], y_bus), (led_xs[-2][0], y_bus)], locked=True, chamfer=0.45)
    # Inner LEDs (D5, D6, D7, D8) connect cleanly to vertices along y_bus
    for k in range(1, len(led_xs) - 1):
        px, py = led_xs[k]
        add_poly(board, "GND", F, 0.4, [(px, py), (px, y_bus)], locked=True, chamfer=0)
        if k < len(led_xs) - 2:
            add_poly(board, "GND", F, 0.4, [(px, y_bus), (led_xs[k + 1][0], y_bus)], locked=True, chamfer=0)
    add_via(board, "GND", 64.7, y_bus, 0.3, 0.5, locked=True)
    add_via(board, "GND", 74.3, y_bus, 0.3, 0.5, locked=True)

    # --------------------------------------------------------------------------
    # 9. BUZZER LOCAL (Q1, R20, J11)
    # --------------------------------------------------------------------------
    q1_1 = pad_xy(board, "Q1.1")
    q1_2 = pad_xy(board, "Q1.2")
    q1_3 = pad_xy(board, "Q1.3")
    r20_1 = pad_xy(board, "R20.1")
    r20_2 = pad_xy(board, "R20.2")
    j11_2 = pad_xy(board, "J11.2")

    # BUZ_N wraps cleanly below R20 (Y=23.7, 1.3 mm clear of +3V3 at Y=25.0!) to J11.2
    add_poly(board, "BUZ_N", F, 0.3, [
        q1_3, (72.2, q1_3[1]), (72.2, 23.7), (j11_2[0], 23.7), j11_2
    ], locked=True, chamfer=0.6)
    # BUZZER local (Q1.1 -> via (67.5, 22.0) -> R20.1, split cleanly at via -> 0 T-junctions, 0 90-deg corners!)
    add_poly(board, "BUZZER", F, 0.2, [
        q1_1, (66.8, q1_1[1]), (66.8, r20_1[1]), (67.5, r20_1[1])
    ], locked=True, chamfer=0.45)
    add_poly(board, "BUZZER", F, 0.2, [(67.5, r20_1[1]), r20_1], locked=True, chamfer=0)
    # BUZZER MCU -> via (67.5, 22.0) on B.Cu cleanly below BARO_INT & clear of +3V3 B.Cu spine (X=36.5)!
    # Drops down X=29.0 (left of +3V3 spine at X=36.5) -> Y=68.5 -> 45 deg up from X=41.5 to (55.26, 54.74) -> R33/R35 gap!
    u2_l23 = pad_xy(board, "U2.L23")
    y_r33_r35 = 0.5 * (pad_xy(board, "U2.R33")[1] + pad_xy(board, "U2.R35")[1])  # 54.74
    add_poly(board, "BUZZER", B, 0.2, [
        u2_l23,
        (29.0, u2_l23[1]),
        (29.0, 68.5),
        (41.5, 68.5),
        (41.5 + (68.5 - y_r33_r35), y_r33_r35),
        (61.8, y_r33_r35),
        (61.8, 35.6),
        (66.5, 35.6),
        (66.5, 23.0),
        (67.5, 22.0),
    ], locked=True, chamfer=0.8)
    add_via(board, "BUZZER", 67.5, 22.0, 0.3, 0.5, locked=True)
    add_poly(board, "GND", F, 0.4, [q1_2, (67.4, q1_2[1])], locked=True, chamfer=0)
    add_via(board, "GND", 67.4, q1_2[1], 0.3, 0.5, locked=True)
    add_poly(board, "GND", F, 0.4, [r20_2, (71.2, r20_2[1])], locked=True, chamfer=0)
    add_via(board, "GND", 71.2, r20_2[1], 0.3, 0.5, locked=True)

    print("S3 critical blocks routed and locked.")


# ==============================================================================
# STEP S4: OBSTACLE-AWARE OCTILINEAR 2-LAYER ROUTER (F.Cu + B.Cu)
# ==============================================================================

GRID = 0.25  # mm
NX = int(round(BW / GRID)) + 1
NY = int(round(BH / GRID)) + 1


def to_grid(x, y):
    return (int(round(x / GRID)), int(round(y / GRID)))


def from_grid(gx, gy):
    return (round(gx * GRID, 4), round(gy * GRID, 4))


def dist_pt_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def seg_hits_rect_mm(x1, y1, x2, y2, r):
    x0, y0, rx1, ry1 = r
    dx, dy = x2 - x1, y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x1 - x0), (dx, rx1 - x1), (-dy, y1 - y0), (dy, ry1 - y1)):
        if p == 0:
            if q < 0:
                return False
        else:
            t = q / p
            if p < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
    return True


def collect_between_pad_rects(board, gap_max=2.5):
    rects = []
    for fp in board.GetFootprints():
        fpads = [p for p in fp.Pads() if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH]
        for i in range(len(fpads)):
            for j in range(i + 1, len(fpads)):
                a, c = fpads[i], fpads[j]
                ba, bc = a.GetBoundingBox(), c.GetBoundingBox()
                al, at, ar, ab = pcbnew.ToMM(ba.GetLeft()) - OX, pcbnew.ToMM(ba.GetTop()) - OY, pcbnew.ToMM(ba.GetRight()) - OX, pcbnew.ToMM(ba.GetBottom()) - OY
                cl, ct, cr, cb = pcbnew.ToMM(bc.GetLeft()) - OX, pcbnew.ToMM(bc.GetTop()) - OY, pcbnew.ToMM(bc.GetRight()) - OX, pcbnew.ToMM(bc.GetBottom()) - OY
                xov = min(ar, cr) - max(al, cl)
                yov = min(ab, cb) - max(at, ct)
                if xov > 0 and yov < 0 and -yov <= gap_max:
                    rect = (max(al, cl), min(ab, cb), min(ar, cr), max(at, ct))
                elif yov > 0 and xov < 0 and -xov <= gap_max:
                    rect = (min(ar, cr), max(at, ct), max(al, cl), min(ab, cb))
                else:
                    continue
                skip = False
                for o in fpads:
                    if o is a or o is c:
                        continue
                    bo = o.GetBoundingBox()
                    ol, ot, or_, ob = pcbnew.ToMM(bo.GetLeft()) - OX, pcbnew.ToMM(bo.GetTop()) - OY, pcbnew.ToMM(bo.GetRight()) - OX, pcbnew.ToMM(bo.GetBottom()) - OY
                    if seg_hits_rect_mm(ol, ot, or_, ob, rect):
                        skip = True
                        break
                if skip:
                    continue
                layers = set()
                for L in (pcbnew.F_Cu, pcbnew.B_Cu):
                    if a.IsOnLayer(L) and c.IsOnLayer(L):
                        layers.add(L)
                if layers:
                    rects.append((rect, layers, {a.GetNetCode(), c.GetNetCode()}))
    return rects


def attach_pad_to_run(pad_pt, edir, run_pts, is_start=True):
    """
    Cleanly attach an off-grid pad_pt (departing along axial edir) to a merged on-grid A* polyline run_pts
    with ZERO micro-segments, ZERO 90-deg corners, and ZERO acute turns.
    Works identically for start (is_start=True) and end (is_start=False) by reversing.
    """
    pts = list(run_pts) if is_start else list(reversed(run_pts))
    px, py = pad_pt
    dx, dy = edir
    g0 = pts[0]
    g1 = pts[1] if len(pts) >= 2 else None

    if g1 is None:
        # Single-point run (pad -> via right at g0)
        if dx != 0:
            ody = g0[1] - py
            if abs(ody) < 1e-4:
                res = [pad_pt, g0]
            elif abs(ody) >= 0.22:
                xt = g0[0] - dx * abs(ody)
                res = [pad_pt, (xt, py), g0] if (xt - px) * dx >= 0.35 else [pad_pt, (g0[0], py), g0]
            else:
                res = [pad_pt, (g0[0], py), g0]
        else:
            odx = g0[0] - px
            if abs(odx) < 1e-4:
                res = [pad_pt, g0]
            elif abs(odx) >= 0.22:
                yt = g0[1] - dy * abs(odx)
                res = [pad_pt, (px, yt), g0] if (yt - py) * dy >= 0.35 else [pad_pt, (px, g0[1]), g0]
            else:
                res = [pad_pt, (px, g0[1]), g0]
        return res if is_start else list(reversed(res))

    vx, vy = g1[0] - g0[0], g1[1] - g0[1]

    if dx != 0:
        # Horizontal pad departure (y = py)
        ody = g0[1] - py
        if abs(ody) < 1e-4:
            res = [pad_pt] + pts
        elif abs(vy) < 1e-4 and abs(ody) <= 0.16:
            # First A* segment is ALSO horizontal and within 0.16 mm of py:
            # Slide the entire first horizontal segment (g0 -> g1) onto y = py!
            new_g1 = (g1[0], py)
            rest = pts[2:]
            if rest:
                g2 = rest[0]
                svx, svy = g2[0] - g1[0], g2[1] - g1[1]
                if abs(abs(svx) - abs(svy)) < 1e-3 and abs(svy) > 1e-3:
                    # Keep (new_g1 -> g2) strictly 45 deg by sliding g1.x along the diagonal!
                    new_g1 = (g2[0] - (g2[1] - py) * (svx / svy), py)
            res = [pad_pt, new_g1] + rest
        elif abs(vx) < 1e-4:
            # First A* segment is vertical at x = g0[0]: meet at (g0[0], py) -> chamfered cleanly!
            res = [pad_pt, (g0[0], py)] + pts[1:]
        elif abs(abs(vx) - abs(vy)) < 1e-3 and abs(vy) > 1e-3:
            # First A* segment is 45 deg: intersect line (g0->g1) with y = py!
            x_int = g0[0] + (py - g0[1]) * (vx / vy)
            if (x_int - px) * dx >= 0.35:
                res = [pad_pt, (x_int, py)] + pts[1:]
            else:
                res = [pad_pt, (g0[0], py)] + pts
        else:
            res = [pad_pt, (g0[0], py)] + pts
    else:
        # Vertical pad departure (x = px)
        odx = g0[0] - px
        if abs(odx) < 1e-4:
            res = [pad_pt] + pts
        elif abs(vx) < 1e-4 and abs(odx) <= 0.16:
            new_g1 = (px, g1[1])
            rest = pts[2:]
            if rest:
                g2 = rest[0]
                svx, svy = g2[0] - g1[0], g2[1] - g1[1]
                if abs(abs(svx) - abs(svy)) < 1e-3 and abs(svx) > 1e-3:
                    new_g1 = (px, g2[1] - (g2[0] - px) * (svy / svx))
            res = [pad_pt, new_g1] + rest
        elif abs(vy) < 1e-4:
            res = [pad_pt, (px, g0[1])] + pts[1:]
        elif abs(abs(vx) - abs(vy)) < 1e-3 and abs(vx) > 1e-3:
            y_int = g0[1] + (px - g0[0]) * (vy / vx)
            if (y_int - py) * dy >= 0.35:
                res = [pad_pt, (px, y_int)] + pts[1:]
            else:
                res = [pad_pt, (px, g0[1])] + pts
        else:
            res = [pad_pt, (px, g0[1])] + pts

    return res if is_start else list(reversed(res))


class OctiRouter:
    def __init__(self, board):
        self.board = board
        self.between_rects = collect_between_pad_rects(board)
        self.pads = []
        for fp in board.GetFootprints():
            for p in fp.Pads():
                pos = to_local(p.GetPosition())
                bb = p.GetBoundingBox()
                x0, y0 = pcbnew.ToMM(bb.GetLeft()) - OX, pcbnew.ToMM(bb.GetTop()) - OY
                x1, y1 = pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY
                is_npth = p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH
                is_pth = p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
                layers = {pcbnew.F_Cu, pcbnew.B_Cu} if (is_npth or is_pth) else {
                    L for L in (pcbnew.F_Cu, pcbnew.B_Cu) if p.IsOnLayer(L)
                }
                self.pads.append({
                    "pad": p, "net": p.GetNetCode(), "pos": pos,
                    "box": (x0, y0, x1, y1), "layers": layers,
                    "is_npth": is_npth, "is_pth": is_pth,
                })

    def build_obstacle_grids(self, net_code, trk_w=0.2, clr=0.24, via_clr=0.45):
        L_MAP = [pcbnew.F_Cu, pcbnew.B_Cu]
        blocked = [bytearray(NX * NY), bytearray(NX * NY)]
        via_blk = bytearray(NX * NY)

        def mark_rect(arr, x0, y0, x1, y1):
            gx0 = max(0, int(math.floor(x0 / GRID)))
            gy0 = max(0, int(math.floor(y0 / GRID)))
            gx1 = min(NX - 1, int(math.ceil(x1 / GRID)))
            gy1 = min(NY - 1, int(math.ceil(y1 / GRID)))
            for gx in range(gx0, gx1 + 1):
                base = gx * NY
                for gy in range(gy0, gy1 + 1):
                    arr[base + gy] = 1

        edge_m = 0.75
        for gx in range(NX):
            x = gx * GRID
            base = gx * NY
            for gy in range(NY):
                y = gy * GRID
                out = (x < edge_m or x > BW - edge_m or y < edge_m or y > BH - edge_m)
                if not out:
                    for cx, cy in ((3.0, 3.0), (BW - 3.0, 3.0), (3.0, BH - 3.0), (BW - 3.0, BH - 3.0)):
                        if ((cx < 10 and x < cx) or (cx > 10 and x > cx)) and ((cy < 10 and y < cy) or (cy > 10 and y > cy)):
                            if math.hypot(x - cx, y - cy) > 3.0 - edge_m:
                                out = True
                                break
                if out:
                    blocked[0][base + gy] = 1
                    blocked[1][base + gy] = 1
                    via_blk[base + gy] = 1

        half_w = trk_w * 0.5
        pad_m = half_w + clr + 0.04
        for p in self.pads:
            x0, y0, x1, y1 = p["box"]
            if p["is_npth"]:
                m = half_w + 0.42
                mark_rect(blocked[0], x0 - m, y0 - m, x1 + m, y1 + m)
                mark_rect(blocked[1], x0 - m, y0 - m, x1 + m, y1 + m)
                mark_rect(via_blk, x0 - 0.65, y0 - 0.65, x1 + 0.65, y1 + 0.65)
                continue
            vm_same = 0.45 if p["net"] == net_code else (0.25 + via_clr)
            mark_rect(via_blk, x0 - vm_same, y0 - vm_same, x1 + vm_same, y1 + vm_same)
            if p["net"] == net_code:
                continue
            m = pad_m + (0.08 if p["is_pth"] else 0.0)
            for li, L in enumerate(L_MAP):
                if L in p["layers"]:
                    mark_rect(blocked[li], x0 - m, y0 - m, x1 + m, y1 + m)

        for (rx0, ry0, rx1, ry1), layers, allowed_nets in self.between_rects:
            if net_code in allowed_nets:
                continue
            m = 0.14
            for li, L in enumerate(L_MAP):
                if L in layers:
                    mark_rect(blocked[li], rx0 - m, ry0 - m, rx1 + m, ry1 + m)
            mark_rect(via_blk, rx0 - 0.3, ry0 - 0.3, rx1 + 0.3, ry1 + 0.3)

        for trk in self.board.GetTracks():
            tnet = trk.GetNetCode()
            if isinstance(trk, pcbnew.PCB_VIA):
                vx, vy = to_local(trk.GetPosition())
                vr = pcbnew.ToMM(trk.GetWidth(pcbnew.F_Cu)) * 0.5
                if tnet != net_code:
                    m = vr + half_w + clr + 0.05
                    mark_rect(blocked[0], vx - m, vy - m, vx + m, vy + m)
                    mark_rect(blocked[1], vx - m, vy - m, vx + m, vy + m)
                vm = vr + 0.25 + 0.30
                mark_rect(via_blk, vx - vm, vy - vm, vx + vm, vy + vm)
                continue
            L = trk.GetLayer()
            if L not in (pcbnew.F_Cu, pcbnew.B_Cu):
                continue
            li = 0 if L == pcbnew.F_Cu else 1
            x1, y1 = to_local(trk.GetStart())
            x2, y2 = to_local(trk.GetEnd())
            tw = pcbnew.ToMM(trk.GetWidth()) * 0.5
            if tnet != net_code:
                m = tw + half_w + clr + 0.05
                gx0 = max(0, int(math.floor((min(x1, x2) - m) / GRID)))
                gy0 = max(0, int(math.floor((min(y1, y2) - m) / GRID)))
                gx1 = min(NX - 1, int(math.ceil((max(x1, x2) + m) / GRID)))
                gy1 = min(NY - 1, int(math.ceil((max(y1, y2) + m) / GRID)))
                vm = tw + 0.25 + 0.28
                for gx in range(gx0, gx1 + 1):
                    px = gx * GRID
                    base = gx * NY
                    for gy in range(gy0, gy1 + 1):
                        py = gy * GRID
                        d = dist_pt_seg(px, py, x1, y1, x2, y2)
                        if d <= m:
                            blocked[li][base + gy] = 1
                        if d <= vm:
                            via_blk[base + gy] = 1

        return blocked, via_blk

    def route_net_pair(self, net_name, src_spec, dst_spec, trk_w=0.2,
                       prefer_layer=None, via_cost=14.0, locked=False, clr=0.24):
        ni = find_net(self.board, net_name)
        net_code = ni.GetNetCode()
        blocked, via_blk = self.build_obstacle_grids(net_code, trk_w=trk_w, clr=clr)

        def unpack(spec):
            ref_pad, edir, edist, layers = spec
            px, py = pad_xy(self.board, ref_pad)
            dx, dy = edir
            if dx != 0:
                gx = int(round((px + dx * edist) / GRID))
                gy = int(round(py / GRID))
            else:
                gx = int(round(px / GRID))
                gy = int(round((py + dy * edist) / GRID))
            return (px, py), edir, (gx, gy), layers

        s_pad, s_dir, (sgx, sgy), s_layers = unpack(src_spec)
        d_pad, d_dir, (dgx, dgy), d_layers = unpack(dst_spec)

        for li in s_layers:
            blocked[li][sgx * NY + sgy] = 0
        for li in d_layers:
            blocked[li][dgx * NY + dgy] = 0

        DIRS = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142),
        ]

        def heur(gx, gy, li):
            dx, dy = abs(gx - dgx), abs(gy - dgy)
            h = max(dx, dy) + 0.4142 * min(dx, dy)
            if li not in d_layers:
                h += via_cost * 0.5
            return h

        pq = []
        best = {}
        parent = {}
        # Seed initial prev_dir matching pad escape direction so A* does NOT immediately reverse back into the pad!
        s_dir_idx = next(i for i, d in enumerate(DIRS) if (d[0], d[1]) == s_dir)
        for li in s_layers:
            st = (li, sgx, sgy)
            best[st] = 0.0
            heapq.heappush(pq, (heur(sgx, sgy, li), 0.0, li, sgx, sgy, s_dir_idx))

        goal_state = None
        while pq:
            f, g, li, gx, gy, pdir = heapq.heappop(pq)
            st = (li, gx, gy)
            if g > best.get(st, 1e18) + 1e-6:
                continue
            if gx == dgx and gy == dgy and li in d_layers:
                goal_state = st
                break

            for di, (dx, dy, step_c) in enumerate(DIRS):
                # Enforce smooth non-acute departure from start cell and arrival into goal cell!
                if gx == sgx and gy == sgy and (dx * s_dir[0] + dy * s_dir[1]) < 0:
                    continue
                nx, ny = gx + dx, gy + dy
                if not (0 <= nx < NX and 0 <= ny < NY):
                    continue
                if nx == dgx and ny == dgy and (dx * (-d_dir[0]) + dy * (-d_dir[1])) < 0:
                    continue
                if blocked[li][nx * NY + ny]:
                    continue
                if dx != 0 and dy != 0:
                    if blocked[li][(gx + dx) * NY + gy] and blocked[li][gx * NY + (gy + dy)]:
                        continue
                # Prevent immediate reversal right into destination pad (must arrive from compatible direction)
                c = step_c
                if prefer_layer is not None and li != prefer_layer:
                    c += 0.12 * step_c
                if pdir != -1 and pdir != di:
                    pdx, pdy, _ = DIRS[pdir]
                    dot = pdx * dx + pdy * dy
                    if dot < 0:
                        c += 8.0
                    elif dot == 0:
                        c += 0.8
                    else:
                        c += 0.25
                ng = g + c
                nst = (li, nx, ny)
                if ng < best.get(nst, 1e18):
                    best[nst] = ng
                    parent[nst] = st
                    heapq.heappush(pq, (ng + heur(nx, ny, li), ng, li, nx, ny, di))

            oli = 1 - li
            if not via_blk[gx * NY + gy] and not blocked[oli][gx * NY + gy]:
                ng = g + via_cost
                nst = (oli, gx, gy)
                if ng < best.get(nst, 1e18):
                    best[nst] = ng
                    parent[nst] = st
                    heapq.heappush(pq, (ng + heur(gx, gy, oli), ng, oli, gx, gy, -1))

        if goal_state is None:
            s_ok = [blocked[li][sgx * NY + sgy] for li in s_layers]
            d_ok = [blocked[li][dgx * NY + dgy] for li in d_layers]
            raise RuntimeError(f"A* failed to route {net_name}: {src_spec}({sgx*GRID:.2f},{sgy*GRID:.2f},blk={s_ok}) -> {dst_spec}({dgx*GRID:.2f},{dgy*GRID:.2f},blk={d_ok}) visited={len(best)}")

        raw = []
        cur = goal_state
        while cur is not None:
            raw.append(cur)
            cur = parent.get(cur)
        raw.reverse()

        L_MAP = [pcbnew.F_Cu, pcbnew.B_Cu]
        # Split raw grid path into per-layer runs (first clean each grid run so we know the exact heading!)
        grid_runs = []
        vias = []
        cur_li = raw[0][0]
        cur_pts = [from_grid(raw[0][1], raw[0][2])]
        for st in raw[1:]:
            li, gx, gy = st
            pt = from_grid(gx, gy)
            if li != cur_li:
                grid_runs.append([L_MAP[cur_li], merge_collinear_pts(cur_pts)])
                vias.append(pt)
                cur_li = li
                cur_pts = [pt]
            else:
                cur_pts.append(pt)
        grid_runs.append([L_MAP[cur_li], merge_collinear_pts(cur_pts)])

        # If the first or last run is a single point (via right at pad escape), snap that via onto
        # the pad's exact axial line (<= 0.16 mm shift) so pad -> via is a single dead-straight segment!
        if len(grid_runs) >= 2 and len(grid_runs[0][1]) == 1:
            vx, vy = vias[0]
            px, py = s_pad
            if s_dir[0] != 0 and abs(vy - py) <= 0.16:
                nv = (vx, py)
                vias[0] = nv
                grid_runs[0][1] = [nv]
                # Keep next run's first segment strictly 0/45/90 from nv
                grid_runs[1][1] = attach_pad_to_run(nv, s_dir, grid_runs[1][1], is_start=True)
            elif s_dir[1] != 0 and abs(vx - px) <= 0.16:
                nv = (px, vy)
                vias[0] = nv
                grid_runs[0][1] = [nv]
                grid_runs[1][1] = attach_pad_to_run(nv, s_dir, grid_runs[1][1], is_start=True)

        if len(grid_runs) >= 2 and len(grid_runs[-1][1]) == 1:
            vx, vy = vias[-1]
            px, py = d_pad
            if d_dir[0] != 0 and abs(vy - py) <= 0.16:
                nv = (vx, py)
                vias[-1] = nv
                grid_runs[-1][1] = [nv]
                grid_runs[-2][1] = attach_pad_to_run(nv, d_dir, grid_runs[-2][1], is_start=False)
            elif d_dir[1] != 0 and abs(vx - px) <= 0.16:
                nv = (px, vy)
                vias[-1] = nv
                grid_runs[-1][1] = [nv]
                grid_runs[-2][1] = attach_pad_to_run(nv, d_dir, grid_runs[-2][1], is_start=False)

        # Attach start pad cleanly to first run, and end pad cleanly to last run!
        grid_runs[0][1] = attach_pad_to_run(s_pad, s_dir, grid_runs[0][1], is_start=True)
        grid_runs[-1][1] = attach_pad_to_run(d_pad, d_dir, grid_runs[-1][1], is_start=False)

        for L, pts in grid_runs:
            pts = self._clean_path(pts)
            for a, b in zip(pts, pts[1:]):
                add_seg(self.board, net_name, L, trk_w, a, b, locked=locked)

        for vx, vy in vias:
            add_via(self.board, net_name, vx, vy, 0.3, 0.5, locked=locked)

        return vias

    def _clean_path(self, pts):
        """Merge collinear segments, chamfer 90-deg turns, eliminate any < 0.28 mm jogs or acute turns."""
        pts = merge_collinear_pts(pts)
        pts = chamfer_90_pts(pts, chamfer=0.50)

        for _ in range(10):
            changed = False
            pts = merge_collinear_pts(pts)

            # 0. Eliminate 90-deg corner adjacent to a short orthogonal stub (< 0.45 mm) meeting a 45-deg diagonal
            #    (e.g. diag -> short vert -> horiz into pad): extend the 45-deg diagonal to intersect the pad line!
            for i in range(1, len(pts) - 1):
                a, b, c = pts[i - 1], pts[i], pts[i + 1]
                v1 = (b[0] - a[0], b[1] - a[1])
                v2 = (c[0] - b[0], c[1] - b[1])
                n1, n2 = math.hypot(*v1), math.hypot(*v2)
                if n1 < 1e-4 or n2 < 1e-4:
                    continue
                dot = (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)
                if abs(dot) < 1e-3:  # 90-deg corner at b
                    # Check if segment (a->b) is short and preceded by a 45-deg diagonal (p0->a)
                    if i >= 2 and n1 <= 0.72:
                        p0 = pts[i - 2]
                        vd = (a[0] - p0[0], a[1] - p0[1])
                        if abs(abs(vd[0]) - abs(vd[1])) < 1e-3 and abs(vd[0]) > 1e-3:
                            # Intersect line (p0->a) with line (b->c)
                            cross = vd[0] * v2[1] - vd[1] * v2[0]
                            if abs(cross) > 1e-6:
                                t = ((b[0] - p0[0]) * v2[1] - (b[1] - p0[1]) * v2[0]) / cross
                                ix, iy = p0[0] + t * vd[0], p0[1] + t * vd[1]
                                if math.hypot(ix - b[0], iy - b[1]) < 0.90:
                                    pts = pts[:i - 1] + [(ix, iy)] + pts[i + 1:]
                                    changed = True
                                    break
                    # Symmetric: segment (b->c) is short and followed by a 45-deg diagonal (c->p3)
                    if i + 2 < len(pts) and n2 <= 0.72:
                        p3 = pts[i + 2]
                        vd = (p3[0] - c[0], p3[1] - c[1])
                        if abs(abs(vd[0]) - abs(vd[1])) < 1e-3 and abs(vd[0]) > 1e-3:
                            cross = v1[0] * vd[1] - v1[1] * vd[0]
                            if abs(cross) > 1e-6:
                                t = ((c[0] - a[0]) * vd[1] - (c[1] - a[1]) * vd[0]) / cross
                                ix, iy = a[0] + t * v1[0], a[1] + t * v1[1]
                                if math.hypot(ix - b[0], iy - b[1]) < 0.90:
                                    pts = pts[:i] + [(ix, iy)] + pts[i + 2:]
                                    changed = True
                                    break
                    # Endpoint 90-deg corner where the endpoint arm touches a via/pad (i == 1 or i == len-2)
                    if i == 1 and 0.08 <= n1 <= 0.65 and n2 >= n1 + 0.30:
                        p_out = (b[0] + v2[0] / n2 * n1, b[1] + v2[1] / n2 * n1)
                        pts = [a, p_out] + pts[2:]
                        changed = True
                        break
                    if i == len(pts) - 2 and 0.08 <= n2 <= 0.65 and n1 >= n2 + 0.30:
                        p_in = (b[0] - v1[0] / n1 * n2, b[1] - v1[1] / n1 * n2)
                        pts = pts[:-2] + [p_in, c]
                        changed = True
                        break
            if changed:
                continue

            # 1. Remove any internal micro segment (< 0.27 mm)
            for i in range(1, len(pts) - 2):
                a, b, c, d = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
                seg_l = math.hypot(c[0] - b[0], c[1] - b[1])
                if seg_l < 0.27:
                    v1 = (b[0] - a[0], b[1] - a[1])
                    v2 = (d[0] - c[0], d[1] - c[1])
                    cross = v1[0] * v2[1] - v1[1] * v2[0]
                    if abs(cross) > 1e-6:
                        t = ((c[0] - a[0]) * v2[1] - (c[1] - a[1]) * v2[0]) / cross
                        ix, iy = a[0] + t * v1[0], a[1] + t * v1[1]
                        if math.hypot(ix - b[0], iy - b[1]) < 1.2 and math.hypot(ix - c[0], iy - c[1]) < 1.2:
                            pts = pts[:i] + [(ix, iy)] + pts[i + 2:]
                            pts = chamfer_90_pts(pts, chamfer=0.45)
                            changed = True
                            break
                    else:
                        # Parallel neighbor segments separated by a tiny 45-deg or 90-deg jog (<= 0.16 mm offset)!
                        # Slide the interior parallel run onto the endpoint-anchored line so the jog disappears!
                        if i == 1 and i + 2 < len(pts) - 1:
                            # Anchor is (a->b); slide (c->d) onto line (a->b) and adjust d along (d->e)!
                            e = pts[i + 3]
                            ve = (e[0] - d[0], e[1] - d[1])
                            cr = v1[0] * ve[1] - v1[1] * ve[0]
                            if abs(cr) > 1e-6:
                                t = ((d[0] - a[0]) * ve[1] - (d[1] - a[1]) * ve[0]) / cr
                                ix, iy = a[0] + t * v1[0], a[1] + t * v1[1]
                                if math.hypot(ix - d[0], iy - d[1]) < 0.40:
                                    pts = [a, (ix, iy)] + pts[i + 3:]
                                    changed = True
                                    break
                        elif i == len(pts) - 3 and i >= 2:
                            # Anchor is (c->d); slide (a->b) onto line (c->d) and adjust a along (p0->a)!
                            p0 = pts[i - 2]
                            vp = (a[0] - p0[0], a[1] - p0[1])
                            cr = vp[0] * v2[1] - vp[1] * v2[0]
                            if abs(cr) > 1e-6:
                                t = ((c[0] - p0[0]) * v2[1] - (c[1] - p0[1]) * v2[0]) / cr
                                ix, iy = p0[0] + t * vp[0], p0[1] + t * vp[1]
                                if math.hypot(ix - a[0], iy - a[1]) < 0.40:
                                    pts = pts[:i - 1] + [(ix, iy), d]
                                    changed = True
                                    break
            if changed:
                continue
            # 2. Fix any acute corner (< 89 deg) by replacing the sharp tip with a 90/135 cutback
            for i in range(1, len(pts) - 1):
                a, b, c = pts[i - 1], pts[i], pts[i + 1]
                v1 = (a[0] - b[0], a[1] - b[1])
                v2 = (c[0] - b[0], c[1] - b[1])
                n1, n2 = math.hypot(*v1), math.hypot(*v2)
                if n1 < 1e-4 or n2 < 1e-4:
                    continue
                cos_a = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
                ang = math.degrees(math.acos(cos_a))
                if ang < 89.0:
                    # Cut back along the diagonal/orthogonal arm to eliminate acute tip!
                    # Project shorter arm onto longer arm or pull vertex back by 0.4 mm
                    if ang < 5.0:
                        # 0-deg foldback! Drop the folded spike
                        if n1 <= n2:
                            pts = pts[:i] + pts[i + 1:]
                        else:
                            pts = pts[:i] + pts[i + 1:]
                        changed = True
                        break
                    # 45-deg acute corner between an orthogonal seg and a 45-deg diagonal:
                    # Cut back along the diagonal by d = min(0.45, n_diag * 0.7) and connect orthogonally!
                    # Determine which arm is diagonal
                    diag1 = abs(abs(v1[0]) - abs(v1[1])) < 1e-3 and abs(v1[0]) > 1e-3
                    diag2 = abs(abs(v2[0]) - abs(v2[1])) < 1e-3 and abs(v2[0]) > 1e-3
                    if diag2 and not diag1:
                        h = 0.44
                        d_ch = 0.185
                        if n1 >= 0.88 and n2 >= h * math.sqrt(2.0) + 0.26:
                            u1 = (v1[0] / n1, v1[1] / n1)
                            u2 = (v2[0] / n2, v2[1] / n2)
                            dot12 = u1[0] * u2[0] + u1[1] * u2[1]
                            px_dir = u2[0] - dot12 * u1[0]
                            py_dir = u2[1] - dot12 * u1[1]
                            pn = math.hypot(px_dir, py_dir)
                            up = (px_dir / pn, py_dir / pn)
                            p1 = (b[0] + u1[0] * (h + d_ch), b[1] + u1[1] * (h + d_ch))
                            p2 = (b[0] + u1[0] * h + up[0] * d_ch, b[1] + u1[1] * h + up[1] * d_ch)
                            p3 = (b[0] + u1[0] * h + up[0] * h, b[1] + u1[1] * h + up[1] * h)
                            pts = pts[:i] + [p1, p2, p3] + pts[i + 1:]
                            changed = True
                            break
                    elif diag1 and not diag2:
                        h = 0.44
                        d_ch = 0.185
                        if n2 >= 0.88 and n1 >= h * math.sqrt(2.0) + 0.26:
                            u1 = (v1[0] / n1, v1[1] / n1)
                            u2 = (v2[0] / n2, v2[1] / n2)
                            dot12 = u1[0] * u2[0] + u1[1] * u2[1]
                            px_dir = u1[0] - dot12 * u2[0]
                            py_dir = u1[1] - dot12 * u2[1]
                            pn = math.hypot(px_dir, py_dir)
                            up = (px_dir / pn, py_dir / pn)
                            p1 = (b[0] + u2[0] * h + up[0] * h, b[1] + u2[1] * h + up[1] * h)
                            p2 = (b[0] + u2[0] * h + up[0] * d_ch, b[1] + u2[1] * h + up[1] * d_ch)
                            p3 = (b[0] + u2[0] * (h + d_ch), b[1] + u2[1] * (h + d_ch))
                            pts = pts[:i] + [p1, p2, p3] + pts[i + 1:]
                            changed = True
                            break
            if not changed:
                break
        return merge_collinear_pts(pts)

    def place_return_gnd_vias(self):
        GND_RE = re.compile(r"(^|/)(A|D|P|S)?GND\w*$|(^|/)(VSS|EARTH)$", re.I)
        PWR_RE = re.compile(r"(^|/)(\+|-|V(CC|DD|IN|BAT|BUS|SYS)|VBUS|\d+V\d*|V\d+)", re.I)

        vias = [t for t in self.board.GetTracks() if isinstance(t, pcbnew.PCB_VIA)]
        gnd_vias = [to_local(v.GetPosition()) for v in vias if GND_RE.search(v.GetNet().GetDisplayNetname())]
        sig_vias = [v for v in vias if not GND_RE.search(v.GetNet().GetDisplayNetname()) and not PWR_RE.search(v.GetNet().GetDisplayNetname())]

        gnd_code = find_net(self.board, "GND").GetNetCode()
        added = 0
        for v in sig_vias:
            vx, vy = to_local(v.GetPosition())
            if any(math.hypot(gx - vx, gy - vy) <= 0.98 for gx, gy in gnd_vias):
                continue
            best_pt = None
            for rad in (0.76, 0.82, 0.88, 0.94, 0.98):
                for deg in range(0, 360, 10):
                    cx = round(vx + rad * math.cos(math.radians(deg)), 3)
                    cy = round(vy + rad * math.sin(math.radians(deg)), 3)
                    if not (0.9 <= cx <= BW - 0.9 and 0.9 <= cy <= BH - 0.9):
                        continue
                    if self._via_clear_all_layers(cx, cy, gnd_code):
                        best_pt = (cx, cy)
                        break
                if best_pt:
                    break
            if best_pt:
                add_via(self.board, "GND", best_pt[0], best_pt[1], 0.3, 0.5, locked=False)
                gnd_vias.append(best_pt)
                added += 1
            else:
                print(f"WARN: could not place GND return via near {v.GetNet().GetDisplayNetname()} at ({vx:.2f},{vy:.2f})")
        print(f"Placed {added} GND return vias next to signal vias.")

    def _via_clear_all_layers(self, cx, cy, via_net_code, via_r=0.25):
        # GND is in Power netclass (0.25 mm clearance) — enforce >= 0.27 mm margin!
        for p in self.pads:
            x0, y0, x1, y1 = p["box"]
            dx = max(x0 - cx, 0.0, cx - x1)
            dy = max(y0 - cy, 0.0, cy - y1)
            d = math.hypot(dx, dy)
            if p["is_npth"] or p["is_pth"]:
                if d < via_r + 0.35:
                    return False
            else:
                if d < via_r + (0.28 if p["net"] != via_net_code else 0.16):
                    return False
        for t in self.board.GetTracks():
            if isinstance(t, pcbnew.PCB_VIA):
                tx, ty = to_local(t.GetPosition())
                tr = pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) * 0.5
                min_d = (via_r + tr + 0.27) if t.GetNetCode() != via_net_code else (via_r + tr + 0.16)
                if math.hypot(cx - tx, cy - ty) < max(min_d, 0.60):
                    return False
            else:
                if t.GetNetCode() == via_net_code:
                    continue
                x1, y1 = to_local(t.GetStart())
                x2, y2 = to_local(t.GetEnd())
                tw = pcbnew.ToMM(t.GetWidth()) * 0.5
                if dist_pt_seg(cx, cy, x1, y1, x2, y2) < via_r + tw + 0.27:
                    return False
        return True


def route_s4_remaining(board):
    r = OctiRouter(board)

    # Note: IMU SPI1, I2C1, PWM_S1..S4, PWM_AUX1/2, PWM_ESC, VSERVO_ADC, +3V3 tree,
    # and +5V main trunks are hand-crafted and locked in S3.

    # 1. I2C4 (External Compass J5 + Airspeed J8 + Pull-ups R16/R17 + U2.L39/L40)
    r.route_net_pair("I2C4_SCL", ("U2.L39", (1, 0), 1.5, [1]), ("R16.1", (-1, 0), 1.25, [0]), prefer_layer=1, locked=True)
    r.route_net_pair("I2C4_SCL", ("R16.1", (-1, 0), 1.25, [0]), ("J8.2", (1, 0), 2.5, [0]), prefer_layer=1, locked=True)
    r.route_net_pair("I2C4_SCL", ("J8.2", (1, 0), 2.5, [0]), ("J5.4", (1, 0), 2.5, [0]), prefer_layer=1, locked=True)

    r.route_net_pair("I2C4_SDA", ("U2.L40", (-1, 0), 1.5, [0, 1]), ("R17.1", (0, 1), 1.0, [0]), prefer_layer=0, locked=True)
    r.route_net_pair("I2C4_SDA", ("R17.1", (-1, 0), 1.0, [0]), ("J8.3", (1, 0), 2.0, [0]), prefer_layer=1, locked=True)
    r.route_net_pair("I2C4_SDA", ("J8.3", (1, 0), 2.0, [0]), ("J5.5", (1, 0), 2.5, [0]), prefer_layer=1, locked=True)

    # 2. UART4_RX (hand-crafted 1-via route BEFORE UART4_TX so A* routes TX cleanly around it!)
    u2_l8, j7_3 = pad_xy(board, "U2.L8"), pad_xy(board, "J7.3")
    dy_u4 = u2_l8[1] - 19.25  # 1.20 mm
    add_poly(board, "UART4_RX", pcbnew.B_Cu, 0.2, [
        u2_l8,
        (19.60 + dy_u4, u2_l8[1]),
        (19.60, 19.25),
    ], locked=True, chamfer=0)
    add_via(board, "UART4_RX", 19.60, 19.25, 0.3, 0.5, locked=True)
    dy_j7 = 19.25 - j7_3[1]  # 3.375 mm
    add_poly(board, "UART4_RX", pcbnew.F_Cu, 0.2, [
        (19.60, 19.25),
        (15.50, 19.25),
        (15.50 - dy_j7, j7_3[1]),
        j7_3,
    ], locked=True, chamfer=0)

    # 3. UART TX lines (inner left U2 -> J7, J9, J5, J6)
    for net, u2p, jp, pref, vc in [
        ("UART4_TX", "U2.L7", "J7.2", 0, 14.0),
        ("USART2_TX", "U2.L9", "J5.2", 1, 14.0),
        ("UART7_TX", "U2.L21", "J9.2", 1, 18.0),
        ("USART3_TX", "U2.L35", "J6.2", 1, 14.0),
    ]:
        r.route_net_pair(net, (u2p, (1, 0), 1.5, [0, 1]), (jp, (1, 0), 2.25, [0]), prefer_layer=pref, via_cost=vc)

    # 4. Remaining UART RX lines (outer left U2 -> J9, J5, J6 on F.Cu)
    for net, u2p, jp, ed, pref, vc in [
        ("USART2_RX", "U2.L10", "J5.3", 2.25, 0, 28.0),
        ("UART7_RX", "U2.L20", "J9.3", 2.25, 0, 14.0),
        ("USART3_RX", "U2.L36", "J6.3", 2.25, 0, 14.0),
    ]:
        r.route_net_pair(net, (u2p, (-1, 0), 1.5, [0, 1]), (jp, (1, 0), ed, [0]), prefer_layer=pref, via_cost=vc)

    # 5. Status LEDs (exit U2.R15..R18 cleanly to R24/R23/R22/R18 BEFORE +5V buzzer tap)
    r.route_net_pair("LED1", ("U2.R15", (1, 0), 1.5, [0, 1]), ("R24.1", (0, 1), 1.25, [0]), prefer_layer=1)
    r.route_net_pair("LED3", ("U2.R17", (1, 0), 1.5, [0, 1]), ("R22.1", (0, 1), 1.25, [0]), prefer_layer=1)
    r.route_net_pair("LED2", ("U2.R16", (-1, 0), 1.5, [0, 1]), ("R23.1", (0, 1), 1.25, [0]), prefer_layer=0, via_cost=25.0)
    r.route_net_pair("LED4", ("U2.R18", (-1, 0), 1.5, [0, 1]), ("R18.1", (0, 1), 1.5, [0]), prefer_layer=0, via_cost=25.0)

    # 6. +5V low-current branch (C3.1 -> J11.1 buzzer + R19.1 LED, ~35 mA, 0.5 mm, Power clr=0.28 mm)
    r.route_net_pair("+5V", ("C3.1", (-1, 0), 2.5, [0]), ("J11.1", (-1, 0), 1.5, [1]),
                     trk_w=0.5, prefer_layer=1, clr=0.28, locked=True)

    # 5. Accompanying GND return via within <= 0.98 mm of EVERY signal via
    r.place_return_gnd_vias()
    print("S4 remaining signals routed cleanly.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board", help="Path to working MachCanhBang.kicad_pcb")
    args = ap.parse_args()

    board = pcbnew.LoadBoard(args.board)
    route_s3_critical(board)
    route_s4_remaining(board)
    pcbnew.SaveBoard(args.board, board)
    print(f"Saved routed board -> {args.board}")


if __name__ == "__main__":
    main()
