#!/usr/bin/env python3
"""
MachCanhBang Fixed-Wing Flight Controller — Step S5:
  - Solid unbroken GND plane on In1.Cu (Thermal relief, Island removal = Always)
  - Clean split +3V3 and +5V power planes on In2.Cu (non-overlapping, 1 island each)
  - Secondary GND pour on B.Cu (copper balance + EMI shielding)
  - Perimeter GND stitching vias (~5 mm pitch) + cavity guard vias around IMU/Baro
  - Enable teardrops on pads/vias + fill all zones (without calling BuildConnectivity!)
"""

import argparse
import math
import pcbnew

try:
    import wx
    _no_popup = wx.LogNull()
except Exception:
    pass

OX, OY = 105.0, 65.0
BW, BH = 86.0, 80.0
CORNER_R = 3.0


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


def rounded_rect_pts(w, h, r, inset=0.35, segs_per_corner=6):
    """Board outline polygon inset by `inset` mm (>= 0.30 mm copper-to-edge rule)."""
    ri = max(0.2, r - inset)
    pts = []
    corners = [
        (w - inset - ri, inset + ri, -90, 0),
        (w - inset - ri, h - inset - ri, 0, 90),
        (inset + ri, h - inset - ri, 90, 180),
        (inset + ri, inset + ri, 180, 270),
    ]
    for cx, cy, a0, a1 in corners:
        for k in range(segs_per_corner + 1):
            a = math.radians(a0 + (a1 - a0) * k / segs_per_corner)
            pts.append((cx + ri * math.cos(a), cy + ri * math.sin(a)))
    return pts


def add_zone(board, net_name, layer, poly_pts, zone_name, priority=0,
             clearance=0.25, min_thick=0.20, thermal_gap=0.25, thermal_bridge=0.35):
    z = pcbnew.ZONE(board)
    z.SetNet(find_net(board, net_name))
    z.SetLayer(layer)
    z.SetZoneName(zone_name)
    z.SetAssignedPriority(priority)
    z.SetLocalClearance(MM(clearance))
    z.SetMinThickness(MM(min_thick))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(MM(thermal_gap))
    z.SetThermalReliefSpokeWidth(MM(thermal_bridge))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.SetHatchStyle(pcbnew.ZONE_FILL_MODE_POLYGONS)

    # Edit outline in place (per kicad_traps.md: NEVER call SetOutline with a new SHAPE_POLY_SET!)
    o = z.Outline()
    o.RemoveAllContours()
    o.NewOutline()
    for x, y in poly_pts:
        o.Append(MM(OX + x), MM(OY + y))

    board.Add(z)
    return z


def dist_pt_seg(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def collect_obstacles(board):
    pads = []
    for fp in board.GetFootprints():
        for p in fp.Pads():
            bb = p.GetBoundingBox()
            pads.append((
                pcbnew.ToMM(bb.GetLeft()) - OX,
                pcbnew.ToMM(bb.GetTop()) - OY,
                pcbnew.ToMM(bb.GetRight()) - OX,
                pcbnew.ToMM(bb.GetBottom()) - OY,
                p.GetAttribute() in (pcbnew.PAD_ATTRIB_NPTH, pcbnew.PAD_ATTRIB_PTH),
                p.GetNetCode(),
            ))
    return pads


def via_is_clear(board, pads, cx, cy, gnd_code, via_r=0.25):
    # Keep >= 0.85 mm inside board edges and rounded corners
    if cx < 0.85 or cx > BW - 0.85 or cy < 0.85 or cy > BH - 0.85:
        return False
    for rcx, rcy in ((3.0, 3.0), (BW - 3.0, 3.0), (3.0, BH - 3.0), (BW - 3.0, BH - 3.0)):
        if ((rcx < 10 and cx < rcx) or (rcx > 10 and cx > rcx)) and ((rcy < 10 and cy < rcy) or (rcy > 10 and cy > rcy)):
            if math.hypot(cx - rcx, cy - rcy) > 3.0 - 0.85:
                return False

    for x0, y0, x1, y1, is_hole, pnet in pads:
        dx = max(x0 - cx, 0.0, cx - x1)
        dy = max(y0 - cy, 0.0, cy - y1)
        d = math.hypot(dx, dy)
        if is_hole:
            if d < via_r + 0.45:
                return False
        else:
            if d < via_r + (0.35 if pnet != gnd_code else 0.25):
                return False

    for t in board.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA):
            tx, ty = to_local(t.GetPosition())
            tr = pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) * 0.5
            # Keep stitching vias well spaced from other vias (>= 0.85 mm from signal/power, >= 1.5 mm from other GND)
            min_d = 1.6 if t.GetNetCode() == gnd_code else (via_r + tr + 0.35)
            if math.hypot(cx - tx, cy - ty) < min_d:
                return False
        else:
            if t.GetNetCode() == gnd_code:
                continue
            x1, y1 = to_local(t.GetStart())
            x2, y2 = to_local(t.GetEnd())
            tw = pcbnew.ToMM(t.GetWidth()) * 0.5
            if dist_pt_seg(cx, cy, x1, y1, x2, y2) < via_r + tw + 0.32:
                return False
    return True


def add_gnd_stitching_vias(board):
    gnd_ni = find_net(board, "GND")
    gnd_code = gnd_ni.GetNetCode()
    pads = collect_obstacles(board)

    candidates = []
    # 1. Perimeter stitching (~5 mm pitch, inset 1.2 mm from board edge, skipping corner mounting holes)
    step = 5.0
    x = 9.0
    while x <= BW - 9.0:
        candidates.append((x, 1.2))
        candidates.append((x, BH - 1.2))
        x += step
    y = 9.0
    while y <= BH - 9.0:
        candidates.append((1.2, y))
        candidates.append((BW - 1.2, y))
        y += step

    # 2. Internal GND stitching grid in open areas (around cavity & under U1/U3, ~10 mm pitch)
    for gx in (31.0, 38.0, 44.0, 52.0, 15.0, 72.0):
        for gy in (12.0, 22.0, 34.0, 46.0, 56.0, 68.0, 75.5):
            candidates.append((gx, gy))

    new_vias = []
    for cx, cy in candidates:
        placed = False
        # Try exact candidate, then small radial nudges if obstructed
        for dx, dy in ((0, 0), (0, 0.5), (0, -0.5), (0.5, 0), (-0.5, 0), (0, 1.0), (0, -1.0), (1.0, 0), (-1.0, 0)):
            tx, ty = round(cx + dx, 2), round(cy + dy, 2)
            if via_is_clear(board, pads, tx, ty, gnd_code):
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(BPT(tx, ty))
                v.SetDrill(MM(0.3))
                v.SetWidth(MM(0.5))
                v.SetViaType(pcbnew.VIATYPE_THROUGH)
                v.SetNet(gnd_ni)
                board.Add(v)
                new_vias.append(v)
                placed = True
                break
    print(f"Added {len(new_vias)} GND stitching vias.")
    return new_vias


def enable_teardrops(board):
    """Enable teardrops on all non-NPTH pads and vias (KiCad 10)."""
    n_pads = 0
    for fp in board.GetFootprints():
        for p in fp.Pads():
            if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH:
                p.SetTeardropsEnabled(True)
                n_pads += 1
    n_vias = 0
    for t in board.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA) and hasattr(t, "SetTeardropsEnabled"):
            t.SetTeardropsEnabled(True)
            n_vias += 1
    print(f"Enabled teardrop flag on {n_pads} pads and {n_vias} vias.")


def apply_s5(board):
    # Remove any existing copper zones cleanly (keep wrappers alive until end!)
    old_zones = [z for z in board.Zones() if not z.GetIsRuleArea()]
    for z in old_zones:
        board.Remove(z)

    # 1. In1.Cu: 100% solid unbroken GND plane
    board_poly = rounded_rect_pts(BW, BH, CORNER_R, inset=0.35)
    add_zone(board, "GND", pcbnew.In1_Cu, board_poly, "GND_IN1", priority=0,
             clearance=0.25, thermal_gap=0.25, thermal_bridge=0.35)

    # 2. In2.Cu: Clean non-overlapping +3V3 and +5V power planes
    #    +3V3: center rectangle covering U2.L41/L42/S8, U1.1/C1, U3.1/U3.6/C2, R16/R17 via, R14/R15/R21 feed via
    p3v3_poly = [
        (16.0, 10.2),
        (54.6, 10.2),
        (54.6, 68.5),
        (16.0, 68.5),
    ]
    add_zone(board, "+3V3", pcbnew.In2_Cu, p3v3_poly, "PWR_3V3_IN2", priority=1,
             clearance=0.25, thermal_gap=0.25, thermal_bridge=0.35)

    #    +5V: contiguous U-shape wrapping left comms edge (J5..J9), bottom bridge (below U2.NPTH & clear of H3),
    #         and right power/MCU/buzzer/LED rail (U2.R41/R42, D1, C3, C4, J11.1, R19.1)
    p5v_poly = [
        (3.5, 15.0),
        (14.5, 15.0),
        (14.5, 73.6),
        (55.6, 73.6),
        (55.6, 10.0),
        (74.5, 10.0),
        (74.5, 78.2),
        (7.5, 78.2),
        (7.5, 71.5),
        (3.5, 71.5),
    ]
    add_zone(board, "+5V", pcbnew.In2_Cu, p5v_poly, "PWR_5V_IN2", priority=1,
             clearance=0.25, thermal_gap=0.25, thermal_bridge=0.35)

    # 3. B.Cu: Secondary GND pour (copper symmetry + EMI shield)
    add_zone(board, "GND", pcbnew.B_Cu, board_poly, "GND_BCU", priority=0,
             clearance=0.25, thermal_gap=0.25, thermal_bridge=0.35)

    # 4. Perimeter & internal GND stitching vias
    new_vias = add_gnd_stitching_vias(board)

    # 5. Enable teardrops
    enable_teardrops(board)

    # 6. Refill all zones cleanly (UnFill -> Fill, NEVER BuildConnectivity per kicad_traps.md!)
    for z in board.Zones():
        z.UnFill()
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())

    # 7. Assert every new stitching via kept GND net
    gnd_code = find_net(board, "GND").GetNetCode()
    for v in new_vias:
        assert v.GetNetCode() == gnd_code, f"Stitching via net changed to {v.GetNetname()}!"
    print("S5 zones filled and verified (all stitching vias confirmed GND).")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("board", help="Path to working MachCanhBang.kicad_pcb")
    args = ap.parse_args()
    board = pcbnew.LoadBoard(args.board)
    apply_s5(board)
    pcbnew.SaveBoard(args.board, board)
    print(f"Saved zoned board -> {args.board}")


if __name__ == "__main__":
    main()
