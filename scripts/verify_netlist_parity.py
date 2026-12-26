#!/usr/bin/env python3
"""
Pad-by-pad schematic XML netlist vs KiCad PCB net comparison.
Proves 0 pads on the wrong net independently of kicad-cli --schematic-parity.
"""
import argparse
import sys
import xml.etree.ElementTree as ET
import pcbnew

try:
    import wx
    _no_popup = wx.LogNull()
except Exception:
    pass


def norm(n):
    if not n:
        return ""
    return n.lstrip("/")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("netlist_xml", help="kicad-cli sch export netlist --format kicadxml output")
    ap.add_argument("board_pcb", help="KiCad .kicad_pcb file")
    args = ap.parse_args()

    tree = ET.parse(args.netlist_xml)
    root = tree.getroot()
    sch_pads = {}
    for net_el in root.findall("./nets/net"):
        nname = norm(net_el.attrib["name"])
        for nd in net_el.findall("node"):
            sch_pads[(nd.attrib["ref"], nd.attrib["pin"])] = nname

    board = pcbnew.LoadBoard(args.board_pcb)
    pcb_pads = {}
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for p in fp.Pads():
            pnum = p.GetNumber()
            if not pnum:
                continue  # NPTH / mechanical mounting holes without pin numbers
            pcb_pads[(ref, pnum)] = norm(p.GetNet().GetDisplayNetname())

    mismatches = []
    missing_in_pcb = []
    extra_in_pcb = []

    for k, snet in sorted(sch_pads.items()):
        if k not in pcb_pads:
            missing_in_pcb.append((k, snet))
        elif pcb_pads[k] != snet:
            mismatches.append((k, snet, pcb_pads[k]))

    for k, pnet in sorted(pcb_pads.items()):
        if k not in sch_pads:
            # Mechanical mounting pads (e.g. JST-GH MP pads) with empty net are expected
            if pnet:
                extra_in_pcb.append((k, pnet))

    print(f"Schematic pins checked : {len(sch_pads)}")
    print(f"PCB numbered pads      : {len(pcb_pads)}")
    print(f"Wrong-net pads         : {len(mismatches)}")
    print(f"Missing in PCB         : {len(missing_in_pcb)}")
    print(f"Extra netted in PCB    : {len(extra_in_pcb)}")
    for k, s, p in mismatches:
        print(f"  MISMATCH {k[0]}.{k[1]}: sch='{s}' vs pcb='{p}'")
    for k, s in missing_in_pcb:
        print(f"  MISSING  {k[0]}.{k[1]}: sch='{s}'")
    for k, p in extra_in_pcb:
        print(f"  EXTRA    {k[0]}.{k[1]}: pcb='{p}'")

    sys.exit(1 if (mismatches or missing_in_pcb or extra_in_pcb) else 0)


if __name__ == "__main__":
    main()
