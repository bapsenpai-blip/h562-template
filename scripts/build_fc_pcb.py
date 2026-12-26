#!/usr/bin/env python3
"""
Master reproducible PCB build pipeline for MachCanhBang FC (S1 -> S6).
Runs cleanly inside --work-dir without touching open KiCad project files.
"""
import argparse
import os
import shutil
import subprocess
import sys

SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
SKILL_SCRIPTS = "/home/jangcena/.gemini/config/skills/kicad-pcb-layout/scripts"
CFG_DIR = "/tmp/kicad-cfg"


def run(cmd, env):
    print(">>", " ".join(cmd))
    subprocess.run(cmd, env=env, check=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--work-dir", default="/tmp/fc-work")
    args = ap.parse_args()

    env = os.environ.copy()
    env["XDG_CONFIG_HOME"] = CFG_DIR
    env["KICAD_CLI"] = "/usr/bin/kicad-cli"

    pcb = os.path.join(args.work_dir, "MachCanhBang.kicad_pcb")
    pro = os.path.join(args.work_dir, "MachCanhBang.kicad_pro")
    pro_bak = os.path.join(args.work_dir, "MachCanhBang.kicad_pro.ref")

    # S1 + S2: Setup + Placement (creates board + .kicad_pro + netlist.xml)
    run([sys.executable, os.path.join(SCRIPTS_DIR, "pcb_setup_and_place.py"), "--work-dir", args.work_dir], env)

    # Apply JLC 4-layer floor rules into .kicad_pro and .kicad_dru
    run([sys.executable, os.path.join(SKILL_SCRIPTS, "jlc_rules.py"), "apply", pcb], env)
    shutil.copy2(pro, pro_bak)

    # S3 + S4: Critical & remaining routing + return GND vias
    run([sys.executable, os.path.join(SCRIPTS_DIR, "route_s3_s4.py"), pcb], env)

    # S5: Solid In1.Cu GND, split In2.Cu +5V/+3V3, B.Cu GND pour, stitching vias, teardrops
    run([sys.executable, os.path.join(SCRIPTS_DIR, "zones_s5.py"), pcb], env)

    # S6: Silkscreen polish (58 refs + pinout legends + FWD arrow)
    run([sys.executable, os.path.join(SCRIPTS_DIR, "silkscreen_s6.py"), pcb], env)

    # Verify .kicad_pro did not silently reset (kicad_traps.md!)
    with open(pro, "rb") as f1, open(pro_bak, "rb") as f2:
        assert f1.read() == f2.read(), ".kicad_pro changed unexpectedly during routing!"
    print("Verified .kicad_pro unchanged (hash intact).")


if __name__ == "__main__":
    main()
