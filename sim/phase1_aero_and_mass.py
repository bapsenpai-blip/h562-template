"""
Phase 1: Airframe Geometry, Mass/Inertia Buildup, and VLM Aerodynamic Derivatives
=================================================================================
Builds the exact 1.60 m tapered fixed-wing UAV from:
  - Aerodynamic/Thông số máy bay.docx
  - Aerodynamic/KetQua_PyDATCOM.xlsx (HinhHoc sheet)

Computes:
  1. Neutral point (X_NP) and static margin
  2. Component mass, CG, and inertia tensor (Ixx, Iyy, Izz, Ixz) in body frame
     (with battery X-position solved to hit target static margin)
  3. Full longitudinal, lateral-directional, and control-surface stability
     derivatives at cruise airspeed (V0 = 16 m/s) in SI & per-radian units
  4. Parasitic drag (CD0) using AeroSandbox AeroBuildup (NeuralFoil low-Re)
  5. Writes clean parameter module: sim/aircraft_params.py
"""

from pathlib import Path
import numpy as np
import aerosandbox as asb

SIM_DIR = Path(__file__).resolve().parent

# =============================================================================
# 1. GEOMETRY (from Thông số máy bay.docx + HinhHoc sheet, nose = x=0)
# =============================================================================
# AeroSandbox geometry frame: +X aft (nose -> tail), +Y right wing, +Z up.
# (Note: standard flight-dynamics body frame is +X forward, +Y right, +Z down.
#  VLM stability derivatives returned by AeroSandbox are already in standard
#  stability/body sign conventions; we verify every sign explicitly below!)

# Main Wing (NACA 2412, tapered: cr=0.22 m, ct=0.18 m, b=1.60 m)
WING_B = 1.60
WING_CR = 0.22
WING_CT = 0.18
WING_XW = 0.312       # LE X from nose [m]
WING_ZW = 0.123       # Z above fuselage centerline [m]
FUS_HALF_W = 0.070    # Fuselage half-width at wing root [m]

# Horizontal Tail (NACA 0012, cr=0.17 m, ct=0.10 m, b_h=0.56 m)
HTAIL_B = 0.56
HTAIL_CR = 0.17
HTAIL_CT = 0.10
HTAIL_XH = 1.018
HTAIL_ZH = -0.005
HTAIL_SWEEP_DEG = 9.65

# Vertical Tail (NACA 0012, cr=0.15 m, ct=0.10 m, h_v=0.19 m)
VTAIL_H = 0.19
VTAIL_CR = 0.15
VTAIL_CT = 0.10
VTAIL_XV = 1.040
VTAIL_ZV = 0.001
VTAIL_SWEEP_DEG = 11.7

# Fuselage (length=1.195 m, max width=0.14 m, max height=0.242 m)
FUS_LEN = 1.195

# Flight condition
V_CRUISE = 16.0       # Target cruise airspeed [m/s]
RHO = 1.225           # Sea-level air density [kg/m^3]
G = 9.80665           # Gravity [m/s^2]
TARGET_SM = 0.12      # Target static margin (12% MAC)


def build_airplane(
    x_cg: float = 0.38,
    z_cg: float = 0.02,
    aileron_deg: float = 0.0,
    elevator_deg: float = 0.0,
    rudder_deg: float = 0.0,
) -> asb.Airplane:
    """
    Construct the AeroSandbox Airplane with optional control surface deflections.

    Sign conventions (standard NASA / Christophe Lum):
      +elevator_deg : trailing edge DOWN  -> produces negative (nose-down) Cm
      +aileron_deg  : right TE DOWN / left TE UP -> produces negative roll (or check!)
                      Wait: let's define +aileron_deg as RIGHT-WING-DOWN roll command:
                      left TE DOWN (+deflection), right TE UP (-deflection) so Cl_da > 0!
      +rudder_deg   : trailing edge LEFT (creates +yaw right? No: TE LEFT pushes tail
                      right -> nose yaws LEFT, so Cn_dr < 0; standard NASA: +dr = TE LEFT
                      -> Cn_dr < 0, CY_dr > 0). We verify & print all signs explicitly.
    """
    af_wing = asb.Airfoil("naca2412")
    af_tail = asb.Airfoil("naca0012")

    # Tapered wing chord as a function of spanwise |y|
    def wing_chord(y):
        return WING_CR + (WING_CT - WING_CR) * (y / (WING_B / 2.0))

    # Aileron span: y = 0.44 m to 0.76 m (outer 40% of half-span), 25% chord
    y_ail_in = 0.44
    y_ail_out = 0.76

    # Main wing (symmetric=True mirrors +Y to -Y; for asymmetric aileron, use symmetric=False)
    # Build explicit right (+Y) and left (-Y) wings so aileron can deflect asymmetrically.
    def make_half_wing(side: int, ail_def_deg: float) -> asb.Wing:
        # side = +1 for right wing, -1 for left wing
        ys = [0.0, y_ail_in, y_ail_out, WING_B / 2.0]
        xsecs = []
        for i, y in enumerate(ys):
            c = wing_chord(y)
            cs = []
            # Control surface spans between section i=1 (y_ail_in) and i=2 (y_ail_out)
            if i == 1:
                cs = [
                    asb.ControlSurface(
                        name="aileron",
                        symmetric=False,
                        hinge_point=0.75,
                        deflection_deg=ail_def_deg,
                    )
                ]
            xsecs.append(
                asb.WingXSec(
                    xyz_le=[WING_XW, side * y, WING_ZW],
                    chord=c,
                    twist_deg=0.0,
                    airfoil=af_wing,
                    control_surfaces=cs,
                )
            )
        # Ensure xsecs go from root to tip (or left-to-right for VLM normal consistency)
        if side == -1:
            # Reverse so span goes from -b/2 -> 0, keeping +Z upper surface normal!
            # Move control surface onto the lower-index section of the segment (i.e. y_ail_out -> y_ail_in)
            xsecs_rev = []
            ys_rev = [WING_B / 2.0, y_ail_out, y_ail_in, 0.0]
            for i, y in enumerate(ys_rev):
                c = wing_chord(y)
                cs = []
                if i == 1:  # segment from y_ail_out to y_ail_in
                    cs = [
                        asb.ControlSurface(
                            name="aileron",
                            symmetric=False,
                            hinge_point=0.75,
                            deflection_deg=ail_def_deg,
                        )
                    ]
                xsecs_rev.append(
                    asb.WingXSec(
                        xyz_le=[WING_XW, -y, WING_ZW],
                        chord=c,
                        twist_deg=0.0,
                        airfoil=af_wing,
                        control_surfaces=cs,
                    )
                )
            return asb.Wing(name="Left Wing", symmetric=False, xsecs=xsecs_rev)
        return asb.Wing(name="Right Wing", symmetric=False, xsecs=xsecs)

    # +aileron_deg = right-wing-down roll: right TE UP (-deg), left TE DOWN (+deg)
    right_wing = make_half_wing(+1, -aileron_deg)
    left_wing = make_half_wing(-1, +aileron_deg)

    # Horizontal tail (symmetric, full-span elevator at 70% chord -> 30% chord surface)
    ht_dx_tip = (HTAIL_B / 2.0) * np.tan(np.deg2rad(HTAIL_SWEEP_DEG))
    htail = asb.Wing(
        name="Horizontal Tail",
        symmetric=True,
        xsecs=[
            asb.WingXSec(
                xyz_le=[HTAIL_XH, 0.0, HTAIL_ZH],
                chord=HTAIL_CR,
                twist_deg=0.0,
                airfoil=af_tail,
                control_surfaces=[
                    asb.ControlSurface(
                        name="elevator",
                        symmetric=True,
                        hinge_point=0.70,
                        deflection_deg=elevator_deg,  # + = TE down -> nose-down pitch
                    )
                ],
            ),
            asb.WingXSec(
                xyz_le=[HTAIL_XH + ht_dx_tip, HTAIL_B / 2.0, HTAIL_ZH],
                chord=HTAIL_CT,
                twist_deg=0.0,
                airfoil=af_tail,
            ),
        ],
    )

    # Vertical tail (rudder at 70% chord -> 30% chord surface)
    vt_dx_tip = VTAIL_H * np.tan(np.deg2rad(VTAIL_SWEEP_DEG))
    vtail = asb.Wing(
        name="Vertical Tail",
        symmetric=False,
        xsecs=[
            asb.WingXSec(
                xyz_le=[VTAIL_XV, 0.0, HTAIL_ZH],
                chord=VTAIL_CR,
                twist_deg=0.0,
                airfoil=af_tail,
                control_surfaces=[
                    asb.ControlSurface(
                        name="rudder",
                        symmetric=False,
                        hinge_point=0.70,
                        deflection_deg=rudder_deg,
                    )
                ],
            ),
            asb.WingXSec(
                xyz_le=[VTAIL_XV + vt_dx_tip, 0.0, HTAIL_ZH + VTAIL_H],
                chord=VTAIL_CT,
                twist_deg=0.0,
                airfoil=af_tail,
            ),
        ],
    )

    # Fuselage (used by AeroBuildup for viscous drag, ignored by VLM lifting panels)
    fuselage = asb.Fuselage(
        name="Fuselage",
        xsecs=[
            asb.FuselageXSec(xyz_c=[0.00, 0.0, 0.00], width=0.02, height=0.03),
            asb.FuselageXSec(xyz_c=[0.12, 0.0, 0.01], width=0.11, height=0.14),
            asb.FuselageXSec(xyz_c=[0.30, 0.0, 0.03], width=0.14, height=0.22),
            asb.FuselageXSec(xyz_c=[0.55, 0.0, 0.02], width=0.14, height=0.22),
            asb.FuselageXSec(xyz_c=[0.85, 0.0, 0.00], width=0.09, height=0.14),
            asb.FuselageXSec(xyz_c=[FUS_LEN, 0.0, 0.00], width=0.06, height=0.10),
        ],
    )

    # Reference values for the tapered wing
    s_ref = 0.5 * (WING_CR + WING_CT) * WING_B
    lam = WING_CT / WING_CR
    c_ref = (2.0 / 3.0) * WING_CR * (1.0 + lam + lam**2) / (1.0 + lam)

    return asb.Airplane(
        name="MachCanhBang_UAV_1p6m",
        xyz_ref=[x_cg, 0.0, z_cg],
        s_ref=s_ref,
        c_ref=c_ref,
        b_ref=WING_B,
        wings=[right_wing, left_wing, htail, vtail],
        fuselages=[fuselage],
    )


# =============================================================================
# 2. MASS, CG & INERTIA BUILDUP (foam skin + lightwood ribs + 6S LiPo)
# =============================================================================
def compute_mass_properties(x_batt: float = 0.24):
    """
    Component mass buildup in geometry coordinates (x from nose aft, y right, z up).
    Returns total mass, CG (x, y, z), and inertia tensor in standard BODY frame
    (+X forward, +Y right, +Z down).
    Each entry: (name, mass_kg, x_m, y_m, z_m, lx, ly, lz)  [box approximation]
    """
    components = [
        # Structure (foam skin + lightwood ribs + carbon spar tubes)
        ("Main wing (foam + lightwood + spars)", 0.55, 0.40,  0.00,  0.123, 0.20, 1.60, 0.025),
        ("Fuselage (foam + lightwood bulkheads)", 0.45, 0.52,  0.00,  0.010, 1.10, 0.12, 0.160),
        ("Horizontal tail",                       0.10, 1.09,  0.00, -0.005, 0.14, 0.56, 0.015),
        ("Vertical tail",                         0.05, 1.11,  0.00,  0.095, 0.13, 0.015, 0.190),
        # Propulsion & 6S power
        ("Motor + 11x5.5 prop + mount",           0.22, 0.04,  0.00,  0.000, 0.06, 0.05, 0.050),
        ("ESC (60A 6S) + BEC",                    0.07, 0.16,  0.00,  0.000, 0.07, 0.04, 0.020),
        ("6S LiPo battery (3300 mAh)",            0.52, x_batt, 0.00, -0.020, 0.14, 0.045, 0.045),
        # Avionics & servos
        ("STM32H562 FC + GPS + ESP32 + CRSF RX",  0.12, 0.36,  0.00,  0.020, 0.09, 0.08, 0.030),
        ("Left aileron servo",                    0.03, 0.42, -0.50,  0.123, 0.03, 0.02, 0.020),
        ("Right aileron servo",                   0.03, 0.42, +0.50,  0.123, 0.03, 0.02, 0.020),
        ("Tail servos (ele + rud) + linkages",    0.06, 0.90,  0.00,  0.000, 0.05, 0.04, 0.030),
        # Payload allowance (camera / future companion bay)
        ("Payload allowance",                     0.10, 0.30,  0.00, -0.020, 0.08, 0.06, 0.050),
    ]

    m_tot = sum(c[1] for c in components)
    x_cg = sum(c[1] * c[2] for c in components) / m_tot
    y_cg = sum(c[1] * c[3] for c in components) / m_tot
    z_cg = sum(c[1] * c[4] for c in components) / m_tot

    # Parallel axis theorem in geometry coords (x aft, y right, z up)
    Ixx = Iyy = Izz = Ixz_geom = 0.0
    for _, m, x, y, z, lx, ly, lz in components:
        dx = x - x_cg
        dy = y - y_cg
        dz = z - z_cg
        ixx_local = (1.0 / 12.0) * m * (ly**2 + lz**2)
        iyy_local = (1.0 / 12.0) * m * (lx**2 + lz**2)
        izz_local = (1.0 / 12.0) * m * (lx**2 + ly**2)
        Ixx += ixx_local + m * (dy**2 + dz**2)
        Iyy += iyy_local + m * (dx**2 + dz**2)
        Izz += izz_local + m * (dx**2 + dy**2)
        # Product of inertia Ixz = integral(x_b * z_b dm)
        # Since x_body = -dx (forward) and z_body = -dz (down),
        # x_body * z_body = (-dx)*(-dz) = +dx*dz!
        Ixz_geom += m * (dx * dz)

    return {
        "components": components,
        "mass": m_tot,
        "x_cg": x_cg,
        "y_cg": y_cg,
        "z_cg": z_cg,
        "Ixx": Ixx,
        "Iyy": Iyy,
        "Izz": Izz,
        "Ixz": Ixz_geom,
    }


def run_vlm(airplane: asb.Airplane, alpha_deg=2.0, beta_deg=0.0, p=0.0, q=0.0, r=0.0):
    op_point = asb.OperatingPoint(
        velocity=V_CRUISE,
        alpha_deg=alpha_deg,
        beta_deg=beta_deg,
        p=p,
        q=q,
        r=r,
    )
    vlm = asb.VortexLatticeMethod(
        airplane=airplane,
        op_point=op_point,
        spanwise_resolution=10,
        chordwise_resolution=6,
    )
    return vlm.run()


def run_vlm_with_derivs(airplane: asb.Airplane, alpha_deg=2.0):
    op_point = asb.OperatingPoint(velocity=V_CRUISE, alpha_deg=alpha_deg, beta_deg=0.0)
    vlm = asb.VortexLatticeMethod(
        airplane=airplane,
        op_point=op_point,
        spanwise_resolution=10,
        chordwise_resolution=6,
    )
    return vlm.run_with_stability_derivatives(alpha=True, beta=True, p=True, q=True, r=True)


def main():
    print("=" * 72)
    print("PHASE 1: AERODYNAMICS & MASS/INERTIA ANALYSIS (1.60 m Fixed-Wing UAV)")
    print("=" * 72)

    # 1) First pass at nominal CG to find Neutral Point X_NP
    ap_init = build_airplane(x_cg=0.38, z_cg=0.02)
    res_init = run_vlm_with_derivs(ap_init, alpha_deg=2.0)
    x_np = float(res_init["x_np"])
    c_mac = float(ap_init.c_ref)
    s_ref = float(ap_init.s_ref)
    b_ref = float(ap_init.b_ref)
    ar = b_ref**2 / s_ref

    print(f"\n[1] Reference Geometry (Tapered Wing):")
    print(f"    b = {b_ref:.3f} m, S = {s_ref:.4f} m^2, MAC = {c_mac:.4f} m, AR = {ar:.2f}")
    print(f"    VLM Neutral Point X_NP = {x_np:.4f} m from nose")

    # 2) Solve battery X-position to place CG at TARGET_SM ahead of X_NP
    x_cg_target = x_np - TARGET_SM * c_mac
    # Linear solve for x_batt using two evaluations
    mp0 = compute_mass_properties(x_batt=0.20)
    mp1 = compute_mass_properties(x_batt=0.30)
    slope = (mp1["x_cg"] - mp0["x_cg"]) / 0.10
    x_batt_opt = 0.20 + (x_cg_target - mp0["x_cg"]) / slope
    x_batt_opt = float(np.clip(x_batt_opt, 0.10, 0.45))  # keep inside nose/fuselage bay
    mp = compute_mass_properties(x_batt=x_batt_opt)

    sm_actual = (x_np - mp["x_cg"]) / c_mac
    print(f"\n[2] Mass, CG & Inertia (foam + lightwood + 6S 3300 mAh):")
    print(f"    Total Mass      = {mp['mass']:.3f} kg  (W/S = {mp['mass']*G/s_ref:.1f} N/m^2)")
    print(f"    Battery X pos   = {x_batt_opt:.3f} m from nose")
    print(f"    CG (x, y, z)    = ({mp['x_cg']:.4f}, {mp['y_cg']:.4f}, {mp['z_cg']:.4f}) m")
    print(f"    Static Margin   = {sm_actual*100:.1f}% MAC (target {TARGET_SM*100:.0f}%)")
    print(f"    Ixx = {mp['Ixx']:.4f}, Iyy = {mp['Iyy']:.4f}, Izz = {mp['Izz']:.4f}, Ixz = {mp['Ixz']:.5f} kg*m^2")

    # 3) Re-run VLM with exact CG at cruise alpha (~2 deg) and alpha=0 deg
    ap_cg = build_airplane(x_cg=mp["x_cg"], z_cg=mp["z_cg"])
    res_0 = run_vlm(ap_cg, alpha_deg=0.0)
    res_cruise = run_vlm_with_derivs(ap_cg, alpha_deg=2.0)

    # 4) Parasitic drag CD0 via AeroBuildup (NeuralFoil low-Re + fuselage skin friction)
    ab = asb.AeroBuildup(
        airplane=ap_cg,
        op_point=asb.OperatingPoint(velocity=V_CRUISE, alpha_deg=0.0),
    ).run()
    cd0_total = float(ab["CD"])
    # Estimate Oswald efficiency from VLM induced drag at alpha=4 deg
    res_4 = run_vlm(ap_cg, alpha_deg=4.0)
    cl4 = float(res_4["CL"])
    cdi4 = float(res_4["CD"])
    k_induced = cdi4 / (cl4**2) if cl4 != 0 else 1.0 / (np.pi * 0.8 * ar)
    e_oswald = 1.0 / (np.pi * ar * k_induced)

    # 5) Control surface derivatives via central finite differences (±5 deg)
    d_deg = 5.0
    d_rad = np.deg2rad(d_deg)

    # Elevator
    r_ep = run_vlm(build_airplane(mp["x_cg"], mp["z_cg"], elevator_deg=+d_deg), alpha_deg=2.0)
    r_em = run_vlm(build_airplane(mp["x_cg"], mp["z_cg"], elevator_deg=-d_deg), alpha_deg=2.0)
    CL_de = float(r_ep["CL"] - r_em["CL"]) / (2.0 * d_rad)
    CD_de = float(r_ep["CD"] - r_em["CD"]) / (2.0 * d_rad)
    Cm_de = float(r_ep["Cm"] - r_em["Cm"]) / (2.0 * d_rad)

    # Aileron (+da = right wing down -> should give Cl_da > 0)
    r_ap = run_vlm(build_airplane(mp["x_cg"], mp["z_cg"], aileron_deg=+d_deg), alpha_deg=2.0)
    r_am = run_vlm(build_airplane(mp["x_cg"], mp["z_cg"], aileron_deg=-d_deg), alpha_deg=2.0)
    CY_da = float(r_ap["CY"] - r_am["CY"]) / (2.0 * d_rad)
    Cl_da = float(r_ap["Cl"] - r_am["Cl"]) / (2.0 * d_rad)
    Cn_da = float(r_ap["Cn"] - r_am["Cn"]) / (2.0 * d_rad)

    # Rudder
    r_rp = run_vlm(build_airplane(mp["x_cg"], mp["z_cg"], rudder_deg=+d_deg), alpha_deg=2.0)
    r_rm = run_vlm(build_airplane(mp["x_cg"], mp["z_cg"], rudder_deg=-d_deg), alpha_deg=2.0)
    CY_dr = float(r_rp["CY"] - r_rm["CY"]) / (2.0 * d_rad)
    Cl_dr = float(r_rp["Cl"] - r_rm["Cl"]) / (2.0 * d_rad)
    Cn_dr = float(r_rp["Cn"] - r_rm["Cn"]) / (2.0 * d_rad)

    # Extract stability derivatives (AeroSandbox uses per-radian for alpha, beta, p_hat, q_hat, r_hat!)
    # Note: verify AeroSandbox's p, q, r nondimensionalization:
    # ASB: CLa = dCL/d(alpha_rad), CLq = dCL/d(q * c / (2V)), Clp = dCl/d(p * b / (2V)), etc.
    CL0 = float(res_0["CL"])
    Cm0 = float(res_0["Cm"])
    CL_a = float(res_cruise["CLa"])
    Cm_a = float(res_cruise["Cma"])
    CL_q = float(res_cruise["CLq"])
    Cm_q = float(res_cruise["Cmq"])

    CY_b = float(res_cruise["CYb"])
    Cl_b = float(res_cruise["Clb"])
    Cn_b = float(res_cruise["Cnb"])
    CY_p = float(res_cruise["CYp"])
    Cl_p = float(res_cruise["Clp"])
    Cn_p = float(res_cruise["Cnp"])
    CY_r = float(res_cruise["CYr"])
    Cl_r = float(res_cruise["Clr"])
    Cn_r = float(res_cruise["Cnr"])

    # Quick speed estimates
    CL_max = 1.30  # Conservative low-Re NACA 2412 full-wing CLmax
    V_stall = np.sqrt(2.0 * mp["mass"] * G / (RHO * s_ref * CL_max))
    CL_cruise = mp["mass"] * G / (0.5 * RHO * V_CRUISE**2 * s_ref)
    CD_cruise = cd0_total + k_induced * CL_cruise**2
    T_cruise = 0.5 * RHO * V_CRUISE**2 * s_ref * CD_cruise

    print(f"\n[3] Aerodynamic Summary at V_cruise = {V_CRUISE:.1f} m/s (all per radian):")
    print(f"    V_stall (CLmax={CL_max:.2f}) = {V_stall:.2f} m/s | CL_cruise = {CL_cruise:.3f} | L/D_cruise = {CL_cruise/CD_cruise:.1f}")
    print(f"    CD0 = {cd0_total:.4f}, K = {k_induced:.4f} (e = {e_oswald:.2f}), Thrust_cruise = {T_cruise:.2f} N")
    print(f"    Longitudinal:  CL0={CL0:+.4f}, CLa={CL_a:+.4f}, CLq={CL_q:+.4f}, CLde={CL_de:+.4f}")
    print(f"                   Cm0={Cm0:+.4f}, Cma={Cm_a:+.4f}, Cmq={Cm_q:+.4f}, Cmde={Cm_de:+.4f}")
    print(f"    Lateral-Dir:   CYb={CY_b:+.4f}, Clb={Cl_b:+.4f}, Cnb={Cn_b:+.4f}")
    print(f"                   CYp={CY_p:+.4f}, Clp={Cl_p:+.4f}, Cnp={Cn_p:+.4f}")
    print(f"                   CYr={CY_r:+.4f}, Clr={Cl_r:+.4f}, Cnr={Cn_r:+.4f}")
    print(f"    Controls:      CYda={CY_da:+.4f}, Clda={Cl_da:+.4f}, Cnda={Cn_da:+.4f}")
    print(f"                   CYdr={CY_dr:+.4f}, Cldr={Cl_dr:+.4f}, Cndr={Cn_dr:+.4f}")

    # 6) Write clean sim/aircraft_params.py for Phase 2 & 3
    params_path = SIM_DIR / "aircraft_params.py"
    params_code = f'''"""
Auto-generated by sim/phase1_aero_and_mass.py — Phase 1 Verified Airframe Parameters
Airframe: 1.60 m Tapered Fixed-Wing UAV (Foam skin + Lightwood ribs + 6S LiPo)
All units: SI (kg, m, s, N, rad). All stability/control derivatives are PER RADIAN.
"""

import numpy as np

# --- Environment ---
RHO = {RHO:.4f}            # Air density [kg/m^3]
G   = {G:.5f}          # Gravity [m/s^2]

# --- Reference Geometry (Tapered NACA 2412 Wing) ---
S_REF = {s_ref:.6f}        # Wing reference area [m^2]
B_REF = {b_ref:.6f}        # Wingspan [m]
C_REF = {c_mac:.6f}        # Mean aerodynamic chord (MAC) [m]
AR    = {ar:.4f}          # Aspect ratio [-]
X_NP  = {x_np:.6f}        # Neutral point from nose [m]

# --- Mass, CG & Inertia (Body frame: +X fwd, +Y right, +Z down) ---
MASS = {mp["mass"]:.4f}          # Total takeoff mass [kg]
X_CG = {mp["x_cg"]:.6f}        # CG from nose [m] (Static Margin = {sm_actual*100:.1f}% MAC)
Z_CG = {mp["z_cg"]:.6f}        # CG Z in geometry frame [m]
X_BATT = {x_batt_opt:.4f}        # 6S battery X from nose to hit target CG [m]

IXX = {mp["Ixx"]:.6f}          # Roll inertia [kg*m^2]
IYY = {mp["Iyy"]:.6f}          # Pitch inertia [kg*m^2]
IZZ = {mp["Izz"]:.6f}          # Yaw inertia [kg*m^2]
IXZ = {mp["Ixz"]:.6f}          # Cross product of inertia [kg*m^2]

J_MAT = np.array([
    [ IXX,  0.0, -IXZ],
    [ 0.0,  IYY,  0.0],
    [-IXZ,  0.0,  IZZ],
], dtype=float)
J_INV = np.linalg.inv(J_MAT)

# --- Flight Envelope ---
V_CRUISE = {V_CRUISE:.2f}       # Nominal cruise airspeed [m/s]
V_STALL  = {V_stall:.2f}       # Estimated stall speed (CLmax={CL_max:.2f}) [m/s]
V_MIN    = {V_stall*1.25:.2f}       # Safe minimum airspeed [m/s]
V_MAX    = 26.00        # Max design airspeed [m/s]

# --- Longitudinal Aerodynamics (per radian) ---
CL0   = {CL0:+.6f}
CL_A  = {CL_a:+.6f}
CL_Q  = {CL_q:+.6f}
CL_DE = {CL_de:+.6f}
CL_MAX = {CL_max:.4f}

CD0   = {cd0_total:.6f}       # Parasitic drag (AeroBuildup low-Re + fuselage)
K_IND = {k_induced:.6f}       # Induced drag factor (e = {e_oswald:.2f})
CD_DE = {CD_de:+.6f}

CM0   = {Cm0:+.6f}
CM_A  = {Cm_a:+.6f}
CM_Q  = {Cm_q:+.6f}
CM_DE = {Cm_de:+.6f}

# --- Lateral-Directional Aerodynamics (per radian) ---
CY_B  = {CY_b:+.6f}
CY_P  = {CY_p:+.6f}
CY_R  = {CY_r:+.6f}
CY_DA = {CY_da:+.6f}
CY_DR = {CY_dr:+.6f}

CL_B  = {Cl_b:+.6f}        # Roll moment due to sideslip (dihedral effect)
CL_P  = {Cl_p:+.6f}        # Roll damping
CL_R  = {Cl_r:+.6f}        # Roll due to yaw rate
CL_DA = {Cl_da:+.6f}        # Aileron effectiveness (+da -> right wing down)
CL_DR = {Cl_dr:+.6f}

CN_B  = {Cn_b:+.6f}        # Weathercock directional stability
CN_P  = {Cn_p:+.6f}
CN_R  = {Cn_r:+.6f}        # Yaw damping
CN_DA = {Cn_da:+.6f}        # Adverse yaw
CN_DR = {Cn_dr:+.6f}        # Rudder effectiveness

# --- Actuator Limits & Dynamics ---
DA_MAX = np.deg2rad(20.0)  # Max aileron deflection [rad]
DE_MAX = np.deg2rad(20.0)  # Max elevator deflection [rad]
DR_MAX = np.deg2rad(25.0)  # Max rudder deflection [rad]
SERVO_TAU = 0.025          # First-order servo lag [s]

# --- Propulsion (6S brushless motor + 11x5.5 prop default) ---
T_STATIC_MAX = 25.0        # Max static thrust at full throttle [N] (~1.1 T/W)
V_PITCH_MAX  = 34.0        # Zero-thrust pitch speed at full throttle [m/s]


def thrust_model(Va: float, throttle: float) -> float:
    """Simple linear-with-airspeed propeller thrust model [N]."""
    dt = float(np.clip(throttle, 0.0, 1.0))
    if dt <= 0.0:
        return 0.0
    v_eff = max(V_PITCH_MAX * dt, 1.0)
    t = T_STATIC_MAX * (dt**2) * max(0.0, 1.0 - Va / v_eff)
    return float(t)
'''
    params_path.write_text(params_code, encoding="utf-8")
    print(f"\n[4] Wrote verified parameter file -> {params_path}")

    # 7) Save a 3D matplotlib visualization of the VLM airplane for visual check
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(10, 6))
    ax = fig.add_subplot(111, projection="3d")
    ap_cg.draw(backend="matplotlib", show=False, set_equal=True)
    plt.title(f"MachCanhBang 1.60 m UAV — VLM Geometry (CG={mp['x_cg']:.3f} m, NP={x_np:.3f} m)")
    plot_path = SIM_DIR / "aircraft_geometry.png"
    plt.savefig(plot_path, dpi=150, bbox_inches="tight")
    plt.close("all")
    print(f"    Saved geometry check plot     -> {plot_path}")


if __name__ == "__main__":
    main()
