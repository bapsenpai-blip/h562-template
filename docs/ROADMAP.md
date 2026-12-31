# Fixed-Wing UAV Modeling, Control & Firmware Roadmap

Target hardware: **STM32H562VGT6** (Cortex-M33 @ 250 MHz, FPU) — `h562-template`  
Target airframe: **1.60 m wingspan conventional fixed-wing UAV** (NACA 2412 wing, NACA 0012 H/V tail)

---

## Current Status

- [x] PCB 4-layer layout Rev A (`kicad/MachCanhBang.kicad_pcb`)
- [x] GPDMA1 sensor drivers: ICM-45686 (IMU), BMP388 (Baro), QMC5883L (Mag), UBX GPS
- [x] Biquad filtering + Mahony AHRS + host unit test harness (`tests/`)
- [x] MAVLink v2 telemetry over USART1 DMA
- [x] CRSF RC receiver protocol (`src/crsf.c`)
- [x] Initial aero geometry & PyDATCOM tables imported (`Aerodynamic/`)

---

## Phase 1 — Airframe & Aerodynamic Parameter Lock-Down *(DIY + Aero Sync)*

Goal: Produce one verified, unit-consistent parameter file (`sim/aircraft_params.py`) before building the 6-DOF model.

### 1.1 Fix known discrepancies in `Aerodynamic/`
- [ ] **Wing geometry mismatch:** Reconcile tapered wing in `Thông số máy bay.docx` ($c_r = 0.22\text{ m}, c_t = 0.18\text{ m}, \lambda \approx 0.818$) vs. rectangular wing in `KetQua_PyDATCOM.xlsx` (`HinhHoc`, `taper = 1`).
- [ ] **Airspeed / Reynolds regime:** Re-run aero analysis at realistic cruise speed **$12\text{–}20\text{ m/s}$** ($M \approx 0.035\text{–}0.06$) instead of $M = 0.1\text{–}0.5$ ($34\text{–}170\text{ m/s}$).
- [ ] **Static margin & CG check:** Confirm reference CG ($x_{cg}$ from nose) vs. neutral point ($X_{NP} \approx 0.432\text{ m}$). Target static margin **8%–15% MAC** (29% in current Excel is very nose-heavy).
- [ ] **Unit audit:** Convert all stability/control derivatives to **per-radian** (`1/deg × 57.2958 = 1/rad`).

### 1.2 Obtain missing parameters
- [ ] **Mass & inertia:** Extract total mass $m$, CG $(x_{cg}, y_{cg}, z_{cg})$, and inertia tensor $(I_{xx}, I_{yy}, I_{zz}, I_{xz})$ from `lapmaybay.STEP` with realistic component masses (battery, motor, ESC, servos, FC, payload).
- [ ] **Full stability & control derivatives** (recommended tool: **AVL** or **XFLR5** for low-Re UAVs):
  - Longitudinal: $C_{L0}, C_{L_\alpha}, C_{L_q}, C_{L_{\delta_e}}, C_{D0}, K, C_{m0}, C_{m_\alpha}, C_{m_q}, C_{m_{\delta_e}}$
  - Lateral-directional: $C_{Y_\beta}, C_{Y_{\delta_r}}, C_{l_\beta}, C_{l_p}, C_{l_r}, C_{l_{\delta_a}}, C_{l_{\delta_r}}, C_{n_\beta}, C_{n_p}, C_{n_r}, C_{n_{\delta_a}}, C_{n_{\delta_r}}$
- [ ] **Actuator limits:** Max deflections ($\pm\delta_a, \pm\delta_e, \pm\delta_r$, typically $\pm 20^\circ\text{–}25^\circ$), servo rate limit (~0.1–0.15 s / 60°), actuator lag (~20 ms).
- [ ] **Propulsion model:** Motor + prop thrust $T(V_a, \delta_t)$ curve (from eCalc or static thrust bench test).

---

## Phase 2 — 6-DOF Nonlinear Plant Model *(Christophe Lum Workflow)*

Goal: Build a clean, self-contained 6-DOF simulator in `sim/` (Python `numpy`/`scipy`/`matplotlib` recommended for easy C SIL integration).

- [ ] **State & input definitions** (NED inertial frame + body-fixed frame):
  - State: $x = [u, v, w, p, q, r, \phi, \theta, \psi, p_N, p_E, p_D]^T$
  - Control: $u_{ctrl} = [\delta_a, \delta_e, \delta_r, \delta_t]^T$
- [ ] **Aerodynamic buildup:** Compute $V_a, \alpha, \beta, \bar{q} = \frac{1}{2}\rho V_a^2$, stability-frame forces $(L, D, Y)$ → body-frame forces $(F_x, F_y, F_z)$ + moments $(L_{roll}, M_{pitch}, N_{yaw})$.
- [ ] **Rigid-body EOMs:** Translational accelerations, rotational accelerations ($J^{-1}$), Euler kinematics, NED position kinematics.
- [ ] **RK4 integrator & sign-convention verification:** Run open-loop step deflections on $\delta_a, \delta_e, \delta_r, \delta_t$ and verify every axis responds in the physically correct direction.

---

## Phase 3 — Trim, Linearization & Modal Analysis *(For Supervisor + Control Design)*

Goal: Extract linear state-space models around cruise and analyze open-loop stability modes.

- [ ] **Steady level-flight trim:** Optimize $(\alpha, \delta_e, \delta_t)$ at $V_a = V_{cruise}$ using `scipy.optimize.minimize` (Nelder-Mead) so $\dot{u} = \dot{w} = \dot{q} = 0$, $\gamma = \theta - \alpha = 0$.
- [ ] **Numerical linearization:** Compute central-difference Jacobians $A = \frac{\partial f}{\partial x}, B = \frac{\partial f}{\partial u}$ around $(x^*, u^*)$.
- [ ] **Decouple into longitudinal & lateral-directional models:**
  - Longitudinal: states $[u, w, q, \theta]^T$, inputs $[\delta_e, \delta_t]^T$
  - Lateral-directional: states $[v, p, r, \phi]^T$, inputs $[\delta_a, \delta_r]^T$
- [ ] **Eigenvalue & mode report:** Identify natural frequency $\omega_n$ and damping ratio $\zeta$ for:
  1. Short Period
  2. Phugoid
  3. Roll Subsidence
  4. Dutch Roll
  5. Spiral Mode
- [ ] **Deliverable for supervisor:** Pole-zero map, open-loop step responses, and justification of required damping/control loops.

---

## Phase 4 — Cascaded Controller Design & Nonlinear Verification

Goal: Design and tune a flight-ready fixed-wing controller in simulation before writing flight code.

- [ ] **Inner loop (Rate stabilization, 400–800 Hz):**
  - Roll rate $p \to \delta_a$ (PI + feedforward)
  - Pitch rate $q \to \delta_e$ (PI + feedforward)
  - Yaw damper (washout filter on $r \to \delta_r$) if Dutch roll damping is low
- [ ] **Outer loop (Attitude hold, 50–100 Hz):**
  - Roll $(\phi_{cmd} - \phi) \to p_{cmd}$ (P + rate clamp)
  - Pitch $(\theta_{cmd} - \theta) \to q_{cmd}$ (P + rate clamp)
  - Coordinated turn feedforward: $r_{cmd} = \frac{g}{V_a}\tan\phi$
- [ ] **Airspeed gain scheduling:** Scale surface commands by $(V_{cruise} / V_a)^2$ clamped to `[0.5, 2.0]` (if pitot airspeed sensor is fitted; otherwise verify stability margins across $[V_{min}, V_{max}]$ with fixed gains).
- [ ] **Robustness checks:**
  - Linear stability margins: Gain Margin > 6 dB, Phase Margin > 45°.
  - Nonlinear 6-DOF test with servo saturation, rate limits, 20 ms actuator lag, wind gusts, and synthetic IMU noise.

---

## Phase 5 — RTOS Architecture, Pure-C Controller & SIL Verification

Goal: Move from bare-metal polling to a deterministic **RTOS** architecture, integrate the pure-C controller + PWM mixer, and verify via Software-in-the-Loop (SIL) before the maiden flight.

> **Why RTOS belongs here:** Your bare-metal drivers (IMU, Baro, GPS, MAVLink, CRSF) already work. Introducing an RTOS now — *before* stacking the controller, EKF, and navigation — keeps fast deterministic control loops isolated from slow I2C/UART/telemetry I/O.

### 5.1 RTOS integration (FreeRTOS or STM32 ThreadX)
- [ ] Port **FreeRTOS** (or ST's native **ThreadX**) into `CMakeLists.txt` with static allocation (`configSUPPORT_STATIC_ALLOCATION = 1`, no runtime `malloc`).
- [ ] Keep hardware ISRs minimal (DMA complete → `xSemaphoreGiveFromISR` / task notification).
- [ ] Recommended task structure on STM32H562 (250 MHz):

| Priority | Task | Rate | Responsibility |
|---|---|---|---|
| Highest | `Task_IMU_Control` | 400–800 Hz | Drain ICM-45686 FIFO → biquad filter → inner rate loop + mixer → PWM CCR update |
| High | `Task_Estimator` | 200–400 Hz | Mahony AHRS (Phase 5) → **ESKF** (Phase 6) |
| Med-High | `Task_FlightMode` | 50–100 Hz | CRSF stick/mode decode, outer attitude loop, failsafe state machine |
| Medium | `Task_SlowSensors` | 20–50 Hz | BMP388 baro, QMC5883L mag, UBX GPS parsing |
| Low | `Task_Telemetry` | 10–50 Hz | MAVLink v2 TX/RX over USART1 DMA, onboard logging |

### 5.2 Pure-C Controller, Mixer & PWM Output
- [ ] Commit pending CRSF edits (`src/crsf.c`, `src/main.c`).
- [ ] Implement hardware-independent `src/controller.c` & `src/mixer.c` (no HAL or RTOS headers — same pattern as `mahony.c`).
- [ ] **Software-in-the-Loop (SIL):** Compile `controller.c` + `mixer.c` as a Linux shared library (`gcc -shared -fPIC`) and close the loop inside your Python 6-DOF simulator to verify signs, units, and anti-windup.
- [ ] Implement STM32 timer PWM driver (50 Hz, `1000–2000 µs`) for AIL, ELE, RUD, THR.
- [ ] Implement 3-position CRSF flight mode switch:
  1. `MANUAL` (direct RC passthrough — mandatory maiden safety fallback)
  2. `STABILIZE` (attitude hold + manual throttle)
  3. `DISARM / FAILSAFE` (throttle `1000 µs` on CRSF link loss)
- [ ] **Bench & Maiden Flight Gate:** Verify control surface directions by hand-tilting the FC in `STABILIZE`, confirm zero DMA/RTOS stack overflow, then fly **MANUAL → STABILIZE** using Mahony AHRS.

---

## Phase 6 — EKF State Estimator & Autonomous Guidance

Goal: Replace Mahony with a full **Error-State Extended Kalman Filter (ESKF)** to solve fixed-wing turn acceleration errors and enable altitude/position/waypoint autonomy.

> **Why EKF belongs after Phase 5:** Mahony AHRS is sufficient for `MANUAL` and `STABILIZE` maiden flights, but during sustained banked turns on a fixed-wing, centripetal acceleration ($V_a \cdot \omega$) tricks a simple accel-based complementary filter into horizon drift. An ESKF fuses IMU + GPS + Baro (+ Mag/Airspeed) cleanly to estimate attitude, gyro/accel biases, velocity, and position.

### 6.1 Design & Validate ESKF in Python / SIL first
- [ ] **15-state Error-State EKF (ESKF):**
  - Nominal state: position $p$, velocity $v$, attitude quaternion $q$, gyro bias $b_g$, accel bias $b_a$ (optional: wind $w_N, w_E$).
  - Prediction step at IMU rate (200–400 Hz) using strapdown IMU mechanization.
  - Measurement updates:
    - **GPS (5–10 Hz):** NED position & velocity (with timestamp/delay compensation).
    - **BMP388 Baro (25–50 Hz):** relative altitude (prevents vertical GPS drift).
    - **QMC5883L Mag (20–50 Hz) / GPS course-over-ground:** heading observability.
    - **Centripetal / airspeed compensation:** prevents bank/pitch drift in sustained turns.
- [ ] Test ESKF inside the 6-DOF simulator with realistic sensor noise, bias drift, and GPS dropout.

### 6.2 Port ESKF to STM32H562 & Add Outer Guidance Loops
- [ ] Implement pure-C `src/eskf.c` (using STM32H562 single-precision FPU; optionally CMSIS-DSP matrix ops) and verify with host unit tests + real flight log replay.
- [ ] Swap `Task_Estimator` from Mahony to ESKF (keep Mahony as a build-time fallback/reference).
- [ ] Add fixed-wing autonomous outer loops (validated in 6-DOF SIL first):
  - **TECS** (Total Energy Control System): coupled pitch + throttle control for altitude & airspeed hold.
  - **L1 Nonlinear Guidance:** lateral path / waypoint / RTL tracking.
  - Optional vision guidance bridge (`fc-vision-bridge` MAVLink/MSP setpoint injection + lost-target failsafe).
