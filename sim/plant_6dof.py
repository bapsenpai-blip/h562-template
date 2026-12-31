import numpy as np
import aircraft_params as params

def f_6dof(x, u_ctrl):
    u, v , w, p, q, r, phi, theta, psi, pN, pE, pD = x
    da, de, dr, dt = u_ctrl

    da = np.clip(da, -params.DA_MAX, params.DA_MAX)
    de = np.clip(de, -params.DE_MAX, params.DE_MAX)
    dr = np.clip(dr, -params.DR_MAX, params.DR_MAX)
    dt = np.clip(dt, 0.0, 1.0)

    return np.zeros(12, dtype=np.float32)

if __name__ == "__main__":
    x = np.zeros(12, dtype=np.float32)
    x[0] = params.V_CRUISE
    x[11] = -100.0
    u_ctrl = np.array([np.deg2rad(45.0), 0.0, 0.0, 1.5], dtype=np.float32)
    xdot = f_6dof(x, u_ctrl)
    print(f"xdot = {xdot}")