"""
High-fidelity nonlinear 6-DOF + unit-quaternion kinematics
+ successive-linearisation (LTV) Model Predictive Controller.

Plant remains fully nonlinear (gravity, variable speed, aero, full gyroscopics).
Controller re-linearises the rotational dynamics at every sample and solves
a short-horizon constrained problem. This is the standard practical way to
obtain nonlinear performance with acceptable speed.
"""

import numpy as np
from scipy.linalg import solve_continuous_are, inv
import matplotlib.pyplot as plt
import warnings
warnings.filterwarnings("ignore")

# ================================================================
# Vehicle data
# ================================================================
m, g, rho = 4.0, 9.81, 1.225
Ixx, Iyy, Izz = 0.9016, 0.0985, 0.8660
fin_lever = 0.58128
roll_arm  = 0.1245
A_body    = np.pi * (0.114 / 2)**2
V_trim    = 30.4
q_trim    = 0.5 * rho * V_trim**2
fin_limit = np.deg2rad(45.0)

def CdA(a_deg):
    return -2e-5 * a_deg**2 + 0.0011 * a_deg + 0.0016

# ================================================================
# Derivatives
# ================================================================
dCl_drad = 0.0003 * (180.0 / np.pi)
F_per_rad = dCl_drad * q_trim
M_alpha = -4.0 * F_per_rad * fin_lever
N_beta  = -4.0 * F_per_rad * fin_lever
M_delta =  2.0 * F_per_rad * fin_lever
N_delta =  2.0 * F_per_rad * fin_lever
L_delta =  4.0 * F_per_rad * roll_arm
M_q = -2.0 * q_trim * dCl_drad * fin_lever**2 / V_trim
N_r = -2.0 * q_trim * dCl_drad * fin_lever**2 / V_trim
L_p = -4.0 * q_trim * CdA(0.0) * roll_arm**2 / V_trim

print("=== Derivatives ===")
print(f"M_alpha = {M_alpha:8.3f}")
print(f"L_p     = {L_p:8.3f}")

# ================================================================
# Full aero
# ================================================================
def aero(u, v, w, p, q, r, u_cmd):
    V = np.sqrt(u*u + v*v + w*w)
    if V < 1.0:
        return 0., 0., 0., 0., 0., 0.
    alpha = np.arctan2(w, u)
    beta  = np.arcsin(np.clip(v / V, -1., 1.))
    qbar  = 0.5 * rho * V * V
    scale = qbar / q_trim
    L = (L_p * p + L_delta * u_cmd[0]) * scale
    M = (M_alpha * alpha + M_q * q + M_delta * u_cmd[1]) * scale
    N = (N_beta  * beta  + N_r * r + N_delta * u_cmd[2]) * scale
    Fx = -qbar * A_body * 0.40
    Fy =  qbar * A_body * (-0.10) * beta
    Fz =  qbar * A_body * (-0.15) * alpha
    return Fx, Fy, Fz, L, M, N

# ================================================================
# Quaternion helpers
# ================================================================
def quat_normalize(q):
    n = np.linalg.norm(q)
    return q / n if n > 1e-12 else q

def quat_to_euler(q):
    w, x, y, z = q
    phi   = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    theta = np.arcsin(np.clip(2*(w*y - z*x), -1., 1.))
    psi   = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return phi, theta, psi

def quat_to_dcm(q):
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]
    ])

def euler_to_quat(phi, theta, psi):
    cph, sph = np.cos(phi/2), np.sin(phi/2)
    cth, sth = np.cos(theta/2), np.sin(theta/2)
    cps, sps = np.cos(psi/2), np.sin(psi/2)
    return quat_normalize(np.array([
        cph*cth*cps + sph*sth*sps,
        sph*cth*cps - cph*sth*sps,
        cph*sth*cps + sph*cth*sps,
        cph*cth*sps - sph*sth*cps
    ]))

# ================================================================
# Full nonlinear 6-DOF plant
# ================================================================
def six_dof(t, X, u_cmd=np.zeros(3), wind=np.zeros(3)):
    x, y, z, u, v, w, qw, qx, qy, qz, p, q, r = X
    qv = quat_normalize(np.array([qw, qx, qy, qz]))
    u_cmd = np.clip(u_cmd, -fin_limit, fin_limit)

    Fx, Fy, Fz, L, M, N = aero(u, v, w, p, q, r, u_cmd)
    C = quat_to_dcm(qv)
    wind_body = C.T @ wind
    Fx += wind_body[0]
    Fy += wind_body[1]
    Fz += wind_body[2]

    g_body = C.T @ np.array([0.0, 0.0, g])

    udot = r*v - q*w + g_body[0] + Fx / m
    vdot = p*w - r*u + g_body[1] + Fy / m
    wdot = q*u - p*v + g_body[2] + Fz / m

    pdot = ((Iyy - Izz)*q*r + L) / Ixx
    qdot = ((Izz - Ixx)*p*r + M) / Iyy
    rdot = ((Ixx - Iyy)*p*q + N) / Izz

    Omega = 0.5 * np.array([
        [ 0, -p, -q, -r],
        [ p,  0,  r, -q],
        [ q, -r,  0,  p],
        [ r,  q, -p,  0]
    ])
    qdot_vec = Omega @ qv
    vel_ned = C @ np.array([u, v, w])

    return np.array([
        vel_ned[0], vel_ned[1], vel_ned[2],
        udot, vdot, wdot,
        qdot_vec[0], qdot_vec[1], qdot_vec[2], qdot_vec[3],
        pdot, qdot, rdot
    ])

def rk4_step(X, u, dt, wind=np.zeros(3)):
    def f(t, x):
        return six_dof(t, x, u_cmd=u, wind=wind)
    k1 = f(0, X)
    k2 = f(0, X + 0.5*dt*k1)
    k3 = f(0, X + 0.5*dt*k2)
    k4 = f(0, X + dt*k3)
    Xn = X + (dt/6.0)*(k1 + 2*k2 + 2*k3 + k4)
    Xn[6:10] = quat_normalize(Xn[6:10])
    return Xn

# ================================================================
# Successive-linearisation LTV-MPC for the rotational channels
# ================================================================
# State for the local linear model: [alpha, beta, p, q, r]
# Control: [delta_roll, delta_pitch, delta_yaw]

def local_linear_model(X, u_cmd):
    """Return A, B of the 5-state rotational linearisation at current point."""
    u, v, w = X[3], X[4], X[5]
    V = np.sqrt(u*u + v*v + w*w) + 1e-6
    alpha = np.arctan2(w, u)
    beta  = np.arcsin(np.clip(v / V, -1., 1.))
    p, q, r = X[10], X[11], X[12]
    qbar = 0.5 * rho * V * V
    scale = max(qbar / q_trim, 0.2)

    # Simplified continuous-time linearisation around current alpha/beta/rates
    # (alpha_dot ≈ q - (small terms), beta_dot ≈ -r + ...)
    # We keep the dominant terms that matter for stability.
    Za = -0.15 * qbar * A_body / m / V          # approx alpha damping from force
    Yb = -0.10 * qbar * A_body / m / V

    A = np.array([
        [Za,   0,  0,  1,  0],          # alpha
        [0,   Yb,  0,  0, -1],          # beta
        [0,    0,  L_p/Ixx * scale, 0, 0],  # p
        [M_alpha/Iyy * scale, 0, 0, M_q/Iyy * scale, 0],  # q
        [0, N_beta/Izz * scale, 0, 0, N_r/Izz * scale]    # r
    ])

    B = np.array([
        [0, 0, 0],
        [0, 0, 0],
        [L_delta/Ixx * scale, 0, 0],
        [0, M_delta/Iyy * scale, 0],
        [0, 0, N_delta/Izz * scale]
    ])

    # Add a small amount of the current gyroscopic coupling into A
    # (linearisation of (Ixx-Iyy)pq term etc. is state-dependent)
    # For speed we keep a conservative diagonal dominance.
    return A, B

def finite_horizon_lqr(A, B, Q, R, N=6, dt=0.05):
    """Discrete finite-horizon LQR (backward Riccati)."""
    # Euler discretisation
    Ad = np.eye(A.shape[0]) + A * dt
    Bd = B * dt
    P = Q.copy()
    Ks = []
    for _ in range(N):
        K = inv(R + Bd.T @ P @ Bd) @ (Bd.T @ P @ Ad)
        P = Q + Ad.T @ P @ (Ad - Bd @ K)
        Ks.append(K)
    Ks.reverse()
    return Ks[0]          # first gain

def ltv_mpc(X, u_prev, phi_cmd=0.0, dt_ctrl=0.005):
    """Successive-linearisation MPC step.
    dt_ctrl is the control update period (ZOH interval).
    """
    u, v, w = X[3], X[4], X[5]
    V = np.sqrt(u*u + v*v + w*w) + 1e-6
    alpha = np.arctan2(w, u)
    beta  = np.arcsin(np.clip(v / V, -1., 1.))
    p, q, r = X[10], X[11], X[12]
    phi, _, _ = quat_to_euler(X[6:10])

    # Current 5-state
    x = np.array([alpha, beta, p, q, r])

    A, B = local_linear_model(X, u_prev)

    # Cost weights – heavy on rates, moderate on angles
    Q = np.diag([4.0, 4.0, 8.0, 8.0, 8.0])
    R = np.diag([0.8, 1.5, 1.5])

    # Same short-horizon successive-linearisation LQR logic;
    # dt now matches the actual control period for correct discretisation.
    # N=50 yields a ~0.25 s horizon at 200 Hz – still short relative to
    # the vehicle time scales while remaining computationally practical.
    K = finite_horizon_lqr(A, B, Q, R, N=50, dt=dt_ctrl)

    # Reference: alpha≈0, beta≈0, rates≈0, plus a gentle bank demand
    # (bank is handled by mapping phi_cmd into a roll-rate demand)
    x_ref = np.zeros(5)
    # small roll-rate demand proportional to bank error
    phi_err = np.arctan2(np.sin(phi - phi_cmd), np.cos(phi - phi_cmd))
    x_ref[2] = -0.8 * phi_err          # desired p

    u_cmd = -K @ (x - x_ref)

    # Hard limits + rate limit relative to previous command
    # Rate limit uses the control period so that the commanded slew
    # rate remains 40 deg/s independent of the plant step size.
    u_cmd = np.clip(u_cmd, -fin_limit, fin_limit)
    max_du = np.deg2rad(40.0) * dt_ctrl
    u_cmd = u_prev + np.clip(u_cmd - u_prev, -max_du, max_du)
    return np.clip(u_cmd, -fin_limit, fin_limit)

# ================================================================
# Gentle guidance
# ================================================================
def guidance_phi_cmd(X):
    x, y = X[0], X[1]
    _, _, psi = quat_to_euler(X[6:10])
    Vh = np.sqrt(X[3]**2 + X[4]**2) + 1e-3
    if np.hypot(x, y) < 12.0:
        return 0.0
    des = np.arctan2(-y, -x)
    herr = np.arctan2(np.sin(des - psi), np.cos(des - psi))
    max_phi = np.deg2rad(3.5) * np.clip(Vh / 25.0, 0.1, 1.0)
    return np.clip(0.18 * herr, -max_phi, max_phi)

M_mix = np.array([
    [+1, +1,  0],
    [-1,  0, +1],
    [+1, -1,  0],
    [-1,  0, -1]
], dtype=float)

# ================================================================
# Simulation
# ================================================================
if __name__ == "__main__":
    print("\n=== High-fidelity 6-DOF + LTV-MPC ===")
    print(f"T_end = 500/30.4 = {500/30.4:.4f} s")

    phi0, theta0, psi0 = np.deg2rad(5.0), np.deg2rad(3.0), np.deg2rad(3.0)
    q0 = euler_to_quat(phi0, theta0, psi0)

    X = np.array([
        10.0, 8.0, 0.0,
        V_trim, 0.0, 0.0,
        *q0,
        0.0, 0.0, 0.0
    ])
    wind = np.array([0.0, 1.0, 0.0])

    # High-rate plant integration at the team sampling frequency (50 kHz)
    # for accurate telemetry / RK4 fidelity.
    # Controller runs at a realistic lower rate with zero-order hold.
    Ts = 1.0 / 50_000          # plant step (20 µs) — team sampling rate
    Ts_ctrl = 0.01            # control update period (100 Hz)
    ctrl_every = int(round(Ts_ctrl / Ts))
    T_end = 500.0 / 30.4
    N = int(T_end / Ts) + 1

    print(f"Plant Ts = {Ts*1e6:.1f} µs (team 50 kHz),  Control Ts = {Ts_ctrl*1e3:.1f} ms "
          f"({1/Ts_ctrl:.0f} Hz),  ctrl_every = {ctrl_every} steps")

    t_hist = np.zeros(N)
    X_hist = np.zeros((N, 13))
    u_hist = np.zeros((N, 3))
    fin_hist = np.zeros((N, 4))
    euler_hist = np.zeros((N, 3))
    rate_hist = np.zeros((N, 3))
    alpha_hist = np.zeros(N)
    beta_hist = np.zeros(N)

    u_prev = np.zeros(3)
    u_cmd = np.zeros(3)        # held by ZOH between control updates
    n_used = N
    max_rate_seen = 0.0

    for k in range(N):
        t_hist[k] = k * Ts
        X_hist[k] = X
        euler_hist[k] = quat_to_euler(X[6:10])
        rate_hist[k] = X[10:13]
        uu, vv, ww = X[3], X[4], X[5]
        V = np.sqrt(uu*uu + vv*vv + ww*ww) + 1e-6
        alpha_hist[k] = np.arctan2(ww, uu)
        beta_hist[k] = np.arcsin(np.clip(vv / V, -1., 1.))

        max_rate_seen = max(max_rate_seen, np.max(np.abs(X[10:13])))

        # Controller update at the slower rate; otherwise hold previous command
        if k % ctrl_every == 0:
            phi_cmd = guidance_phi_cmd(X)
            u_cmd = ltv_mpc(X, u_prev, phi_cmd, dt_ctrl=Ts_ctrl)
            u_prev = u_cmd.copy()

        u_hist[k] = u_cmd
        fin_hist[k] = M_mix @ u_cmd

        X = rk4_step(X, u_cmd, Ts, wind)

        if k % 50000 == 0 and k > 0:
            print(f"  t = {t_hist[k]:.2f} s  |  max|rate| = {max_rate_seen*180/3.1416:.1f} deg/s")

        if np.any(np.isnan(X)):
            print(f"NaN at t = {t_hist[k]:.2f} s")
            n_used = k + 1
            break

    t_hist = t_hist[:n_used]
    X_hist = X_hist[:n_used]
    u_hist = u_hist[:n_used]
    fin_hist = fin_hist[:n_used]
    euler_hist = euler_hist[:n_used]
    rate_hist = rate_hist[:n_used]
    alpha_hist = alpha_hist[:n_used]
    beta_hist = beta_hist[:n_used]
    deg = 180.0 / np.pi

    print(f"\nFinal t = {t_hist[-1]:.2f} s")
    print(f"Max |rate| seen = {max_rate_seen*deg:.1f} deg/s")
    print(f"Final α = {alpha_hist[-1]*deg:.1f}°, β = {beta_hist[-1]*deg:.1f}°")
    print(f"Final rates (deg/s): p={rate_hist[-1,0]*deg:.1f}, "
          f"q={rate_hist[-1,1]*deg:.1f}, r={rate_hist[-1,2]*deg:.1f}")

    # ============================================================
    # All plots displayed together
    # ============================================================
    fig1, ax = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    ax[0].plot(t_hist, euler_hist[:,0]*deg, 'b', lw=1.5)
    ax[0].set_ylabel(r'$\phi$ (deg)'); ax[0].set_title('Roll Angle'); ax[0].grid(True)
    ax[1].plot(t_hist, euler_hist[:,1]*deg, 'r', lw=1.5)
    ax[1].set_ylabel(r'$\theta$ (deg)'); ax[1].set_title('Pitch Angle'); ax[1].grid(True)
    ax[2].plot(t_hist, euler_hist[:,2]*deg, 'g', lw=1.5)
    ax[2].set_ylabel(r'$\psi$ (deg)'); ax[2].set_title('Yaw Angle'); ax[2].grid(True)
    ax[2].set_xlabel('Time (s)')
    fig1.tight_layout()

    fig2, ax = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
    ax[0].plot(t_hist, rate_hist[:,0]*deg, 'b', lw=1.5)
    ax[0].set_ylabel('p (deg/s)'); ax[0].set_title('Roll Rate'); ax[0].grid(True)
    ax[1].plot(t_hist, rate_hist[:,1]*deg, 'r', lw=1.5)
    ax[1].set_ylabel('q (deg/s)'); ax[1].set_title('Pitch Rate'); ax[1].grid(True)
    ax[2].plot(t_hist, rate_hist[:,2]*deg, 'g', lw=1.5)
    ax[2].set_ylabel('r (deg/s)'); ax[2].set_title('Yaw Rate'); ax[2].grid(True)
    ax[2].set_xlabel('Time (s)')
    fig2.tight_layout()

    fig3, ax = plt.subplots(2, 1, figsize=(10, 5), sharex=True)
    ax[0].plot(t_hist, X_hist[:,0], 'b', lw=1.5)
    ax[0].set_ylabel('X (m)'); ax[0].set_title('Horizontal Position X'); ax[0].grid(True)
    ax[1].plot(t_hist, X_hist[:,1], 'r', lw=1.5)
    ax[1].set_ylabel('Y (m)'); ax[1].set_title('Horizontal Position Y'); ax[1].grid(True)
    ax[1].set_xlabel('Time (s)')
    fig3.tight_layout()

    fig4, ax = plt.subplots(3, 1, figsize=(10, 6), sharex=True)
    for i, (lab, c) in enumerate(zip(['roll', 'pitch', 'yaw'], ['b', 'r', 'g'])):
        ax[i].plot(t_hist, u_hist[:,i]*deg, c, lw=1.5)
        ax[i].axhline(45, c='k', ls='--', lw=0.7)
        ax[i].axhline(-45, c='k', ls='--', lw=0.7)
        ax[i].set_ylabel(lab + ' (deg)')
        ax[i].set_title(lab.capitalize() + ' Command')
        ax[i].grid(True)
    ax[2].set_xlabel('Time (s)')
    fig4.tight_layout()

    fig5, ax = plt.subplots(4, 1, figsize=(10, 8), sharex=True)
    labels = ['Fin 1 (pitch)', 'Fin 2 (yaw)', 'Fin 3 (pitch)', 'Fin 4 (yaw)']
    colors = ['b', 'r', 'g', 'm']
    for i in range(4):
        ax[i].plot(t_hist, fin_hist[:,i]*deg, colors[i], lw=1.5)
        ax[i].axhline(45, c='k', ls='--', lw=0.7)
        ax[i].axhline(-45, c='k', ls='--', lw=0.7)
        ax[i].set_ylabel(labels[i])
        ax[i].set_ylim(-55, 55)
        ax[i].grid(True)
    ax[3].set_xlabel('Time (s)')
    fig5.tight_layout()

    plt.show()

    print("\nAll plots displayed.")
    print("Grid fins are the only control actuators.")
    print("High-fidelity LTV-MPC simulation finished.")