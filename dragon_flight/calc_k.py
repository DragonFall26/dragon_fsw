import numpy as np
from scipy.linalg import solve_continuous_are

# --- paper numbers ---
m = 1.64
D = 0.115
L_body = 0.785
V_trim = 35.0
rho = 1.225
qbar = 0.5*rho*V_trim**2

# inertia, uniform solid cylinder estimate. REPLACE WITH SOLIDWORKS
r = D/2
Izz = 0.5*m*r**2                    # roll axis, along body
Ixx = (1/12)*m*(3*r**2 + L_body**2) # transverse
Iyy = Ixx

# moment arms. MEASURE FROM CG
l_pitch = 0.30
l_yaw   = 0.30
l_roll  = 0.1245

# dClA/dalpha at alpha=0, from eq 13 (alpha in deg)
dCl = 0.0003 * 180/np.pi   # m^2/rad

F = qbar*dCl   # N/rad per fin

M_th = -4*F*l_pitch
N_ps = -4*F*l_yaw
M_q  = -4*F*l_pitch**2/V_trim
N_r  = -4*F*l_yaw**2/V_trim
L_p  = -F*l_roll*l_pitch/V_trim
L_d  =  4*F*l_roll
M_d  =  2*F*l_pitch
N_d  =  2*F*l_yaw

print(f"qbar {qbar:.1f}  Ixx {Ixx:.5f}  Izz {Izz:.5f}")
print(f"M_th {M_th:.3f} M_q {M_q:.4f} L_p {L_p:.5f} L_d {L_d:.3f} M_d {M_d:.3f}")

# state [phi theta psi p q r], input [d_roll d_pitch d_yaw]
A = np.zeros((6,6))
A[0,3] = 1; A[1,4] = 1; A[2,5] = 1
A[3,3] = L_p/Izz
A[4,1] = M_th/Ixx; A[4,4] = M_q/Ixx
A[5,2] = N_ps/Iyy; A[5,5] = N_r/Iyy

B = np.zeros((6,3))
B[3,0] = L_d/Izz
B[4,1] = M_d/Ixx
B[5,2] = N_d/Iyy

Q = np.diag([10.0, 10.0, 10.0, 1.0, 1.0, 1.0])
R = np.diag([400.0, 2.0, 2.0])

P = solve_continuous_are(A, B, Q, R)
K = np.linalg.inv(R) @ B.T @ P

np.set_printoptions(precision=4, suppress=True)
print("\nK =")
print(K)

print("\nC array:")
for row in K:
    print("  {" + ", ".join(f"{v:9.5f}f" for v in row) + "},")

ev = np.linalg.eigvals(A - B@K)
print("\nclosed loop eig:")
print(np.sort_complex(ev))
