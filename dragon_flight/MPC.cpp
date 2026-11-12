#include "control.h"
#include <math.h>
#include <algorithm>
#ifdef ARDUINO
#include <ArduinoEigenDense.h>   // pio lib hideakitai/ArduinoEigen
#else
#include <Eigen/Dense>           // sil: same headers, path set in test/sil/Makefile
#endif

using namespace Eigen;

// ESP32 Optimization: Use fixed-size, single-precision matrices for the FPU
using Matrix5f   = Matrix<float, 5, 5>;
using Matrix5x3f = Matrix<float, 5, 3>;
using Matrix3x5f = Matrix<float, 3, 5>;
using Matrix3f   = Matrix<float, 3, 3>;
using Vector5f   = Matrix<float, 5, 1>;
using Vector3f   = Matrix<float, 3, 1>;

static const float R2D = 57.2957795f;
static const float D2R = 0.01745329f;

// ================================================================
// MPC Vehicle Model Constants (from Python script)
// ================================================================
static const float M_MASS = 4.0f;
static const float RHO = 1.225f;
static const float IXX = 0.9016f;
static const float IYY = 0.0985f;
static const float IZZ = 0.8660f;
static const float FIN_LEVER = 0.58128f;
static const float ROLL_ARM = 0.1245f;
static const float A_BODY = 3.14159265f * (0.114f / 2.0f) * (0.114f / 2.0f);
static const float V_TRIM = 30.4f;
static const float Q_TRIM = 0.5f * RHO * V_TRIM * V_TRIM; // ~566 Pa
static const float FIN_LIMIT_RAD = 45.0f * D2R;

// Aerodynamic Derivatives
static float L_p, M_alpha, M_q, M_delta, N_beta, N_r, N_delta, L_delta;

// Controller State (File-scoped static to persist between 20ms ticks without polluting globals)
static Vector3f u_prev = Vector3f::Zero();

// ================================================================
// Internal Helpers
// ================================================================
static float CdA(float a_deg) {
    return -2e-5f * a_deg * a_deg + 0.0011f * a_deg + 0.0016f;
}

// ================================================================
// Main Control API
// ================================================================
void controlInit() {
    float dCl_drad = 0.0003f * R2D;
    float F_per_rad = dCl_drad * Q_TRIM;
    
    M_alpha = -4.0f * F_per_rad * FIN_LEVER;
    N_beta  = -4.0f * F_per_rad * FIN_LEVER;
    M_delta =  2.0f * F_per_rad * FIN_LEVER;
    N_delta =  2.0f * F_per_rad * FIN_LEVER;
    L_delta =  4.0f * F_per_rad * ROLL_ARM;
    M_q = -2.0f * Q_TRIM * dCl_drad * FIN_LEVER * FIN_LEVER / V_TRIM;
    N_r = -2.0f * Q_TRIM * dCl_drad * FIN_LEVER * FIN_LEVER / V_TRIM;
    L_p = -4.0f * Q_TRIM * CdA(0.0f) * ROLL_ARM * ROLL_ARM / V_TRIM;

    u_prev = Vector3f::Zero();
}

ControlCmd controlUpdate(const VehicleState &s, const ControlRef &ref) {
    ControlCmd c = {0, 0, 0};
    if (!s.valid) return c; // hardware layer will center fins anyway

    // 1. Extract Attitude Error (Using the placeholder's exact DCM logic)
    float w = s.quat[0], x = s.quat[1], y = s.quat[2], z = s.quat[3];
    float bx[3] = {1 - 2*(y*y + z*z), 2*(x*y + w*z),     2*(x*z - w*y)};
    float by[3] = {2*(x*y - w*z),     1 - 2*(x*x + z*z), 2*(y*z + w*x)};
    float bz[3] = {2*(x*z + w*y),     2*(y*z - w*x),     1 - 2*(x*x + y*y)};

    const float *n = ref.nose_des;
    float e[3] = {bx[1]*n[2] - bx[2]*n[1], bx[2]*n[0] - bx[0]*n[2], bx[0]*n[1] - bx[1]*n[0]};
    float e_y = by[0]*e[0] + by[1]*e[1] + by[2]*e[2];
    float e_z = bz[0]*e[0] + bz[1]*e[1] + bz[2]*e[2];

    // Kinematic mapping: pitch error (e_y) maps inversely to alpha, yaw error (e_z) maps to beta
    float alpha_err = -e_y; 
    float beta_err  = e_z;

    // Roll angle from quaternion (Target roll is 0)
    float phi = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y));
    float phi_err = phi; // atan2(sin(phi - 0), cos(phi - 0)) simplifies to phi for small angles

    // 2. Flight Conditions and Scaling
    float qbar = s.qbar;
    if (qbar < 10.0f) qbar = 10.0f; // Minimum bounds to prevent divide-by-zero on pad
    float V = sqrtf(2.0f * qbar / RHO);
    float scale = std::max(qbar / Q_TRIM, 0.2f);

    // 3. Define the Local Linear Plant (5-state: alpha, beta, p, q, r)
    float Za = -0.15f * qbar * A_BODY / M_MASS / V;
    float Yb = -0.10f * qbar * A_BODY / M_MASS / V;

    Matrix5f A = Matrix5f::Zero();
    A(0,0) = Za; A(0,3) = 1.0f;
    A(1,1) = Yb; A(1,4) = -1.0f;
    A(2,2) = L_p / IXX * scale;
    A(3,0) = M_alpha / IYY * scale; A(3,3) = M_q / IYY * scale;
    A(4,1) = N_beta / IZZ * scale;  A(4,4) = N_r / IZZ * scale;

    Matrix5x3f B = Matrix5x3f::Zero();
    B(2,0) = L_delta / IXX * scale;
    B(3,1) = M_delta / IYY * scale;
    B(4,2) = N_delta / IZZ * scale;

    // 4. MPC Cost Weights
    Matrix5f Q = (Vector5f() << 4.0f, 4.0f, 8.0f, 8.0f, 8.0f).finished().asDiagonal();
    Matrix3f R = (Vector3f() << 0.8f, 1.5f, 1.5f).finished().asDiagonal();

    // 5. Finite-Horizon LQR (Discretized at loop dt)
    float dt = (s.dt > 0.001f) ? s.dt : 0.02f; // Fallback to 20ms if dt is invalid
    Matrix5f Ad = Matrix5f::Identity() + A * dt;
    Matrix5x3f Bd = B * dt;
    
    Matrix5f P = Q;
    Matrix3x5f K_mat;
    
    // Reverse Riccati sweep (50 iterations of fixed-size matrices takes ~100us on ESP32)
    for (int i = 0; i < 50; ++i) {
        Matrix3f R_Bd_P_Bd = R + Bd.transpose() * P * Bd;
        K_mat = R_Bd_P_Bd.inverse() * (Bd.transpose() * P * Ad);
        P = Q + Ad.transpose() * P * (Ad - Bd * K_mat);
    }

    // 6. Compute Control Effort
    Vector5f xs;   // not x: that's a quaternion component above
    xs << alpha_err, beta_err, s.p, s.q, s.r;

    Vector5f x_ref = Vector5f::Zero();
    x_ref[2] = -0.8f * phi_err; // Drive roll error to zero via p-rate command

    Vector3f u_cmd = -K_mat * (xs - x_ref);
    u_cmd = u_cmd.cwiseMax(-FIN_LIMIT_RAD).cwiseMin(FIN_LIMIT_RAD);

    // 7. Rate Limiting
    float max_du = (40.0f * D2R) * dt; // Max 40 deg/s slew rate
    Vector3f du = (u_cmd - u_prev).cwiseMax(-max_du).cwiseMin(max_du);
    u_prev = (u_prev + du).cwiseMax(-FIN_LIMIT_RAD).cwiseMin(FIN_LIMIT_RAD);

    // 8. Output mapping
    c.d_roll  = u_prev[0] * R2D;
    c.d_pitch = u_prev[1] * R2D;
    c.d_yaw   = u_prev[2] * R2D;

    return c;
}
