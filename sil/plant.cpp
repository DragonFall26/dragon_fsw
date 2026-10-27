#include "plant.h"
#include <cmath>
#include <algorithm>

namespace sil {

static double clampd(double v, double lo, double hi) { return std::min(hi, std::max(lo, v)); }

void quat_to_dcm(const double q[4], double C[3][3]) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  C[0][0] = 1 - 2*(y*y + z*z); C[0][1] = 2*(x*y - z*w);     C[0][2] = 2*(x*z + y*w);
  C[1][0] = 2*(x*y + z*w);     C[1][1] = 1 - 2*(x*x + z*z); C[1][2] = 2*(y*z - x*w);
  C[2][0] = 2*(x*z - y*w);     C[2][1] = 2*(y*z + x*w);     C[2][2] = 1 - 2*(x*x + y*y);
}

// zyx euler of a body->ref dcm
void dcm_to_euler(const double C[3][3], double &roll, double &pitch, double &yaw) {
  roll  = atan2(C[2][1], C[2][2]);
  pitch = asin(clampd(-C[2][0], -1, 1));
  yaw   = atan2(C[1][0], C[0][0]);
}

static void euler_to_quat(double ph, double th, double ps, double q[4]) {
  double cph = cos(ph/2), sph = sin(ph/2);
  double cth = cos(th/2), sth = sin(th/2);
  double cps = cos(ps/2), sps = sin(ps/2);
  q[0] = cph*cth*cps + sph*sth*sps;
  q[1] = sph*cth*cps - cph*sth*sps;
  q[2] = cph*sth*cps + sph*cth*sps;
  q[3] = cph*cth*sps - sph*sth*cps;
}

static void quat_mul(const double a[4], const double b[4], double o[4]) {
  o[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
  o[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
  o[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
  o[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

static const double TRIM_PITCH = -M_PI / 2;   // nose straight down

void trim_dcm(double C[3][3]) {
  double q[4];
  euler_to_quat(0, TRIM_PITCH, 0, q);
  quat_to_dcm(q, C);
}

void Plant::init(double alt0, double roll0, double pitch0, double yaw0) {
  double r = P.D / 2;
  I[0] = 0.5 * P.m * r * r;                              // roll, along body
  I[1] = I[2] = P.m * (3*r*r + P.Lb*P.Lb) / 12.0;       // transverse
  for (double &v : x) v = 0;
  x[2] = -alt0;
  double qt[4], qd[4];
  euler_to_quat(0, TRIM_PITCH, 0, qt);
  euler_to_quat(roll0, pitch0, yaw0, qd);
  quat_mul(qt, qd, &x[6]);
}

void Plant::dcm(double C[3][3]) const { quat_to_dcm(&x[6], C); }

void Plant::dev_euler(double &roll, double &pitch, double &yaw) const {
  double C[3][3], T[3][3], D[3][3];
  dcm(C);
  trim_dcm(T);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      D[i][j] = 0;
      for (int k = 0; k < 3; k++) D[i][j] += T[k][i] * C[k][j];
    }
  dcm_to_euler(D, roll, pitch, yaw);
}

static void rel_vel(const PlantParams &P, const double *s, double vr[3]) {
  double C[3][3];
  quat_to_dcm(&s[6], C);
  for (int i = 0; i < 3; i++) {
    double wb = C[0][i]*P.wind_n[0] + C[1][i]*P.wind_n[1] + C[2][i]*P.wind_n[2];
    vr[i] = s[3+i] - wb;
  }
}

double Plant::airspeed() const {
  double vr[3];
  rel_vel(P, x, vr);
  return sqrt(vr[0]*vr[0] + vr[1]*vr[1] + vr[2]*vr[2]);
}

double Plant::qbar() const {
  double V = airspeed();
  double rho = P.rho0 * exp(-(P.site_msl + alt()) / 8500.0);
  return 0.5 * rho * V * V;
}

void Plant::alpha_beta(double &a, double &b) const {
  double vr[3];
  rel_vel(P, x, vr);
  double V = sqrt(vr[0]*vr[0] + vr[1]*vr[1] + vr[2]*vr[2]);
  if (V < 0.5) { a = b = 0; return; }
  a = atan2(vr[2], vr[0]);
  b = asin(clampd(vr[1] / V, -1, 1));
}

void Plant::deriv(const double *s, double t, double *ds) const {
  double C[3][3];
  quat_to_dcm(&s[6], C);
  double u = s[3], v = s[4], w = s[5];
  double p = s[10], q = s[11], r = s[12];

  double F[3], Mo[3] = {0, 0, 0};
  for (int i = 0; i < 3; i++) F[i] = P.m * P.g * C[2][i];   // gravity in body

  double vr[3];
  rel_vel(P, s, vr);
  double V = sqrt(vr[0]*vr[0] + vr[1]*vr[1] + vr[2]*vr[2]);
  double rho = P.rho0 * exp(-(P.site_msl - s[2]) / 8500.0);
  double qb = 0.5 * rho * V * V;

  if (V > 0.5) {
    double cda = P.cda_body + 4 * P.cda_fin;
    if (t_chute >= 0) cda += P.cda_chute * clampd((t - t_chute) / P.t_chute_open, 0, 1);
    for (int i = 0; i < 3; i++) F[i] -= qb * cda * vr[i] / V;

    double a = atan2(vr[2], vr[0]);
    double b = asin(clampd(vr[1] / V, -1, 1));
    double ae = clampd(a + q * P.l_pitch / V, -P.a_stall, P.a_stall);
    double be = clampd(b - r * P.l_yaw / V, -P.a_stall, P.a_stall);

    // fins at x = -l: M = l Fz, N = -l Fy
    double Fz = -4 * qb * P.dCl * ae;
    double Fy = -4 * qb * P.dCl * be;
    F[2] += Fz; F[1] += Fy;
    Mo[1] += P.l_pitch * Fz;
    Mo[2] += -P.l_yaw * Fy;
    Mo[0] += -4 * qb * P.dCl * P.l_roll * P.l_roll * p / V;

    double sr = 0, sp = 0, sy = 0;
    for (int i = 0; i < 4; i++) {
      sr += P.G[0][i] * fin[i];
      sp += P.G[1][i] * fin[i];
      sy += P.G[2][i] * fin[i];
    }
    double Lc = qb * P.dCl * P.l_roll  * sr;
    double Mc = qb * P.dCl * P.l_pitch * sp;
    double Nc = qb * P.dCl * P.l_yaw   * sy;
    Mo[0] += Lc; Mo[1] += Mc; Mo[2] += Nc;
    F[2] += Mc / P.l_pitch;
    F[1] += -Nc / P.l_yaw;
  }

  // position, NED
  for (int i = 0; i < 3; i++) ds[i] = C[i][0]*u + C[i][1]*v + C[i][2]*w;
  // velocity, body
  ds[3] = F[0] / P.m + r*v - q*w;
  ds[4] = F[1] / P.m + p*w - r*u;
  ds[5] = F[2] / P.m + q*u - p*v;
  // attitude
  const double *qq = &s[6];
  ds[6] = 0.5 * (-p*qq[1] - q*qq[2] - r*qq[3]);
  ds[7] = 0.5 * ( p*qq[0] + r*qq[2] - q*qq[3]);
  ds[8] = 0.5 * ( q*qq[0] - r*qq[1] + p*qq[3]);
  ds[9] = 0.5 * ( r*qq[0] + q*qq[1] - p*qq[2]);
  // rates
  ds[10] = (Mo[0] + (I[1] - I[2]) * q * r) / I[0];
  ds[11] = (Mo[1] + (I[2] - I[0]) * r * p) / I[1];
  ds[12] = (Mo[2] + (I[0] - I[1]) * p * q) / I[2];
}

// specific force = all forces except gravity, / m. hanging or on the ground the
// tether/ground holds it up: reads 1 g up. falling: forces from deriv() minus gravity
void Plant::spec_force(double t, double f[3]) const {
  double C[3][3];
  dcm(C);
  for (int i = 0; i < 3; i++) f[i] = -P.g * C[2][i];
  if (!released) return;
  double ds[13];
  deriv(x, t, ds);
  double u = x[3], v = x[4], w = x[5], p = x[10], q = x[11], r = x[12];
  f[0] += ds[3] - (r*v - q*w);   // F/m = dv/dt minus the rotating-frame terms
  f[1] += ds[4] - (p*w - r*u);
  f[2] += ds[5] - (q*u - p*v);
}

void Plant::step(double dt, double t, const double fin_cmd_deg[4]) {
  // servo: first order lag, then rate limit
  for (int i = 0; i < 4; i++) {
    double target = fin_cmd_deg[i] / 57.2957795;
    double rate = P.tau > 0 ? (target - fin[i]) / P.tau : (target - fin[i]) / dt;
    double rmax = P.rate_max / 57.2957795;
    fin[i] += clampd(rate, -rmax, rmax) * dt;
  }

  if (!released) return;

  double k1[13], k2[13], k3[13], k4[13], tmp[13];
  deriv(x, t, k1);
  for (int i = 0; i < 13; i++) tmp[i] = x[i] + 0.5*dt*k1[i];
  deriv(tmp, t + 0.5*dt, k2);
  for (int i = 0; i < 13; i++) tmp[i] = x[i] + 0.5*dt*k2[i];
  deriv(tmp, t + 0.5*dt, k3);
  for (int i = 0; i < 13; i++) tmp[i] = x[i] + dt*k3[i];
  deriv(tmp, t + dt, k4);
  for (int i = 0; i < 13; i++) x[i] += dt/6.0 * (k1[i] + 2*k2[i] + 2*k3[i] + k4[i]);

  double n = sqrt(x[6]*x[6] + x[7]*x[7] + x[8]*x[8] + x[9]*x[9]);
  for (int i = 6; i < 10; i++) x[i] /= n;
}

}
