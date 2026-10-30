#ifndef PLANT_H
#define PLANT_H

// 6-DOF rigid body, nose-down fall. body x = nose, NED world frame.
// numbers from the paper / calc_k.py unless noted.

namespace sil {

struct PlantParams {
  double m        = 2.20;         // docs/node_parameters.md (estimate). paper 1.64
  double g        = 9.81;
  double rho0     = 1.225;
  double site_msl = 0.0;          // ground elevation, m
  double D        = 0.115;
  double Lb       = 0.785;
  double l_pitch  = 0.30;         // same guesses as dragon_flight/calc_k.py
  double l_yaw    = 0.30;
  double l_roll   = 0.1245;
  double dCl      = 0.0003 * 57.2957795;   // m^2/rad per fin, eq 13 slope
  double a_stall  = 23.0 / 57.2957795;     // edge of wind tunnel data
  double cda_body = 0.40 * 3.14159265 * 0.0575 * 0.0575;
  double cda_fin  = 0.0016;                // eq 14 at a=0, per fin
  double cda_chute = 0.8;                  // guess, ~6 m/s under canopy
  double t_chute_open = 0.5;               // s from pin high to full drag

  // servo, physical truth (flight code has its own guesses)
  double trim_us[4] = {1500, 1500, 1500, 1500};
  double us_per_deg = 10.0;
  double dir[4]     = {+1, +1, +1, +1};
  double tau        = 0.02;                // s, first order lag
  double rate_max   = 600.0;               // deg/s

  // fin geometry, moment sign per fin. transpose of the flight mixer = wired right.
  double G[3][4] = {
    {+1, -1, +1, -1},   // roll
    {+1,  0, -1,  0},   // pitch
    { 0, +1,  0, -1}    // yaw
  };

  double wind_n[3] = {0, 0, 0};            // NED, m/s
};

struct Plant {
  PlantParams P;
  double I[3];
  // state: pos NED, vel body, quat body->NED (w x y z), rates body
  double x[13];
  double fin[4] = {0, 0, 0, 0};            // actual deflection, rad
  bool   released = false;
  double t_chute = -1;                     // time pin went high, -1 = not yet

  void init(double alt, double roll0, double pitch0, double yaw0);
  void step(double dt, double t, const double fin_cmd_deg[4]);

  double alt() const { return -x[2]; }
  double airspeed() const;
  double qbar() const;
  void   alpha_beta(double &a, double &b) const;
  void   dcm(double C[3][3]) const;
  void   dev_euler(double &roll, double &pitch, double &yaw) const;   // about nose-down trim
  void   spec_force(double t, double f[3]) const;   // what an accelerometer reads, body, m/s^2

private:
  void deriv(const double *s, double t, double *ds) const;
};

void quat_to_dcm(const double q[4], double C[3][3]);
void dcm_to_euler(const double C[3][3], double &roll, double &pitch, double &yaw);
void trim_dcm(double C[3][3]);   // nose-down reference, body->NED

}

#endif
