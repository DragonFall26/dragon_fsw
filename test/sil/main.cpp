// SIL harness. compiles the real flight sketch against arduino mocks and
// flies it through the 6-DOF plant. flight files are not modified.

#include "Arduino.h"
#include "../../dragon_flight/dragon_flight.ino"

#include "plant.h"
#include "gps_mock.h"
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <filesystem>
#include <random>

namespace {

const double R2DEG = 57.2957795;
const double LAT0 = 30.2849, LON0 = -97.7341;   // arbitrary site
const double EARTH_R = 6371000.0;
const double REC_DT = 0.01;                      // truth log period, s
const double JUMP_DEG = 30.0;                    // imu step that counts as a jump

struct Opts {
  std::string mount = "ideal";   // ideal | body | nose-level
  double release = -1;           // s after setup() ends (V1 style). -1 = when the tether burns through
  double launch = 240;           // s after boot the balloon lets go of the ground
  double ascent = 4;             // m/s balloon climb. guess
  double burn = 0.3;             // s of tether pin HIGH to burn through the line. guess, unmeasured
  double wind_n = 0, wind_e = 0;
  double t_max = 600;
  double tau = 0.02, rate = 600;
  double alt = 0;                // m, start on the ground
  double r0 = 3, p0 = 2, y0 = 2; // deg from nose-down trim
  int flip = -1;                 // servo whose real direction is reversed
  bool imu_fail = false;
  bool mag_cal = false;          // boot with bno offsets saved, so f guide can steer
  double kick_t = -1, kick_p = 0, kick_q = 0, kick_r = 0;   // s after release, deg/s
  std::string out = "out/default";
  std::vector<std::string> cmds;   // typed on usb right after setup(), e.g. "ceiling 700"
};

Opts O;
sil::Plant plant;
double t_release = -1;
double t_tether_on = -1;
FILE *truth = nullptr;

bool   impact = false;
double t_impact = -1, v_impact = 0;
double t_chute_pin = -1, alt_chute_pin = 0;
int    last_mode = -1;
double next_rec = 0, next_gps = 0;

struct Event { double t, alt; std::string what; };
std::vector<Event> events;

// guided-phase stats
double max_roll = 0, max_pitch = 0, max_yaw = 0;
long   n_guided = 0, n_sat = 0, n_jump = 0, n_nan = 0;
bool   have_prev = false;
float  prev_r = 0, prev_y = 0;

void usage() {
  printf("usage: sil [--mount ideal|body|nose-level] [--release S] [--wind N,E]\n"
         "           [--tmax S] [--tau S] [--rate DEG/S] [--alt M] [--init R,P,Y]\n"
         "           [--flip-servo 0-3] [--imu-fail] [--mag-cal] [--kick T,P,Q,R] [--out DIR]\n"
         "           [--gps-lag S] [--gps-tau S] [--gps-off] [--seed N]\n"
         "           [--cmd \"LINE\"]...   ground command typed after setup(), repeatable\n");
}

bool parse(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> const char * { return i + 1 < argc ? argv[++i] : ""; };
    if      (a == "--mount")      O.mount = val();
    else if (a == "--release")    O.release = atof(val());
    else if (a == "--launch")     O.launch = atof(val());
    else if (a == "--ascent")     O.ascent = atof(val());
    else if (a == "--burn")       O.burn = atof(val());
    else if (a == "--wind")       sscanf(val(), "%lf,%lf", &O.wind_n, &O.wind_e);
    else if (a == "--tmax")       O.t_max = atof(val());
    else if (a == "--tau")        O.tau = atof(val());
    else if (a == "--rate")       O.rate = atof(val());
    else if (a == "--alt")        O.alt = atof(val());
    else if (a == "--init")       sscanf(val(), "%lf,%lf,%lf", &O.r0, &O.p0, &O.y0);
    else if (a == "--flip-servo") O.flip = atoi(val());
    else if (a == "--imu-fail")   O.imu_fail = true;
    else if (a == "--mag-cal")    O.mag_cal = true;
    else if (a == "--kick")       sscanf(val(), "%lf,%lf,%lf,%lf", &O.kick_t, &O.kick_p, &O.kick_q, &O.kick_r);
    else if (a == "--out")        O.out = val();
    else if (a == "--cmd")        O.cmds.push_back(val());
    else if (a == "--gps-lag")    sil::gps_p.lag_s = atof(val());
    else if (a == "--gps-off")    sil::gps_p.off = true;
    else if (a == "--seed")       sil::gps_p.seed = (unsigned)atoi(val());
    else if (a == "--gps-tau")    sil::gps_p.err_tau = atof(val());
    else { usage(); return false; }
  }
  if (O.mount != "ideal" && O.mount != "body" && O.mount != "nose-level") { usage(); return false; }
  return true;
}

void event(double t, const std::string &what) { events.push_back({t, plant.alt(), what}); }

void record(double t) {
  int md = (int)mode;
  if (md != last_mode) {
    if (last_mode >= 0) event(t, std::string(MODE_NAME[last_mode]) + " -> " + MODE_NAME[md]);
    last_mode = md;
  }

  double r, p, y, a, b, f[3];
  plant.dev_euler(r, p, y);
  plant.spec_force(t, f);
  double fmag = sqrt(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]);
  plant.alpha_beta(a, b);

  // what the flight code sees, as euler from nose-down trim like the truth columns
  double mq[4] = {st.quat[0], st.quat[1], st.quat[2], st.quat[3]}, MC[3][3], T[3][3], MD[3][3];
  double m_r, m_p, m_y;
  sil::quat_to_dcm(mq, MC);
  sil::trim_dcm(T);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      MD[i][j] = 0;
      for (int k = 0; k < 3; k++) MD[i][j] += T[k][i] * MC[k][j];
    }
  sil::dcm_to_euler(MD, m_r, m_p, m_y);

  if (md == GUIDED) {
    max_roll  = std::max(max_roll,  fabs(r * R2DEG));
    max_pitch = std::max(max_pitch, fabs(p * R2DEG));
    max_yaw   = std::max(max_yaw,   fabs(y * R2DEG));
    n_guided++;
    for (int i = 0; i < 4; i++) if (fabs(fin[i]) >= FIN_LIM - 0.01f) { n_sat++; break; }
    if (isnan(st.quat[0]) || isnan(cmd.d_roll)) n_nan++;
    float mr = m_r * R2DEG, my = m_y * R2DEG;
    if (have_prev && (fabs(mr - prev_r) > JUMP_DEG || fabs(my - prev_y) > JUMP_DEG)) n_jump++;
    prev_r = mr; prev_y = my; have_prev = true;
  }

  fprintf(truth,
    "%.3f,%d,%.2f,%.2f,%.1f,%.2f,%.2f,"
    "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
    "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
    "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
    "%.2f,%.2f,%d,%.2f,%.2f,%.2f,%d,%d,%.2f,%.2f,%d\n",
    t, md, plant.alt(), plant.airspeed(), plant.qbar(), a * R2DEG, b * R2DEG,
    r * R2DEG, p * R2DEG, y * R2DEG,
    plant.x[10] * R2DEG, plant.x[11] * R2DEG, plant.x[12] * R2DEG,
    m_r * R2DEG, m_p * R2DEG, m_y * R2DEG,
    cmd.d_roll, cmd.d_pitch, cmd.d_yaw,
    fin[0], fin[1], fin[2], fin[3],
    plant.fin[0] * R2DEG, plant.fin[1] * R2DEG, plant.fin[2] * R2DEG, plant.fin[3] * R2DEG,
    plant.x[0], plant.x[1], plant.t_chute >= 0 ? 1 : 0,
    sil::gps_last_alt() - plant.P.site_msl, agl, h_est,
    sil::pins[PIN_TETHER], sil::pins[PIN_PARA], fmag, accMag, st.valid ? 1 : 0);
}

void summary() {
  printf("scenario  mount=%s wind=%.1f,%.1f tau=%.3f rate=%.0f flip=%d imu_fail=%d mag_cal=%d seed=%u\n",
         O.mount.c_str(), O.wind_n, O.wind_e, O.tau, O.rate, O.flip, (int)O.imu_fail, (int)O.mag_cal, sil::gps_p.seed);
  if (O.release >= 0) printf("          release on a timer, +%.1f s after setup (V1 style)\n", O.release);
  else printf("          launch %.0f s, ascent %.1f m/s, tether burn %.2f s, gps lag %.2f s\n",
              O.launch, O.ascent, O.burn, sil::gps_p.lag_s);
  for (auto &c : O.cmds) printf("          cmd \"%s\"\n", c.c_str());
  if (O.kick_p || O.kick_q || O.kick_r)
    printf("          kick p,q,r = %.0f,%.0f,%.0f deg/s\n", O.kick_p, O.kick_q, O.kick_r);
  for (auto &e : events) printf("  t=%6.2f s  alt=%6.1f m  %s\n", e.t, e.alt, e.what.c_str());
  if (impact)
    printf("  IMPACT     t=%.2f s  v=%.1f m/s  mode=%s  chute=%s\n", t_impact, v_impact,
           MODE_NAME[(int)mode], t_chute_pin < 0 ? "never fired" : "fired");
  else
    printf("  no impact by t=%.0f s\n", O.t_max);
  if (n_guided) {
    printf("  guided: max |roll| %.1f  |pitch| %.1f  |yaw| %.1f deg (true, from trim)\n",
           max_roll, max_pitch, max_yaw);
    printf("          fins saturated %.0f%% of samples, imu jumps >%.0f deg: %ld, nan: %ld\n",
           100.0 * n_sat / n_guided, JUMP_DEG, n_jump, n_nan);
  } else {
    printf("  guided: never entered\n");
  }
  printf("  gps: %ld bytes dropped by a full uart buffer, last at t=%.2f s\n", sil::gps_dropped(), sil::gps_last_drop_t());
  printf("  logs: %s/truth.csv  %s/serial.log\n", O.out.c_str(), O.out.c_str());
}

}

// ---- hooks the mocks call ----

// bno055 noise (H1). gyro measured on the bench (TC-20261013-1715, sigma <= 0.006), others guesses
const double IMU_EUL_SIGMA = 0.05;    // deg, guess
const double IMU_GYR_SIGMA = 0.006;   // rad/s, measured upper bound
const double IMU_ACC_SIGMA = 0.02;    // m/s^2, guess
std::mt19937 imu_rng;
std::normal_distribution<double> imu_n01(0.0, 1.0);

// adafruit lib output steps: euler 1/16 deg, gyro 1/16 dps (in rad/s), accel 0.01 m/s^2
double quant(double v, double step) { return step * std::round(v / step); }

// unit quaternion of a dcm, same convention as sil::quat_to_dcm
static void dcm_to_quat(const double C[3][3], double q[4]) {
  double tr = C[0][0] + C[1][1] + C[2][2];
  if (tr > 0) {
    double s = 2 * sqrt(tr + 1);
    q[0] = s / 4; q[1] = (C[2][1] - C[1][2]) / s; q[2] = (C[0][2] - C[2][0]) / s; q[3] = (C[1][0] - C[0][1]) / s;
  } else if (C[0][0] > C[1][1] && C[0][0] > C[2][2]) {
    double s = 2 * sqrt(1 + C[0][0] - C[1][1] - C[2][2]);
    q[0] = (C[2][1] - C[1][2]) / s; q[1] = s / 4; q[2] = (C[0][1] + C[1][0]) / s; q[3] = (C[0][2] + C[2][0]) / s;
  } else if (C[1][1] > C[2][2]) {
    double s = 2 * sqrt(1 + C[1][1] - C[0][0] - C[2][2]);
    q[0] = (C[0][2] - C[2][0]) / s; q[1] = (C[0][1] + C[1][0]) / s; q[2] = s / 4; q[3] = (C[1][2] + C[2][1]) / s;
  } else {
    double s = 2 * sqrt(1 + C[2][2] - C[0][0] - C[1][1]);
    q[0] = (C[1][0] - C[0][1]) / s; q[1] = (C[0][2] + C[2][0]) / s; q[2] = (C[1][2] + C[2][1]) / s; q[3] = s / 4;
  }
}

sil::ImuOut sil::imu_read() {
  double r, p, y, w[3] = {plant.x[10], plant.x[11], plant.x[12]}, ws[3];
  double f[3], fs[3];
  plant.spec_force(sil::t_us * 1e-6, f);
  // sensor->body (v_body = S v_sensor). ideal: what the flight code assumes,
  // sensor z along nose, body y = sensor x (Q_BODY_TO_SENSOR). body: sensor x along nose.
  // nose-level: sensor z along nose, other axes differ from the flight code's guess.
  double S[3][3] = {{0,0,1},{1,0,0},{0,1,0}};
  if (O.mount == "body") {
    double R[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
    memcpy(S, R, sizeof S);
  } else if (O.mount == "nose-level") {
    double R[3][3] = {{0,0,1},{0,1,0},{-1,0,0}};
    memcpy(S, R, sizeof S);
  }
  double C[3][3], Cs[3][3];
  plant.dcm(C);
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      Cs[i][j] = 0;
      for (int k = 0; k < 3; k++) Cs[i][j] += C[i][k] * S[k][j];
    }
  sil::dcm_to_euler(Cs, r, p, y);
  for (int i = 0; i < 3; i++) {
    ws[i] = S[0][i]*w[0] + S[1][i]*w[1] + S[2][i]*w[2];
    fs[i] = S[0][i]*f[0] + S[1][i]*f[1] + S[2][i]*f[2];
  }
  // bno quaternion is sensor -> ENU. NED -> ENU swaps x/y and flips z
  double Ce[3][3], qe[4];
  for (int j = 0; j < 3; j++) { Ce[0][j] = Cs[1][j]; Ce[1][j] = Cs[0][j]; Ce[2][j] = -Cs[2][j]; }
  dcm_to_quat(Ce, qe);
  sil::ImuOut o;
  const double EUL = 1.0 / 16, GYR = 1.0 / 16 / R2DEG, ACC = 0.01;
  auto n = [](double s) { return s * imu_n01(imu_rng); };
  o.heading = (float)quant(fmod(y * R2DEG + n(IMU_EUL_SIGMA) + 360.0, 360.0), EUL);
  o.roll  = (float)quant(r * R2DEG + n(IMU_EUL_SIGMA), EUL);
  o.pitch = (float)quant(p * R2DEG + n(IMU_EUL_SIGMA), EUL);
  o.gx = (float)quant(ws[0] + n(IMU_GYR_SIGMA), GYR);
  o.gy = (float)quant(ws[1] + n(IMU_GYR_SIGMA), GYR);
  o.gz = (float)quant(ws[2] + n(IMU_GYR_SIGMA), GYR);
  o.ax = (float)quant(fs[0] + n(IMU_ACC_SIGMA), ACC);
  o.ay = (float)quant(fs[1] + n(IMU_ACC_SIGMA), ACC);
  o.az = (float)quant(fs[2] + n(IMU_ACC_SIGMA), ACC);
  // same angle noise as the euler outputs, then the chip's 1/2^14 step
  const double QSTEP = 1.0 / 16384, qs = IMU_EUL_SIGMA / R2DEG / 2;
  double qn[4] = {qe[0], qe[1] + n(qs), qe[2] + n(qs), qe[3] + n(qs)};
  double nn = sqrt(qn[0]*qn[0] + qn[1]*qn[1] + qn[2]*qn[2] + qn[3]*qn[3]);
  o.qw = (float)quant(qn[0] / nn, QSTEP); o.qx = (float)quant(qn[1] / nn, QSTEP);
  o.qy = (float)quant(qn[2] / nn, QSTEP); o.qz = (float)quant(qn[3] / nn, QSTEP);
  return o;
}

void sil::advance_us(uint64_t us) {
  while (us > 0 && !impact) {
    uint64_t chunk = us < 1000 ? us : 1000;
    double t = sil::t_us * 1e-6;
    double dt = chunk * 1e-6;

    if (!plant.released) {
      // H5: ground, then balloon ascent. hangs nose-down from the tether.
      // once launched the free balloon drifts with the wind (V2's wind estimate reads this)
      bool up = t > O.launch;
      double h = O.alt + (up ? O.ascent * (t - O.launch) : 0);
      double v[3] = {up ? O.wind_n : 0, up ? O.wind_e : 0, up ? -O.ascent : 0}, C[3][3];
      plant.dcm(C);
      plant.x[0] += v[0] * dt;
      plant.x[1] += v[1] * dt;
      plant.x[2] = -h;
      for (int i = 0; i < 3; i++) plant.x[3 + i] = C[0][i] * v[0] + C[1][i] * v[1] + C[2][i] * v[2];
      if (sil::pins[PIN_TETHER]) {
        if (t_tether_on < 0) { t_tether_on = t; event(t, "tether pin HIGH"); }
      } else {
        t_tether_on = -1;
      }
      if (O.release < 0 && t_tether_on >= 0 && t - t_tether_on >= O.burn) t_release = t;
    }
    if (!plant.released && t_release >= 0 && t >= t_release) {
      plant.released = true;
      event(t, "release");
    }
    if (sil::pins[PIN_PARA] && t_chute_pin < 0) {
      t_chute_pin = t;
      if (plant.released) plant.t_chute = t;
      event(t, "chute pin HIGH");
    }

    if (O.kick_t >= 0 && plant.released && t >= t_release + O.kick_t) {
      plant.x[10] += O.kick_p / R2DEG;
      plant.x[11] += O.kick_q / R2DEG;
      plant.x[12] += O.kick_r / R2DEG;
      O.kick_t = -1;
      event(t, "kick");
    }

    double cmd_deg[4];
    for (int i = 0; i < 4; i++) {
      int pw = sil::servo_us[SV_PIN[i]];
      cmd_deg[i] = pw ? plant.P.dir[i] * (pw - plant.P.trim_us[i]) / plant.P.us_per_deg : 0;
    }
    plant.step(dt, t, cmd_deg);

    sil::t_us += chunk;
    us -= chunk;
    sil::timers_run();
    t = sil::t_us * 1e-6;

    if (t >= next_gps) {
      next_gps += 0.1;
      double C[3][3], v[3];
      plant.dcm(C);
      for (int i = 0; i < 3; i++) v[i] = C[i][0]*plant.x[3] + C[i][1]*plant.x[4] + C[i][2]*plant.x[5];
      sil::gps_epoch(t,
        LAT0 + plant.x[0] / EARTH_R * R2DEG,
        LON0 + plant.x[1] / (EARTH_R * cos(LAT0 / R2DEG)) * R2DEG,
        plant.P.site_msl + plant.alt(), v[0], v[1], v[2]);
    }
    if (t >= next_rec) { next_rec += REC_DT; record(t); }

    if (plant.released && plant.alt() <= 0) {
      impact = true;
      t_impact = t;
      v_impact = sqrt(plant.x[3]*plant.x[3] + plant.x[4]*plant.x[4] + plant.x[5]*plant.x[5]);
      record(t);
    }
  }
}

int main(int argc, char **argv) {
  if (!parse(argc, argv)) return 1;
  std::filesystem::create_directories(O.out);
  sil::serial_out = fopen((O.out + "/serial.log").c_str(), "w");
  truth = fopen((O.out + "/truth.csv").c_str(), "w");
  if (!sil::serial_out || !truth) { perror("open logs"); return 1; }
  fprintf(truth,
    "t,mode,alt,V,qbar,alpha,beta,roll,pitch,yaw,p,q,r,"
    "meas_roll,meas_pitch,meas_yaw,cmd_roll,cmd_pitch,cmd_yaw,"
    "fc1,fc2,fc3,fc4,fa1,fa2,fa3,fa4,north,east,chute,gps_alt,v2_agl,v2_h_est,"
    "pin_tether,pin_para,acc_true,v2_acc,v2_valid\n");

  plant.P.tau = O.tau;
  plant.P.rate_max = O.rate;
  plant.P.wind_n[0] = O.wind_n;
  plant.P.wind_n[1] = O.wind_e;
  if (O.flip >= 0 && O.flip < 4) plant.P.dir[O.flip] = -plant.P.dir[O.flip];
  plant.init(O.alt, O.r0 / R2DEG, O.p0 / R2DEG, O.y0 / R2DEG);
  sil::imu_present = !O.imu_fail;
  if (O.mag_cal) sil::mag_cal_bytes = sizeof(adafruit_bno055_offsets_t);
  sil::gps_init();
  imu_rng.seed(sil::gps_p.seed + 1000);

  setup();
  for (auto &c : O.cmds) sil::usb_type(c.c_str());
  if (O.release >= 0) t_release = sil::t_us * 1e-6 + O.release;

  while (!impact && sil::t_us * 1e-6 < O.t_max) {
    loop();
    sil::advance_us(1000);
  }

  fclose(truth);
  fclose(sil::serial_out);
  summary();
  return 0;
}
