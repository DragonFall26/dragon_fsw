// SIL harness. compiles the real flight sketch against arduino mocks and
// flies it through the 6-DOF plant. flight files are not modified.

#include "Arduino.h"
#include "../dragon_flight.ino"

#include "plant.h"
#include "gps_mock.h"
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <filesystem>

namespace {

const double R2DEG = 57.2957795;
const double LAT0 = 30.2849, LON0 = -97.7341;   // arbitrary site
const double EARTH_R = 6371000.0;
const double REC_DT = 0.01;                      // truth log period, s
const double JUMP_DEG = 30.0;                    // imu step that counts as a jump

struct Opts {
  std::string mount = "ideal";   // ideal | body | nose-level
  double release = 0;            // s after setup() ends
  double wind_n = 0, wind_e = 0;
  double t_max = 60;
  double tau = 0.02, rate = 600;
  double alt = 500;
  double r0 = 3, p0 = 2, y0 = 2; // deg from nose-down trim
  int flip = -1;                 // servo whose real direction is reversed
  bool imu_fail = false;
  double kick_t = -1, kick_p = 0, kick_q = 0, kick_r = 0;   // s after release, deg/s
  std::string out = "out/default";
};

Opts O;
sil::Plant plant;
double t_release = -1;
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
         "           [--flip-servo 0-3] [--imu-fail] [--kick T,P,Q,R] [--out DIR]\n"
         "           [--gps-lag S] [--gps-tau S] [--gps-off] [--seed N]\n");
}

bool parse(int argc, char **argv) {
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> const char * { return i + 1 < argc ? argv[++i] : ""; };
    if      (a == "--mount")      O.mount = val();
    else if (a == "--release")    O.release = atof(val());
    else if (a == "--wind")       sscanf(val(), "%lf,%lf", &O.wind_n, &O.wind_e);
    else if (a == "--tmax")       O.t_max = atof(val());
    else if (a == "--tau")        O.tau = atof(val());
    else if (a == "--rate")       O.rate = atof(val());
    else if (a == "--alt")        O.alt = atof(val());
    else if (a == "--init")       sscanf(val(), "%lf,%lf,%lf", &O.r0, &O.p0, &O.y0);
    else if (a == "--flip-servo") O.flip = atoi(val());
    else if (a == "--imu-fail")   O.imu_fail = true;
    else if (a == "--kick")       sscanf(val(), "%lf,%lf,%lf,%lf", &O.kick_t, &O.kick_p, &O.kick_q, &O.kick_r);
    else if (a == "--out")        O.out = val();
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

  double r, p, y, a, b;
  plant.dev_euler(r, p, y);
  plant.alpha_beta(a, b);

  if (md == GUIDED) {
    max_roll  = std::max(max_roll,  fabs(r * R2DEG));
    max_pitch = std::max(max_pitch, fabs(p * R2DEG));
    max_yaw   = std::max(max_yaw,   fabs(y * R2DEG));
    n_guided++;
    for (int i = 0; i < 4; i++) if (fabs(fin[i]) >= FIN_LIM - 0.01f) { n_sat++; break; }
    if (isnan(st.roll) || isnan(cmd.d_roll)) n_nan++;
    float mr = st.roll * R2DEG, my = st.yaw * R2DEG;
    if (have_prev && (fabs(mr - prev_r) > JUMP_DEG || fabs(my - prev_y) > JUMP_DEG)) n_jump++;
    prev_r = mr; prev_y = my; have_prev = true;
  }

  fprintf(truth,
    "%.3f,%d,%.2f,%.2f,%.1f,%.2f,%.2f,"
    "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
    "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,"
    "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
    "%.2f,%.2f,%d,%.2f,%.2f,%.2f\n",
    t, md, plant.alt(), plant.airspeed(), plant.qbar(), a * R2DEG, b * R2DEG,
    r * R2DEG, p * R2DEG, y * R2DEG,
    plant.x[10] * R2DEG, plant.x[11] * R2DEG, plant.x[12] * R2DEG,
    st.roll * R2DEG, st.pitch * R2DEG, st.yaw * R2DEG,
    cmd.d_roll, cmd.d_pitch, cmd.d_yaw,
    fin[0], fin[1], fin[2], fin[3],
    plant.fin[0] * R2DEG, plant.fin[1] * R2DEG, plant.fin[2] * R2DEG, plant.fin[3] * R2DEG,
    plant.x[0], plant.x[1], plant.t_chute >= 0 ? 1 : 0,
    sil::gps_last_alt() - plant.P.site_msl, agl, h_est);
}

void summary() {
  printf("scenario  mount=%s release=+%.1fs wind=%.1f,%.1f tau=%.3f rate=%.0f flip=%d imu_fail=%d\n",
         O.mount.c_str(), O.release, O.wind_n, O.wind_e, O.tau, O.rate, O.flip, (int)O.imu_fail);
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

sil::ImuOut sil::imu_read() {
  double r, p, y, w[3] = {plant.x[10], plant.x[11], plant.x[12]}, ws[3];
  if (O.mount == "ideal") {
    // what the flight code assumes: euler about nose-down trim, body rates
    plant.dev_euler(r, p, y);
    for (int i = 0; i < 3; i++) ws[i] = w[i];
  } else {
    // sensor->body. body: sensor x along nose. nose-level: sensor z along nose.
    double S[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
    if (O.mount == "nose-level") {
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
    for (int i = 0; i < 3; i++) ws[i] = S[0][i]*w[0] + S[1][i]*w[1] + S[2][i]*w[2];
  }
  sil::ImuOut o;
  o.heading = (float)fmod(y * R2DEG + 360.0, 360.0);
  o.roll  = (float)(r * R2DEG);
  o.pitch = (float)(p * R2DEG);
  o.gx = (float)ws[0]; o.gy = (float)ws[1]; o.gz = (float)ws[2];
  return o;
}

void sil::advance_us(uint64_t us) {
  while (us > 0 && !impact) {
    uint64_t chunk = us < 1000 ? us : 1000;
    double t = sil::t_us * 1e-6;
    double dt = chunk * 1e-6;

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
    "fc1,fc2,fc3,fc4,fa1,fa2,fa3,fa4,north,east,chute,gps_alt,v2_agl,v2_h_est\n");

  plant.P.tau = O.tau;
  plant.P.rate_max = O.rate;
  plant.P.wind_n[0] = O.wind_n;
  plant.P.wind_n[1] = O.wind_e;
  if (O.flip >= 0 && O.flip < 4) plant.P.dir[O.flip] = -plant.P.dir[O.flip];
  plant.init(O.alt, O.r0 / R2DEG, O.p0 / R2DEG, O.y0 / R2DEG);
  sil::imu_present = !O.imu_fail;
  sil::gps_init();

  setup();
  t_release = sil::t_us * 1e-6 + O.release;

  while (!impact && sil::t_us * 1e-6 < O.t_max) {
    loop();
    sil::advance_us(1000);
  }

  fclose(truth);
  fclose(sil::serial_out);
  summary();
  return 0;
}
