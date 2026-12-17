#include "fc_cli.h"
#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace qn {
namespace {

void say(TextSink& o, const char* fmt, ...) {
  char b[320];  // telemetry line: 30 columns, worst case well under this
  va_list a;
  va_start(a, fmt);
  vsnprintf(b, sizeof b, fmt, a);
  va_end(a);
  o.write(b);
  o.write("\n");
}

bool parseF(const char* s, float* v) {
  char* e;
  double d = strtod(s, &e);
  if (e == s || *e || d != d || d > 1e9 || d < -1e9) return false;
  *v = (float)d;
  return true;
}
bool parseI(const char* s, int* v) {
  char* e;
  long l = strtol(s, &e, 10);
  if (e == s || *e || l < -1000000 || l > 1000000) return false;
  *v = (int)l;
  return true;
}
// Decimal degrees -> e7 by digit, no float rounding. At most 7 decimals, |deg| <= max_deg.
bool parseE7(const char* s, int max_deg, int32_t* out) {
  bool neg = false;
  if (*s == '-' || *s == '+') neg = *s++ == '-';
  int64_t ip = 0, frac = 0;
  int nd = 0, nf = 0;
  for (; isdigit((unsigned char)*s); s++) { if (++nd > 4) return false; ip = ip * 10 + (*s - '0'); }
  if (*s == '.') {
    for (s++; isdigit((unsigned char)*s); s++) { if (++nf > 7) return false; frac = frac * 10 + (*s - '0'); }
  }
  if (*s || (nd == 0 && nf == 0)) return false;
  for (; nf < 7; nf++) frac *= 10;
  int64_t v = ip * 10000000 + frac;
  if (v > (int64_t)max_deg * 10000000) return false;
  *out = (int32_t)(neg ? -v : v);
  return true;
}

const char* kModes[] = {"ANGLE", "ALTHOLD", "POSHOLD", "AUTO"};
const char* kNav[] = {"IDLE", "KE_WP", "TAHAN", "TAHAN_TERUS", "RTH", "MENDARAT", "MENDARAT_SELESAI"};
const char* kAct[] = {"WAYPOINT", "HOLD", "LAND", "RTH"};

const char* kHelp[] = {
    "help                         daftar perintah",
    "status [loop|gps|imu|nav]    ringkasan keadaan",
    "tele <hz>|off                telemetri CSV (1-50 Hz)",
    "arm | disarm | kill          kill = motor mati segera",
    "takeoff <m>                  naik ke ketinggian lalu POSHOLD",
    "mode angle|althold|poshold   ganti mode (CH6 izin ON)",
    "wp add <lat> <lon> <alt> [kecepatan]   tambah waypoint",
    "wp hold <lat> <lon> <alt> <detik>      tahan di titik",
    "wp land <lat> <lon>          mendarat di titik",
    "wp rth                       kembali ke home",
    "wp here [alt]                titik di posisi drone sekarang",
    "wp list | wp del <n> | wp clear",
    "mission start|pause|resume|abort|goto <n>|save|load",
    "rth | land",
    "set <nama> <nilai> | get <nama> | dump | save | defaults",
    "calib acc|level|mag|mag stop (hanya disarm)",
    "motor test <1-4|all> <us> <detik>  (hanya disarm, maks 1300 us, 5 s; LEPAS BALING-BALING)",
};

}  // namespace

void Cli::execute(const char* line, FlightCore& fc, TextSink& o) {
  char buf[MAX_LINE + 1];
  size_t n = strlen(line);
  while (n && (line[n - 1] == '\r' || line[n - 1] == '\n')) n--;
  if (n > (size_t)MAX_LINE) { say(o, "ERR baris terlalu panjang (maks %d)", MAX_LINE); return; }
  for (size_t i = 0; i < n; i++) buf[i] = (char)tolower((unsigned char)line[i]);
  buf[n] = 0;
  char* a[9];
  int argc = 0;
  for (char* p = strtok(buf, " \t"); p; p = strtok(nullptr, " \t")) {
    if (argc == 9) { say(o, "ERR terlalu banyak argumen"); return; }
    a[argc++] = p;
  }
  if (!argc) return;
  const char* c = a[0];
  char why[64] = "";
  auto is = [&](const char* s) { return !strcmp(c, s); };
  auto res = [&](bool ok) {
    if (ok) say(o, "OK");
    else say(o, "ERR %s", why[0] ? why : "ditolak");
  };
  auto usage = [&](const char* u) { say(o, "ERR pemakaian: %s", u); };
  auto armedErr = [&]() { say(o, "ERR ditolak saat armed, disarm dulu"); };
  bool armed = fc.isArmed();
  Settings& s = fc.settings();

  if (is("help")) {
    say(o, "OK daftar perintah:");
    for (const char* h : kHelp) say(o, "%s", h);
  } else if (is("status")) {
    const Telemetry& t = fc.telem();
    const char* w = argc > 1 ? a[1] : "";
    if (*w && strcmp(w, "loop") && strcmp(w, "gps") && strcmp(w, "imu") && strcmp(w, "nav")) {
      usage("status [loop|gps|imu|nav]");
      return;
    }
    say(o, "OK %s | %s | mode %s | rc %s | vbat %.2f V", t.rig_mode ? "RIG MODE" : "MODE TERBANG",
        t.armed ? "ARMED" : "disarmed", kModes[(int)t.mode], t.rc_ok ? "ok" : "HILANG", t.vbat);
    if (!*w || !strcmp(w, "loop"))
      say(o, "loop: rata-rata %.0f us, maks %.0f us, overrun %u", t.loop_dt_mean_us, t.loop_dt_max_us, (unsigned)t.overruns);
    if (!*w || !strcmp(w, "gps"))
      say(o, "gps: sat %d, fix %d, hacc %.1f m, xy %s, home %s", t.gps_sats, t.gps_fix, t.gps_hacc,
          t.xy_valid ? "valid" : "belum", t.home_set ? "ada" : "belum");
    if (!*w || !strcmp(w, "imu"))
      say(o, "imu: roll %.1f pitch %.1f hdg %.1f deg, gyro %.0f %.0f %.0f dps", t.roll, t.pitch, t.heading,
          t.rate[0], t.rate[1], t.rate[2]);
    if (!*w || !strcmp(w, "nav"))
      say(o, "nav: %s wp %d jarak %.1f m, alt %.1f m, N %.1f E %.1f", kNav[(int)t.nav_state], t.wp_index,
          t.wp_dist, t.alt_up, t.pos.x, t.pos.y);
  } else if (is("tele")) {
    int hz;
    if (argc != 2) usage("tele <hz>|off");
    else if (!strcmp(a[1], "off")) { tele_hz_ = 0; say(o, "OK tele off"); }
    else if (!parseI(a[1], &hz)) usage("tele <hz>|off");
    else { tele_hz_ = hz < 1 ? 1 : hz > 50 ? 50 : hz; say(o, "OK tele %d Hz", tele_hz_); }
  } else if (is("arm")) res(fc.cmdArm(why, sizeof why));
  else if (is("disarm")) res(fc.cmdDisarm(why, sizeof why));
  else if (is("kill")) res(fc.cmdKill());
  else if (is("takeoff")) {
    float m;
    if (argc != 2 || !parseF(a[1], &m)) usage("takeoff <meter>");
    else res(fc.cmdTakeoff(m, why, sizeof why));
  } else if (is("mode")) {
    if (argc != 2) usage("mode angle|althold|poshold");
    else if (!strcmp(a[1], "angle")) res(fc.cmdMode(FlightMode::Angle, why, sizeof why));
    else if (!strcmp(a[1], "althold")) res(fc.cmdMode(FlightMode::AltHold, why, sizeof why));
    else if (!strcmp(a[1], "poshold")) res(fc.cmdMode(FlightMode::PosHold, why, sizeof why));
    else usage("mode angle|althold|poshold");
  } else if (is("wp")) {
    const char* w = argc > 1 ? a[1] : "";
    Wp wp{};
    int idx;
    bool ok = true;
    if (!strcmp(w, "add") && (argc == 5 || argc == 6)) {
      wp.action = WpAction::Waypoint;
      ok = parseE7(a[2], 90, &wp.lat_e7) && parseE7(a[3], 180, &wp.lon_e7) && parseF(a[4], &wp.alt_m) &&
           (argc == 5 || (parseF(a[5], &wp.speed_mps) && wp.speed_mps >= 0));
    } else if (!strcmp(w, "hold") && argc == 6) {
      wp.action = WpAction::Hold;
      ok = parseE7(a[2], 90, &wp.lat_e7) && parseE7(a[3], 180, &wp.lon_e7) && parseF(a[4], &wp.alt_m) &&
           parseF(a[5], &wp.param) && wp.param >= 0;
    } else if (!strcmp(w, "land") && argc == 4) {
      wp.action = WpAction::Land;
      ok = parseE7(a[2], 90, &wp.lat_e7) && parseE7(a[3], 180, &wp.lon_e7);
    } else if (!strcmp(w, "rth") && argc == 2) {
      wp.action = WpAction::Rth;
    } else if (!strcmp(w, "here") && argc <= 3) {
      wp.action = WpAction::Waypoint;
      wp.alt_m = fc.telem().alt_up;
      if (argc == 3 && !parseF(a[2], &wp.alt_m)) ok = false;
      else if (!fc.hereLatLon(&wp.lat_e7, &wp.lon_e7)) { say(o, "ERR posisi belum valid"); return; }
    } else if (!strcmp(w, "list") && argc == 2) {
      Mission& m = fc.mission();
      say(o, "OK %d waypoint", m.count());
      for (int i = 0; i < m.count(); i++) {
        const Wp& x = m.at(i);
        say(o, "%d %s lat_e7=%d lon_e7=%d alt=%.1f param=%.1f", i + 1, kAct[(int)x.action], (int)x.lat_e7,
            (int)x.lon_e7, x.alt_m, x.param);
      }
      return;
    } else if (!strcmp(w, "clear") && argc == 2) {
      fc.mission().clear();
      say(o, "OK");
      return;
    } else if (!strcmp(w, "del") && argc == 3) {
      if (!parseI(a[2], &idx) || !fc.mission().remove(idx - 1)) say(o, "ERR nomor waypoint salah");
      else say(o, "OK");
      return;
    } else {
      usage("wp add|hold|land|rth|here|list|del|clear (lihat help)");
      return;
    }
    if (!ok) { say(o, "ERR angka tidak valid"); return; }
    if (fc.mission().count() >= Mission::MAX) say(o, "ERR misi penuh (maks %d)", Mission::MAX);
    else if (!fc.mission().add(wp)) say(o, "ERR ketinggian WP harus 1..120 m dari home");
    else say(o, "OK waypoint %d", fc.mission().count());
  } else if (is("mission")) {
    const char* w = argc > 1 ? a[1] : "";
    int idx;
    if (!strcmp(w, "start")) res(fc.cmdMissionStart(why, sizeof why));
    else if (!strcmp(w, "pause")) res(fc.cmdMissionPause());
    else if (!strcmp(w, "resume")) res(fc.cmdMissionResume(why, sizeof why));
    else if (!strcmp(w, "abort")) res(fc.cmdMissionAbort());
    else if (!strcmp(w, "goto")) {
      if (argc != 3 || !parseI(a[2], &idx)) usage("mission goto <n>");
      else res(fc.cmdMissionGoto(idx - 1, why, sizeof why));
    } else if (!strcmp(w, "save") || !strcmp(w, "load")) {
      if (armed) armedErr();
      else {
        (w[0] == 's' ? msave_ : mload_) = true;
        say(o, "OK");
      }
    } else usage("mission start|pause|resume|abort|goto <n>|save|load");
  } else if (is("rth")) res(fc.cmdRth(why, sizeof why));
  else if (is("land")) res(fc.cmdLand(why, sizeof why));
  else if (is("set")) {
    if (argc != 3) usage("set <nama> <nilai>");
    else if (armed && settingIsArmedLocked(a[1])) armedErr();
    else if (!settingSet(&s, a[1], a[2], why, sizeof why)) say(o, "ERR %s", why);
    else say(o, armed && settingAppliesAtArm(a[1]) ? "OK (berlaku setelah arm ulang)" : "OK");
  } else if (is("get")) {
    char v[32];
    if (argc != 2) usage("get <nama>");
    else if (!settingGet(s, a[1], v, sizeof v)) say(o, "ERR setting tidak dikenal");
    else say(o, "%s", v);
  } else if (is("dump")) {
    char v[32];
    say(o, "OK %d setting", settingsCount());
    for (int i = 0; i < settingsCount(); i++)
      if (settingGet(s, settingName(i), v, sizeof v)) say(o, "set %s %s", settingName(i), v);
  } else if (is("save")) {
    if (armed) armedErr();
    else { save_ = true; say(o, "OK"); }
  } else if (is("defaults")) {
    if (armed) armedErr();
    else {
      const float g[3] = {s.gyro_off_x, s.gyro_off_y, s.gyro_off_z};  // boot calibration, session-only
      settingsDefaults(&s);
      s.gyro_off_x = g[0]; s.gyro_off_y = g[1]; s.gyro_off_z = g[2];
      say(o, "OK setting kembali ke default (ketik save untuk menyimpan)");
    }
  } else if (is("calib")) {
    const char* w = argc > 1 ? a[1] : "";
    const char* k = nullptr;
    if (!strcmp(w, "acc") || !strcmp(w, "level")) k = "level";
    else if (!strcmp(w, "mag")) k = argc > 2 && !strcmp(a[2], "stop") ? "magstop" : "mag";
    if (!k) usage("calib acc|level|mag [stop]");
    else if (armed) armedErr();
    else res(fc.cmdCalib(k, why, sizeof why));
  } else if (is("motor")) {
    int m = 0, us;
    float sec;
    if (argc != 5 || strcmp(a[1], "test") || !(!strcmp(a[2], "all") || (parseI(a[2], &m) && m >= 1 && m <= 4)) ||
        !parseI(a[3], &us) || !parseF(a[4], &sec))
      usage("motor test <1-4|all> <us> <detik>");
    else if (armed) armedErr();
    else if (us > 1300 || sec > 5) say(o, "ERR maks 1300 us dan 5 detik");
    else res(fc.cmdMotorTest(m, us, sec, why, sizeof why));
  } else {
    say(o, "ERR perintah tidak dikenal: %s (ketik help)", c);
  }
}

void Cli::formatTeleHeader(TextSink& o) const {
  say(o, "t_ms,armed,mode,nav,wp,roll,pitch,hdg,n,e,alt,vn,ve,vd,tgt_alt,m1,m2,m3,m4,thr,rc,ch5,ch6,sats,fix,vbat,dt_mean,dt_max,fs,dis");
}

void Cli::formatTele(const Telemetry& t, TextSink& o) const {
  say(o, "%u,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%u,%.0f,%d,%u,%u,%u,%u,%.2f,%.0f,%.0f,%u,%d",
      (unsigned)t.t_ms, t.armed, (int)t.mode, (int)t.nav_state, t.wp_index, t.roll, t.pitch, t.heading, t.pos.x,
      t.pos.y, t.alt_up, t.vel.x, t.vel.y, t.vel.z, t.target_alt, t.motor_cmd[0], t.motor_cmd[1], t.motor_cmd[2],
      t.motor_cmd[3], t.throttle, t.rc_ok, t.ch5, t.ch6, t.gps_sats, t.gps_fix, t.vbat, t.loop_dt_mean_us,
      t.loop_dt_max_us, t.failsafe, (int)t.last_disarm);
}

}  // namespace qn
