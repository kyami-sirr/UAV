#include "sb_cli.h"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace sb {

static void say(TextSink& o, const char* fmt, ...) {
  char b[200];
  va_list ap; va_start(ap, fmt); std::vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  o.w(o.ctx, b);
}

static const char* const kHelp[] = {
    "help                         daftar perintah",
    "status                       ringkasan keadaan",
    "arm | disarm | kill          kill = motor mati segera",
    "thr <us>                     target throttle saat armed (naik/turun 300 us/s)",
    "hold [detik]                 arm, naik ke hover_thr_us, tahan level, laporkan rms/maks, disarm (default 30, maks 120)",
    "autotune [roll|pitch|yaw|all] tuning otomatis saat armed dan melayang di hover (ketik apa saja = batal)",
    "log start | log dump         rekam blackbox 500 Hz, lalu kirim (untuk tools/analyse.py)",
    "set <nama> <nilai> | get <nama> | dump | save | defaults",
    "calib level                  kalibrasi level accelerometer (drone diam, level, disarm)",
    "motor test <1-4|all> <us> <detik>  (disarm, maks 1300 us, 5 s; LEPAS BALING-BALING)",
    "tele <hz>|off                telemetri CSV (1-50 Hz)",
};

static int split(char* line, char* argv[], int max) {
  int n = 0;
  for (char* t = std::strtok(line, " \t\r\n"); t && n < max; t = std::strtok(nullptr, " \t\r\n")) argv[n++] = t;
  return n;
}

void Cli::finishHold(Core& c, TextSink& o, const char* why) {
  if (c.armed()) c.cmdDisarm("PERINTAH");
  if (why) say(o, "ERR hold berhenti: %s", why);
  else if (n_ > 0)
    say(o, "HASIL hold: roll rms %.2f maks %.2f, pitch rms %.2f maks %.2f, notch %.0f/%.0f Hz", std::sqrt(sr_ / n_), mr_,
        std::sqrt(sp_ / n_), mp_, nsum_[0] / n_, nsum_[1] / n_);
  hold_ms_ = 0;
}

void Cli::handle(const char* raw, Core& c, Settings& s, Autotune& at, BlackBox& bb, const CliHooks& h, TextSink& o) {
  if (at.running()) { at.abort(c, s, "DIBATALKAN"); say(o, "# %s", at.state()); was_running_ = false; }
  mt_ms_ = 0;  // any line stops a motor test
  char line[128];
  std::snprintf(line, sizeof line, "%s", raw);
  char* a[6];
  const int n = split(line, a, 6);
  if (n == 0) return;
  auto is = [&](const char* w) { return std::strcmp(a[0], w) == 0; };
  char why[80];
  const bool armed = c.armed();

  if (is("help")) { for (const char* l : kHelp) say(o, "%s", l); return; }
  if (is("kill")) { hold_ms_ = 0; c.cmdKill(); say(o, "OK KILL: motor mati"); return; }
  if (is("disarm")) { hold_ms_ = 0; c.cmdDisarm("PERINTAH"); say(o, "OK disarm"); return; }
  if (is("arm")) {
    if (c.cmdArm(why, sizeof why)) say(o, "OK ARM: motor naik pelan ke idle, lalu ketik thr <us> (kill = berhenti)");
    else say(o, "ERR arm ditolak: %s", why);
    return;
  }
  if (is("thr")) {
    if (!armed) { say(o, "ERR thr hanya saat armed"); return; }
    if (n < 2) { say(o, "ERR pakai: thr <us>"); return; }
    const float us = (float)std::atof(a[1]);
    c.setThrottleTarget(us);
    say(o, "OK throttle target %.0f us (dibatasi %.0f..%.0f)", us, s.motor_idle_us, s.motor_max_us);
    return;
  }
  if (is("hold")) {
    const int secs = n > 1 ? std::atoi(a[1]) : 30;
    if (secs < 5 || secs > 120) { say(o, "ERR hold 5..120 detik"); return; }
    if (armed) { say(o, "ERR hold dimulai dari disarm"); return; }
    if (!c.cmdArm(why, sizeof why)) { say(o, "ERR arm ditolak: %s", why); return; }
    c.setThrottleTarget(s.hover_thr_us);
    hold_total_ = hold_ms_ = secs * 1000; settle_ms_ = 0;
    sr_ = sp_ = 0; mr_ = mp_ = 0; nsum_[0] = nsum_[1] = 0; n_ = 0;
    say(o, "OK hold %d s di %.0f us (ketik kill untuk berhenti)", secs, s.hover_thr_us);
    return;
  }
  if (is("autotune")) {
    uint8_t mask = 7;
    if (n > 1) mask = !std::strcmp(a[1], "roll") ? 1 : !std::strcmp(a[1], "pitch") ? 2 : !std::strcmp(a[1], "yaw") ? 4 : !std::strcmp(a[1], "all") ? 7 : 0;
    if (!mask) { say(o, "ERR pakai: autotune [roll|pitch|yaw|all]"); return; }
    if (!armed || c.t().thr < s.hover_thr_us - 50) { say(o, "ERR autotune: arm dan thr %.0f dulu, tunggu stabil", s.hover_thr_us); return; }
    hold_ms_ = 0;
    at.start(c, s, mask);
    was_running_ = at.running();
    say(o, "OK autotune mulai (ketik apa saja untuk batal, kill untuk mematikan motor)");
    return;
  }
  if (is("log")) {
    if (n > 1 && !std::strcmp(a[1], "start")) { bb.start(); say(o, "OK log mulai: %d rekaman (%.1f s)", bb.capacity(), bb.capacity() / 500.f); return; }
    if (n > 1 && !std::strcmp(a[1], "dump")) {
      if (armed) { say(o, "ERR log dump hanya saat disarm"); return; }
      static TextSink* cur; cur = &o;
      bb.dump([](const char* l) { cur->w(cur->ctx, l); });
      return;
    }
    say(o, "ERR pakai: log start | log dump");
    return;
  }
  if (is("set")) {
    if (n < 3) { say(o, "ERR pakai: set <nama> <nilai>"); return; }
    if (armed && settingIsArmedLocked(a[1])) { say(o, "ERR %s tidak bisa diubah saat armed", a[1]); return; }
    char err[64];
    if (!settingSet(&s, a[1], a[2], err, sizeof err)) { say(o, "ERR %s", err); return; }
    if (armed) c.setGainsLive(s);
    else c.reconfigure(s);
    if (!std::strcmp(a[1], "esc_rate_hz") && h.setEscRate) h.setEscRate((uint16_t)s.esc_rate_hz);
    char v[32]; settingGet(s, a[1], v, sizeof v);
    say(o, "OK %s = %s (belum disimpan, ketik save)", a[1], v);
    return;
  }
  if (is("get")) {
    char v[32];
    if (n < 2 || !settingGet(s, a[1], v, sizeof v)) { say(o, "ERR setting tidak dikenal"); return; }
    say(o, "%s %s", a[1], v);
    return;
  }
  if (is("dump")) {
    for (int i = 0; i < settingsCount(); i++) { char v[32]; settingGet(s, settingName(i), v, sizeof v); say(o, "%s %s", settingName(i), v); }
    return;
  }
  if (is("save")) {
    if (armed) { say(o, "ERR save hanya saat disarm (menulis flash menghentikan loop)"); return; }
    if (h.save && h.save(s)) say(o, "OK setting tersimpan ke flash");
    else say(o, "ERR gagal menyimpan");
    return;
  }
  if (is("defaults")) {
    if (armed) { say(o, "ERR disarm dulu"); return; }
    settingsDefaults(&s); c.reconfigure(s);
    say(o, "OK setting bawaan dimuat (belum disimpan)");
    return;
  }
  if (is("calib")) {
    if (n < 2 || std::strcmp(a[1], "level")) { say(o, "ERR pakai: calib level"); return; }
    if (armed) { say(o, "ERR disarm dulu"); return; }
    if (!c.calibDone()) { say(o, "ERR tunggu kalibrasi gyro selesai"); return; }
    level_.start(1000); level_on_ = true;
    say(o, "OK calib level: drone harus diam dan level selama 1 detik");
    return;
  }
  if (is("motor")) {
    if (n < 5 || std::strcmp(a[1], "test")) { say(o, "ERR pakai: motor test <1-4|all> <us> <detik>"); return; }
    if (armed) { say(o, "ERR disarm dulu"); return; }
    const int us = std::atoi(a[3]);
    const float secs = (float)std::atof(a[4]);
    const int mask = !std::strcmp(a[2], "all") ? 15 : (std::atoi(a[2]) >= 1 && std::atoi(a[2]) <= 4 ? 1 << (std::atoi(a[2]) - 1) : 0);
    if (!mask || us < 1000 || us > 1300 || secs <= 0 || secs > 5) { say(o, "ERR motor test: 1-4|all, 1000..1300 us, maks 5 s"); return; }
    mt_mask_ = mask; mt_us_ = (uint16_t)us; mt_ms_ = (int)(secs * 1000); mt_now_ = 1000;
    say(o, "OK motor test %s %d us %.1f s (ketik apa saja untuk berhenti)", a[2], us, secs);
    return;
  }
  if (is("tele")) {
    if (n > 1 && !std::strcmp(a[1], "off")) { tele_every_ = 0; say(o, "OK tele off"); return; }
    const int hz = n > 1 ? std::atoi(a[1]) : 0;
    if (hz < 1 || hz > 50) { say(o, "ERR pakai: tele <1-50>|off"); return; }
    tele_every_ = 1000 / hz; tele_cnt_ = 0;
    say(o, "t_ms,armed,roll,pitch,yaw,gr,gp,gy,spr,spp,spy,m1,m2,m3,m4,thr,notch_r,notch_p,dt_max");
    return;
  }
  if (is("status")) {
    const Telemetry& t = c.t();
    say(o, "OK %s | thr %.0f us | roll %.1f pitch %.1f yaw %.0f | notch %.0f/%.0f Hz | loop maks %u us | gyro %s",
        c.armed() ? "ARMED" : "disarm", t.thr, t.roll, t.pitch, t.yaw_deg, t.notch_hz[0], t.notch_hz[1],
        (unsigned)t.dt_max_us, c.calibDone() ? "siap" : "kalibrasi");
    if (t.last_disarm[0]) say(o, "  disarm terakhir: %s", t.last_disarm);
    say(o, "gain: angle_p %.2f | rp P %.3f I %.3f D %.4f FF %.3f | yaw P %.3f I %.3f D %.4f", s.angle_p, s.rate_rp_p,
        s.rate_rp_i, s.rate_rp_d, s.rate_rp_ff, s.rate_y_p, s.rate_y_i, s.rate_y_d);
    say(o, "log: %d/%d rekaman | sampel gyro buruk %u", bb.count(), bb.capacity(), (unsigned)t.bad_samples);
    return;
  }
  say(o, "ERR perintah tidak dikenal: %s (ketik help)", a[0]);
}

void Cli::tick(Core& c, Settings& s, Autotune& at, BlackBox& bb, const CliHooks&, TextSink& o, CoreOut* out) {
  const Telemetry& t = c.t();
  bb.push(t);

  if (at.running()) {
    at.step(c, s);
    if (std::strcmp(at_msg_, at.state()) != 0) { std::snprintf(at_msg_, sizeof at_msg_, "%s", at.state()); say(o, "# %s", at_msg_); }
  } else if (was_running_) {
    was_running_ = false;
    if (std::strcmp(at_msg_, at.state()) != 0) { std::snprintf(at_msg_, sizeof at_msg_, "%s", at.state()); say(o, "# %s", at_msg_); }
  }

  if (hold_ms_ > 0) {
    if (!t.armed) { finishHold(c, o, t.last_disarm); }
    else {
      hold_ms_--;
      if (t.thr >= s.hover_thr_us - 1) settle_ms_++;
      if (settle_ms_ > 2000) {  // count after reaching hover + 2 s settle
        const float r = t.roll, p = t.pitch;
        sr_ += r * r; sp_ += p * p; mr_ = std::fmax(mr_, std::fabs(r)); mp_ = std::fmax(mp_, std::fabs(p));
        nsum_[0] += t.notch_hz[0]; nsum_[1] += t.notch_hz[1]; n_++;
      }
      if (hold_ms_ == 0) finishHold(c, o, nullptr);
    }
  }

  if (mt_ms_ > 0) {
    if (t.armed) mt_ms_ = 0;
    else {
      mt_ms_--;
      mt_now_ = std::fmin((float)mt_us_, mt_now_ + s.thr_ramp_us_s * 0.001f);  // gradual, like arming
      for (int i = 0; i < 4; i++) if (mt_mask_ & (1 << i)) out->motor_us[i] = (uint16_t)std::lround(mt_now_);
    }
  }

  if (level_on_ && !t.armed) {
    if (level_.feed(c.accUnoffset())) {
      const Vec3 off = level_.offset();
      level_on_ = false;
      if (std::fabs(off.x) > 0.5f || std::fabs(off.y) > 0.5f || std::fabs(off.z) > 0.5f) { say(o, "ERR calib level: offset terlalu besar, drone tidak level?"); }
      else {
        s.acc_off_x = off.x; s.acc_off_y = off.y; s.acc_off_z = off.z;
        c.reconfigure(s);
        say(o, "# calib level selesai: offset %.3f %.3f %.3f g (ketik save)", off.x, off.y, off.z);
      }
    }
  }

  if (tele_every_ > 0 && ++tele_cnt_ >= tele_every_) {
    tele_cnt_ = 0;
    say(o, "%u,%d,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%u,%u,%u,%.0f,%.0f,%.0f,%u", (unsigned)t.t_ms, t.armed,
        t.roll, t.pitch, t.yaw_deg, t.gyro_f[0], t.gyro_f[1], t.gyro_f[2], t.sp[0], t.sp[1], t.sp[2], t.m[0], t.m[1],
        t.m[2], t.m[3], t.thr, t.notch_hz[0], t.notch_hz[1], (unsigned)t.dt_max_us);
  }
}

}  // namespace sb
