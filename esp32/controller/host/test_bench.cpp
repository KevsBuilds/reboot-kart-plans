// Host test of the BENCH_REGEN_OFF build (compiled with -DBENCH_BUILD=1 -DBENCH_REGEN_OFF=1).
// make -C esp32/controller/host test
#include <cmath>
#include <cstdio>
#include "control.h"

#if !BENCH_REGEN_OFF
#error "build this file with -DBENCH_BUILD=1 -DBENCH_REGEN_OFF=1"
#endif

static int fails = 0, checks = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    checks++;                                                     \
    if (!(c)) {                                                   \
      fails++;                                                    \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c);    \
    }                                                             \
  } while (0)

struct Rig {
  CtrlState st;
  CtrlIn in;
  CtrlOut out;
  uint32_t t = 0;
  float vw = 0;  // wheel speed (m/s); coasts only when told
  Rig() {
    controlInit(st, false);
    in.linkL = in.linkR = true;
    in.vbat = 40.0f;
    in.vbatValid = true;
  }
  void step() {
    in.kmhL = BUS_KMH_SIGN_L * vw * 3.6f;
    in.kmhR = BUS_KMH_SIGN_R * vw * 3.6f;
    t += CMD_PERIOD_MS;
    in.nowMs = t;
    controlStep(st, in, out);
  }
};

int main() {
  // Every mode capped at the bench speed
  {
    CtrlState s;
    controlInit(s, false);
    for (int m = 0; m < NUM_SPEED_MODES; m++) CHECK(s.modeCapMph[m] <= BENCH_SPEED_CAP_MPH);
    controlSetModeCap(s, MODE_SPORT, SPEED_MODES_MPH[MODE_SPORT]);
    CHECK(s.modeCapMph[MODE_SPORT] == BENCH_SPEED_CAP_MPH);
  }
  float upm = unitsPerMps(40.0f);
  // Pedal stop: command follows the wheel (no regen), whatever the pedal says
  {
    Rig r;
    for (int i = 0; i < 30; i++) r.step();
    CHECK(r.st.armed);
    r.in.thr = 1.0f;
    for (int i = 0; i < 100; i++) {
      r.step();
      r.vw = r.st.vRef;
    }
    std::printf("  bench cruise vRef %.3f m/s (cap %.3f)\n", r.st.vRef, BENCH_SPEED_CAP_MPH * MPS_PER_MPH);
    CHECK(r.st.vRef <= BENCH_SPEED_CAP_MPH * MPS_PER_MPH + 0.05f);
    r.in.thr = 0.0f;
    r.in.brk = 1.0f;
    bool ok = true;
    for (int i = 0; i < 40; i++) {
      r.step();
      // coast = wheel speed, never above the bench cap (a slightly-over wheel gets a governor-sized nudge)
      int16_t wheelUnits = (int16_t)lroundf(std::fmin(r.vw, BENCH_SPEED_CAP_MPH * MPS_PER_MPH) * upm);
      if (r.vw > 0.05f && (std::abs(r.out.cmdL - wheelUnits) > 1 || std::abs(r.out.cmdR - wheelUnits) > 1)) {  // < 0.05 m/s = stopped
        if (ok) std::printf("  step %d: cmd %d/%d wheel %d vRef %.3f status %s\n", i, r.out.cmdL, r.out.cmdR, wheelUnits, r.st.vRef, r.out.status);
        ok = false;
      }
      if (!r.out.regenOff) ok = false;
      r.vw = std::fmax(0.0f, r.vw - 0.15f * G_MPS2 * CMD_PERIOD_S);  // pads slow it
    }
    CHECK(ok);
  }
  // Kill switch: still regen-brakes (command below the wheel)
  {
    Rig r;
    for (int i = 0; i < 30; i++) r.step();
    r.in.thr = 1.0f;
    for (int i = 0; i < 100; i++) {
      r.step();
      r.vw = r.st.vRef;
    }
    r.in.estop = true;
    bool below = false;
    for (int i = 0; i < 10; i++) {
      r.step();
      if (r.out.cmdL < (int16_t)lroundf(r.vw * upm) - 5) below = true;
    }
    CHECK(below);
  }
  // Dec 8: disarmed kart pushed -> no coast (0, as in a ride build)
  {
    Rig r;
    r.in.estop = true;  // keeps it disarmed
    r.vw = 1.0f;
    for (int i = 0; i < 10; i++) r.step();
    CHECK(!r.st.armed && r.out.cmdL == 0 && r.out.cmdR == 0);
  }
  // Dec 8: armed, wheels rolling against the travel direction -> no coast command against the roll
  {
    Rig r;
    for (int i = 0; i < 30; i++) r.step();
    r.in.thr = 1.0f;
    for (int i = 0; i < 100; i++) {
      r.step();
      r.vw = r.st.vRef;
    }
    r.in.thr = 0.0f;
    r.in.brk = 1.0f;
    r.vw = -1.0f;  // rolling backward
    r.step();
    CHECK(!(r.out.cmdL > 0 && r.out.cmdR > 0 && r.out.regenOff && r.out.cmdL == (int16_t)lroundf(1.0f * upm)));
    CHECK(r.out.cmdL >= 0);  // never a backward drive command either
  }
  // Dec 8: coasting in a turn -> each wheel gets its own measured speed
  {
    Rig r;
    for (int i = 0; i < 30; i++) r.step();
    r.in.thr = 1.0f;
    for (int i = 0; i < 100; i++) {
      r.step();
      r.vw = r.st.vRef;
    }
    r.in.thr = 0.0f;
    r.in.brk = 1.0f;
    float vl = 1.0f, vr = 1.2f;
    r.in.kmhL = BUS_KMH_SIGN_L * vl * 3.6f;
    r.in.kmhR = BUS_KMH_SIGN_R * vr * 3.6f;
    r.t += CMD_PERIOD_MS;
    r.in.nowMs = r.t;
    controlStep(r.st, r.in, r.out);
    CHECK(std::abs(r.out.cmdL - (int)lroundf(vl * upm)) <= 1 && std::abs(r.out.cmdR - (int)lroundf(vr * upm)) <= 1);
  }
  std::printf("bench: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
