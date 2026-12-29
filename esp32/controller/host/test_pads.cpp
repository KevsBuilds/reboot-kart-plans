// Host tests for the scrub pad rules (docs/braking.md "Scrub pad rules"). Run: make -C esp32/controller/host test
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include "control.h"

static int fails = 0, checks = 0;
#define CHECK(c)                                               \
  do {                                                         \
    checks++;                                                  \
    if (!(c)) {                                                \
      fails++;                                                 \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); \
    }                                                          \
  } while (0)

// Straight-line plant: motor force from (command - wheel speed), two steps (0.1 s) late, plus pad drag in g.
struct Rig {
  CtrlState st;
  CtrlIn in;
  CtrlOut out;
  uint32_t t = 0;
  float v = 0, padG = 0, regenG = 0, totalG = 0, dir = 1;
  int16_t oldL = 0, oldR = 0, olderL = 0, olderR = 0;
  bool openL = false, openR = false;
  float forceScale = 1;         // light rider: more g per unit of lead
  int missEvery = 0, miss = 0;  // every missEvery steps, 'miss' speed replies are lost
  int k = 0;
  bool stale = false;           // replies marked old
  bool lockL = false;           // left wheel locked: reads 0 while the kart rolls
  explicit Rig(bool fitted = true) {
    controlInit(st, false);
    st.padsFitted = fitted;
    in.linkL = in.linkR = true;
    in.vbat = 40.0f;
    in.vbatValid = true;
    in.speedFresh[0] = in.speedFresh[1] = true;
  }
  float upm() const { return unitsPerMps(in.vbat); }
  void step() {
    in.nowMs = (t += CMD_PERIOD_MS);
    in.padOpen[0] = openL;
    in.padOpen[1] = openR;
    bool fresh = !(missEvery && k++ % missEvery < miss);
    if (fresh) {
      in.kmhL = lockL ? 0.0f : BUS_KMH_SIGN_L * dir * v * 3.6f;
      in.kmhR = BUS_KMH_SIGN_R * dir * v * 3.6f;
    }
    in.speedFresh[0] = in.speedFresh[1] = fresh && !stale;
    controlStep(st, in, out);
    float unitsPerG = 2.0f * BRAKE_LEAD_PER_G * VBAT_DEFAULT_V / in.vbat;  // one wheel
    regenG = forceScale * (2.0f * v * upm() - dir * (olderL + olderR)) / unitsPerG;
    totalG = regenG + (v > 0 ? padG : 0.0f);
    v = std::fmax(0.0f, v - totalG * G_MPS2 * CMD_PERIOD_S);
    olderL = oldL;
    olderR = oldR;
    oldL = out.cmdL;
    oldR = out.cmdR;
  }
  void run(int ms) {
    for (int i = 0; i < ms / (int)CMD_PERIOD_MS; i++) step();
  }
  void stomp() {
    openL = openR = true;
    in.brk = 1;
    run(300);
    openL = openR = false;
    in.brk = 0;
    run(300);
  }
  void arm() {
    run(300);
    if (st.padsFitted) stomp();
    run(1500);
    CHECK(st.armed);
  }
  void cruise(float vMs) {
    arm();
    st.mode = 1;
    in.dirReq = dir;
    run(100);
    in.thr = vMs * upm() / (st.modeCapMph[1] / SPEED_CAP_MPH * BUS_MAX_SPEED);
    run(6000);
    CHECK(std::fabs(v - vMs) < 0.25f);
  }
  void pads(float g) {
    openL = openR = true;
    in.brk = 1;
    padG = g;
  }
  float gapL() const { return in.kmhL * BUS_KMH_SIGN_L * dir / 3.6f * upm() - dir * out.cmdL; }  // units below the wheel
  float lagGap() const { return std::fmax(0.0f, st.aEst) * PAD_LAG_S * upm() + 1.0f; }  // zero regen, speed drop predicted
  float gapR() const { return in.kmhR * BUS_KMH_SIGN_R * dir / 3.6f * upm() - dir * out.cmdR; }
};

static void testNotFitted() {
  Rig a(false), b(false);
  bool same = true;
  for (int i = 0; i < 600; i++) {
    for (Rig *r : {&a, &b}) {
      r->in.thr = (i > 40 && i < 200) ? 0.6f : 0.0f;
      r->in.brk = (i > 200 && i < 230) ? 0.8f : 0.0f;
      r->in.estop = i > 400 && i < 420;
      if (i > 300 && i < 400) r->in.thr = 0.5f;
    }
    b.openL = i % 7 < 3;
    b.openR = i % 5 < 2;
    b.stale = i % 2;
    a.step();
    b.step();
    if (a.out.cmdL != b.out.cmdL || a.out.cmdR != b.out.cmdR || a.st.armed != b.st.armed) same = false;
  }
  CHECK(same);
  CHECK(!b.out.padStop && !b.out.needStomp);
}

static void testStompCheck() {
  {
    Rig r;
    r.run(4000);
    CHECK(!r.st.armed);
    CHECK(r.out.needStomp);
    CHECK(!std::strcmp(r.out.status, "STOMP BRAKE TO ARM"));
    r.stomp();
    r.run(1500);
    CHECK(r.st.armed);
    CHECK(!r.out.needStomp);
  }
  {  // one switch never opens
    Rig r;
    r.run(300);
    r.openL = true;
    r.in.brk = 1;
    r.run(500);
    r.openL = false;
    r.in.brk = 0;
    r.run(3000);
    CHECK(!r.st.armed);
  }
  {  // load cell reads too little
    Rig r;
    r.run(300);
    r.openL = r.openR = true;
    r.in.brk = PAD_STOMP_MIN - 0.1f;
    r.run(500);
    r.openL = r.openR = false;
    r.in.brk = 0;
    r.run(3000);
    CHECK(!r.st.armed);
  }
  {  // pedal held from boot: the switches were never seen closed first
    Rig r;
    r.openL = r.openR = true;
    r.in.brk = 1;
    r.run(500);
    r.openL = r.openR = false;
    r.in.brk = 0;
    r.run(3000);
    CHECK(!r.st.armed);
  }
  {  // rolling
    Rig r;
    r.run(300);
    r.v = 1.0f;
    r.openL = r.openR = true;
    r.in.brk = 1;
    r.step();
    r.openL = r.openR = false;
    r.in.brk = 0;
    r.run(4000);
    CHECK(!r.st.armed);
  }
}

static void testPadStop() {
  Rig r;
  r.cruise(3.0f);
  float thr = r.in.thr;
  r.pads(0.10f);
  r.step();
  CHECK(!r.st.armed);
  CHECK(r.out.padStop);
  CHECK(!r.out.hardFault && !r.st.faultStop);  // a brake request, not a fault stop
  CHECK(std::fabs(r.out.decelG - BRAKE_PEDAL_MAX_G) < 1e-6f);
  r.run(300);
  r.openL = r.openR = false;  // released while rolling, throttle still held
  r.in.brk = 0;
  r.padG = 0;
  r.run(300);
  CHECK(r.v > 0.5f);
  CHECK(!r.st.armed && r.out.padStop);
  CHECK(std::fabs(r.out.decelG - LIFT_DECEL_G) < 1e-6f);  // brake follows the pedal again
  r.run(5000);
  CHECK(r.v < 0.05f);
  CHECK(!r.st.armed);  // throttle never released
  CHECK(thr > THR_ARM_MAX);
  r.in.thr = 0;
  r.run(2000);
  CHECK(r.st.armed && !r.out.padStop);
}

static void testCutAndRefill() {
  for (float dir : {1.0f, -1.0f}) {
    Rig r;
    r.dir = dir;
    r.cruise(3.0f);
    r.in.brk = 1;
    r.in.thr = 0;
    r.run(400);
    CHECK(r.gapL() > 80 && r.gapR() > 80);
    r.openL = r.openR = true;
    r.step();
    CHECK((r.gapL() > -1.0f && r.gapL() <= r.lagGap()) && (r.gapR() > -1.0f && r.gapR() <= r.lagGap()));  // regen 0 in the same step
    r.padG = 0.10f;
    float prev = 0;
    bool slow = true, share = true;
    float peak = 0, last = 0;
    for (int i = 0; i < 60 && r.v > 0.6f; i++) {
      r.step();
      float g = r.st.padRegenG[0];
      if (g - prev > PAD_REFILL_G_PER_S * CMD_PERIOD_S + 1e-5f) slow = false;
      if (g > PAD_WHEEL_SHARE_G + 1e-6f) share = false;
      if (i < 3 && g > 1e-6f) slow = false;  // settle time first
      prev = g;
      if (i > 2) peak = std::fmax(peak, r.totalG);
      last = r.totalG;
    }
    CHECK(slow && share);
    CHECK(prev > 0.02f);
    CHECK(last > 0.14f);
    CHECK(peak < 0.205f);
  }
  {  // pads get stronger: cut at once, never below zero
    Rig r;
    r.cruise(3.0f);
    r.pads(0.08f);
    r.run(700);
    float g0 = r.st.padRegenG[0];
    CHECK(g0 > 0.02f);
    r.padG = 0.22f;
    r.run(200);
    CHECK(r.st.padRegenG[0] < 0.005f && r.st.padRegenG[0] >= 0.0f);
  }
  {  // decel over the total (a wheel may be locking): zero regen means the measured speed, nothing predicted
    Rig r;
    r.cruise(3.0f);
    r.pads(0.28f);
    r.run(400);
    CHECK(r.st.aEst > PAD_TOTAL_G * G_MPS2);
    CHECK(std::fabs(r.gapL()) <= 1.0f && std::fabs(r.gapR()) <= 1.0f);
  }
  {  // stale speed: no refill
    Rig r;
    r.cruise(3.0f);
    r.stale = true;
    r.pads(0.05f);
    r.run(700);
    CHECK(r.st.padRegenG[0] == 0.0f && r.st.padRegenG[1] == 0.0f);
  }
  {  // below 1 mph: no refill
    Rig r;
    r.cruise(0.4f);
    r.pads(0.02f);
    r.run(600);
    CHECK(r.st.padRegenG[0] == 0.0f);
  }
  {  // one switch: only that wheel is cut
    Rig r;
    r.cruise(3.0f);
    r.in.brk = 1;
    r.run(400);
    r.openL = true;
    r.step();
    CHECK((r.gapL() > -1.0f && r.gapL() <= r.lagGap()));
    CHECK(r.gapR() > 80);
    CHECK(r.st.padRegenG[1] == PAD_WHEEL_SHARE_G);
    r.run(4000);
    r.openL = false;
    r.in.brk = r.in.thr = 0;
    r.run(3000);
    CHECK(!r.st.armed && r.out.needStomp);
    r.stomp();
    r.run(1500);
    CHECK(r.st.armed);
  }
}

static void testKillSwitch() {
  Rig r;
  r.cruise(3.0f);
  r.in.estop = true;
  r.run(400);
  CHECK(r.gapL() > 80);
  r.pads(0.10f);
  r.step();
  CHECK(r.st.faultStop && r.out.hardFault);
  CHECK((r.gapL() > -1.0f && r.gapL() <= r.lagGap()) && (r.gapR() > -1.0f && r.gapR() <= r.lagGap()));
  r.run(5000);
  CHECK(r.v < 0.05f);
}

// The limit may only take braking away: same inputs and state, pads limit on and off.
static void testOnlyReduces() {
  bool ok = true, above = true;
  for (float padG : {0.0f, 0.05f, 0.15f, 0.30f})
    for (float dir : {1.0f, -1.0f}) {
      Rig r;
      r.dir = dir;
      r.cruise(3.0f);
      r.pads(padG);
      for (int i = 0; i < 80; i++) {
        CtrlState twin = r.st;
        twin.padsFitted = false;
        twin.armed = false;
        r.step();
        CtrlOut o;
        CtrlIn in = r.in;
        in.brk = 1;
        controlStep(twin, in, o);
        // the twin still runs the decel trim, so compare only where both use the same lead scale
        if (twin.leadScale == r.st.leadScale && dir * r.out.cmdL < dir * o.cmdL) ok = false;
        if (dir * r.out.cmdL < 0) ok = false;
        if (r.gapL() < -1.0f || r.gapR() < -1.0f) above = false;
      }
    }
  CHECK(ok);
  CHECK(above);
}

static void testFailures() {
  {  // broken wire: brakes to a stop, no arming, manual reset
    Rig r;
    r.cruise(3.0f);
    r.openL = true;
    r.run(5000);
    CHECK(r.v < 0.05f);
    CHECK(r.st.manualReset);
    r.in.thr = 0;
    r.in.modeBtn = true;
    r.run(5000);
    CHECK(r.st.manualReset && !r.st.armed);  // wire still broken: the reset does not hold
    r.openL = false;                         // repaired
    r.run(3500);
    r.in.modeBtn = false;
    r.run(3000);
    CHECK(!r.st.manualReset);
    CHECK(!r.st.armed);  // a stomp check is needed too
    r.stomp();
    r.run(1500);
    CHECK(r.st.armed);
  }
  {  // dead load cell: both pads on, brake reads 0
    Rig r;
    r.cruise(3.0f);
    r.in.thr = 0;
    r.pads(0.10f);
    r.in.brk = 0;
    r.step();
    CHECK(std::fabs(r.out.decelG - BRAKE_PEDAL_MAX_G) < 1e-6f);
    r.run(5000);
    CHECK(r.v < 0.05f && r.st.manualReset);
    r.openL = r.openR = false;
    r.run(3000);
    CHECK(!r.st.armed);
  }
  {  // parked with a switch open: nothing commanded
    Rig r;
    r.arm();
    r.openL = r.openR = true;
    bool zero = true;
    for (int i = 0; i < 60; i++) {
      r.step();
      if (r.out.cmdL || r.out.cmdR) zero = false;
    }
    CHECK(zero && !r.st.armed);
  }
  {  // ESP32 reboots during a pad stop: regen starts at 0, not on top of the pads
    Rig r;
    r.v = 3.0f;
    r.oldL = (int16_t)(3.0f * r.upm());
    r.oldR = r.olderL = r.olderR = r.oldL;
    r.pads(0.15f);
    r.step();
    CHECK((r.gapL() > -1.0f && r.gapL() <= r.lagGap()));
    CHECK(!r.st.armed);
  }
}

static void testBackstop() {
  {  // switches stuck closed
    Rig r;
    r.cruise(3.0f);
    r.in.brk = 1;
    r.in.thr = 0;
    r.padG = 0.15f;
    bool tripped = false;
    float after = 0;
    int n = 0;
    for (int i = 0; i < 100; i++) {
      r.step();
      if (r.out.padBackstop) tripped = true;
      if (tripped && r.v > 0.6f && ++n > 3) after = std::fmax(after, r.totalG);
    }
    CHECK(tripped);
    CHECK(after < PAD_BACKSTOP_G);
    r.in.brk = 0;
    r.padG = 0;
    r.run(3000);
    CHECK(!r.st.armed && r.out.needStomp);
    CHECK(r.st.leadScale >= LEAD_SCALE_BOOT);
  }
  {  // strong pads with both switches open: already limited, not a switch fault
    Rig r;
    r.cruise(3.0f);
    r.pads(0.29f);
    r.run(3000);
    CHECK(r.st.stompOk);
  }
  {  // no pads: a full regen stop and a kill-switch stop never trip it
    for (int kill = 0; kill < 2; kill++) {
      Rig r;
      r.cruise(3.0f);
      if (kill) r.in.estop = true;
      else r.in.brk = 1;
      bool tripped = false;
      for (int i = 0; i < 100; i++) {
        r.step();
        if (r.out.padBackstop) tripped = true;
      }
      CHECK(!tripped);
      CHECK(r.st.stompOk);
    }
  }
}

// One case per finding of the Dec 28 safety review.
static void testReviewFixes() {
  {  // kill switch with the pads on: straightens and keeps the full fault decel
    Rig r;
    r.cruise(3.0f);
    r.in.steerDeg = 60;
    r.in.estop = true;
    r.openL = r.openR = true;
    r.run(500);
    CHECK(r.st.kappa == 0.0f && std::fabs(r.out.decelG - FAULT_DECEL_G) < 1e-6f);
  }
  {  // 2: a pad locks its wheel: no Disable (the boards' own brake would add to the pads), its regen 0, manual reset
    Rig r;
    r.cruise(3.0f);
    r.openL = r.openR = true;
    r.in.brk = 1;
    r.padG = 0.15f;
    r.run(100);
    r.lockL = true;
    bool disabled = false;
    for (int i = 0; i < 12; i++) {
      r.step();
      disabled |= r.out.disable;
    }
    CHECK(!disabled);
    CHECK(r.st.manualReset && !r.st.armed);
    CHECK(r.st.padRegenG[0] == 0.0f);
  }
  {  // 2: left pad locks its wheel after the backstop cut both: the free wheel's regen must come back, or
     // the kart pivots around the locked wheel and never stops
    Rig r;
    r.cruise(3.0f);
    r.openL = true;
    r.in.brk = 1;
    r.padG = 0.05f;
    r.run(100);
    r.st.padLimited[1] = true;
    r.st.padRegenG[1] = 0.0f;
    r.lockL = true;
    float best = 0;
    for (int i = 0; i < 24 && r.v > 0.6f; i++) {
      r.step();
      best = fmaxf(best, r.st.padRegenG[1]);
      CHECK(r.st.padRegenG[0] == 0.0f || i == 0);
    }
    CHECK(best > 0.05f);
    CHECK(!r.out.disable);
  }
  {  // 2: the other wheel holds its speed instead of slowing (its board is driving): Disable as before
    Rig r;
    r.cruise(3.0f);
    r.openL = r.openR = true;
    r.in.brk = 1;
    r.lockL = true;
    bool disabled = false;
    for (int i = 0; i < 40; i++) {
      r.v = 3.0f;
      r.step();
      disabled |= r.out.disable;
    }
    CHECK(disabled);
  }
  {  // pads released, then one wheel reads far too slow: a board fault, not a pad lock
    Rig r;
    r.cruise(3.0f);
    r.openL = r.openR = true;
    r.in.brk = 1;
    r.padG = 0.05f;
    r.run(200);
    r.openL = r.openR = false;
    r.padG = 0.0f;
    r.run(200);
    CHECK(!r.st.padOpen[0] && !r.out.disable);
    r.lockL = true;
    bool disabled = false;
    for (int i = 0; i < 10; i++) {
      r.step();
      disabled |= r.out.disable;
    }
    CHECK(disabled);
  }
  {  // parked with a broken switch wire: creeping on a slope still gets command 0 (motor braking), not a coast
    Rig r;
    r.cruise(0.0f);
    r.in.thr = 0;
    r.openL = r.openR = true;
    r.run(500);
    for (int i = 0; i < 10; i++) {
      r.v = 0.3f;
      r.step();
    }
    CHECK(r.out.cmdL == 0 && r.out.cmdR == 0);
  }
  {  // 4: pads tapped and released below 1 mph: motor braking comes back
    Rig r;
    r.cruise(0.4f);
    r.in.thr = 0;
    r.pads(0.0f);
    r.run(100);
    r.openL = r.openR = false;
    r.in.brk = 0.5f;
    for (int i = 0; i < 16; i++) {
      r.v = 0.4f;  // slope holds the speed
      r.step();
    }
    CHECK(r.st.padRegenG[0] > 0.08f && r.gapL() > 30);
  }
  {  // 5: replies stop during a pad stop: never pushed against the pads
    for (float padG : {0.10f, 0.18f}) {
      Rig r;
      r.cruise(3.0f);
      r.pads(padG);
      r.run(500);
      r.missEvery = 1000;
      r.miss = 6;
      r.k = 0;
      float lo = 1, hi = 0;
      for (int i = 0; i < 8; i++) {
        r.step();
        lo = std::fmin(lo, r.regenG);
        hi = std::fmax(hi, r.totalG);
      }
      CHECK(lo > -0.03f);
      CHECK(hi < 0.22f);
    }
  }
  {  // 6: a locked wheel is not driven
    Rig r;
    r.cruise(3.0f);
    r.pads(0.10f);
    r.run(100);
    r.lockL = true;
    bool driven = false;
    for (int i = 0; i < 5; i++) {
      r.step();
      driven |= r.out.cmdL > 1;
    }
    CHECK(!driven);
  }
  {  // 7: lost replies in a normal stop don't trip the backstop
    bool tripped = false;
    for (int miss = 1; miss <= 5; miss++)
      for (int every = miss + 1; every <= 14; every++)
        for (int phase = 0; phase < every; phase += 2) {
          Rig r;
          r.cruise(3.0f);
          r.in.brk = 1;
          r.missEvery = every;
          r.miss = miss;
          r.k = phase;
          for (int i = 0; i < 60; i++) {
            r.step();
            tripped |= r.out.padBackstop;
          }
        }
    CHECK(!tripped);
  }
  {  // 9: weak pads behind stuck-closed switches: what the trim learned from them is gone at the next stop
    Rig r;
    r.cruise(3.0f);
    r.in.brk = 1;
    r.in.thr = 0;
    r.padG = 0.09f;
    r.run(4000);
    CHECK(r.v < 0.05f);
    CHECK(r.st.leadScale >= LEAD_SCALE_BOOT);
  }
  {  // light rider, no pads: the backstop doesn't trip
    Rig r;
    r.forceScale = 1.35f;
    r.cruise(3.0f);
    r.in.brk = 1;
    r.in.thr = 0;
    r.run(4000);
    CHECK(r.st.stompOk);
  }
  {  // wire that opens for one step with no pedal force: stomp check before the next ride
    Rig r;
    r.cruise(3.0f);
    r.in.thr = 0;
    r.openL = r.openR = true;
    r.step();
    r.openL = r.openR = false;
    r.run(6000);
    CHECK(!r.st.armed && r.out.needStomp);
  }
}

int main() {
  testNotFitted();
  testStompCheck();
  testPadStop();
  testCutAndRefill();
  testKillSwitch();
  testOnlyReduces();
  testFailures();
  testBackstop();
  testReviewFixes();
  std::printf("pads: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
