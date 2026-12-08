// Kart sim around the real controller code (../src/control.cpp). Run: make -C esp32/controller/host sim
// ESTIMATES ONLY: every vehicle number below is a CAD / datasheet guess until the Jan 10 scales and runs.
//
// Model (planar, 3 DOF body + 2 wheel spins), x forward, y left, yaw + = counter-clockwise from above:
//  - Rear-wheel drive and braking only. Front swivel casters carry load but give NO lateral or braking force.
//  - Load transfer: rear 65 % static, h/L = 12.4/48; braking moves load off the rear (N_rear = m g 0.65 +
//    m a_x h/L); lateral transfer at the rear = 0.65 m a_y h / track (rear share of the roll moment).
//  - Tires: per rear wheel, force demand from slip ratio and slip angle, limited to the friction circle mu N.
//    Grip used = |F| / (mu N); 100 % = sliding.
//  - Steering yaw balance: the rear lateral force acts b behind the CG, so a steady turn needs
//    F_y b = (F_xR - F_xL) track/2 from differential thrust; both come out of each rear tire's circle.
//  - Motors: voltage-mode PWM (command 1000 = 100 % duty), I = (d V - Ke w)/R, T = Ke I, regen allowed,
//    R 0.40 ohm, Ke 0.597 V s/rad (=> 0.307 mph/V no-load, as in params.h), board input filter 64 ms.
//  - Bus timing: one control step per 50 ms; left frame at the step, right frame 25 ms later; each reply
//    carries that wheel's speed at that moment. Gyro: true yaw rate through a 42 Hz (DLPF 3) filter.
//  - Rear-wheel lock: wheel surface speed < 10 % of its ground speed while the ground speed > 0.5 m/s
//    for > 50 ms.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <vector>
#include "control.h"

static const double LB = 0.45359237, IN = 0.0254, FT = 0.3048;
static const double G = 9.80665;

struct Kart {
  double m, Iz, L, h, bcg, T, rw, Jw, Ke, R, V, mu;
  double tauBoard = 0.064;
  double Cs = 12.0, Ca = 10.0;  // normalized tire stiffness: per unit slip ratio / per rad
};

struct Result {
  double vEvent, dist, time, peakG, peakUtil, utilBefore, slideFt, offsetFt;
  double latHeldG, latCmdG;  // steady-turn mode: lateral g held vs commanded (v^2 kappa)
  bool lock;
};

enum Case { FULL_BRAKE, KILL, FAULT_TURN };

static bool gTrace = false;
// balanced: start in a steady turn with the yaw balance already met (rear lateral force, slip angle,
// differential thrust and load transfer all at their steady values) and fire the event 25 ms in.
// steadyOnly: no event; hold the turn for 4 s and report the lateral g the controller actually holds.
static Result runCase(double mu, double riderLb, double v0Mph, Case cs, bool balanced = true, bool steadyOnly = false) {
  Kart k;
  k.m = (121.0 + riderLb) * LB;
  k.L = 48 * IN;
  k.h = 12.4 * IN;
  k.bcg = 0.35 * k.L;  // rear 65 % static -> CG 35 % of L ahead of the rear axle
  k.T = TRACK_M;
  k.Iz = k.m * (k.L * k.L + k.T * k.T) / 12.0;
  k.Ke = 0.597;
  k.rw = k.Ke * MPH_PER_VOLT * MPS_PER_MPH;  // consistent with 0.307 mph/V no-load
  k.Jw = 0.012;
  k.R = 0.40;
  k.V = 40.0;
  k.mu = mu;

  const double dt = 0.00005;
  const double v0 = v0Mph * MPS_PER_MPH;

  // Controller: boot stopped, arm, then put it in a steady cruise at v0 (sport mode, no accel transient).
  CtrlState st;
  CtrlIn in;
  CtrlOut out;
  controlInit(st, false);
  in.linkL = in.linkR = true;
  in.vbat = (float)k.V;
  in.vbatValid = true;
  uint32_t tMs = 0;
  for (int i = 0; i < 30; i++) {
    tMs += CMD_PERIOD_MS;
    in.nowMs = tMs;
    controlStep(st, in, out);
  }
  if (!st.armed) {
    std::printf("controller did not arm\n");
    return Result{};
  }
  st.mode = MODE_SPORT;
  float upm = unitsPerMps((float)k.V);
  in.thr = (float)(v0 * upm / BUS_MAX_SPEED);  // sport: cap 10 / SPEED_CAP 10 = 1
  st.vRef = (float)v0;
  bool turn = (cs == FAULT_TURN);
  in.steerDeg = turn ? 90.0f : 0.0f;  // full lock requested; the controller clamps to the turn cap
  st.kappa = turn ? kappaLimit((float)v0, 0.0f) : 0.0f;
  double kap = st.kappa;

  // Vehicle state at steady speed / steady turn
  double vx = v0, vy = 0, r = v0 * kap, psi = 0, X = 0, Y = 0;
  double ay = r * vx;
  double vxs[2] = {vx - r * k.T / 2, vx + r * k.T / 2};
  double wv[2], dv[2];
  {
    // Yaw balance: F_y (all at the rear, b behind the CG) needs F_xR - F_xL = 2 b F_y / track.
    double Fy = k.m * ay, dFx = 2 * k.bcg * Fy / k.T;
    double Nr = k.m * G * 0.65, dN = 0.65 * k.m * ay * k.h / k.T;
    double N[2] = {Nr / 2 - dN, Nr / 2 + dN};
    double fx[2] = {-dFx / 2, dFx / 2};
    double fyEach[2] = {Fy * N[0] / Nr, Fy * N[1] / Nr};
    double alpha = -fyEach[0] / (k.Ca * N[0]);  // same slip angle both sides (same lateral velocity)
    if (balanced && turn) vy = std::tan(alpha) * std::fmax(vx, 0.5) + r * k.bcg;
    for (int s2 = 0; s2 < 2; s2++) {
      double sx = (balanced && turn) ? fx[s2] / (k.Cs * N[s2]) : 0.0;
      wv[s2] = vxs[s2] * (1 + sx) / k.rw;
      double I = (balanced && turn) ? fx[s2] * k.rw / k.Ke : 0.0;
      dv[s2] = (I * k.R + k.Ke * wv[s2]) / k.V;
    }
  }
  double wL = wv[0], wR = wv[1], dL = dv[0], dR = dv[1];
  double dCmdL = dL, dCmdR = dR;
  double ax = 0, gyro = r;
  double axF = 0, ayF = ay;  // load transfer uses accelerations through a 20 ms chassis lag
  double kmhL = (vx - r * k.T / 2) * 3.6, kmhR = (vx + r * k.T / 2) * 3.6;

  const double preRoll = (turn && balanced) ? 0.0 : (steadyOnly ? 4.0 : 2.0);
  const double tEvent = steadyOnly ? 1e9 : preRoll + 0.025;  // event lands mid-cycle
  double t = 0, nextStep = 0, nextRight = 0.025;
  bool eventDone = false, stoppedFlag = false;
  Result res{};
  double distStart = 0, dist = 0, tStop = 0;
  std::vector<double> axWin;
  double lockTimer[2] = {0, 0};
  double offsetDir = 0;
  double headingAtEvent = 0, xE = 0, yE = 0;
  bool rightPending = false;
  int16_t pendingR = 0;

  for (int it = 0; it < (int)(14.0 / dt); it++) {
    t = it * dt;
    // ---- event ----
    if (!eventDone && t >= tEvent) {
      eventDone = true;
      res.vEvent = vx / MPS_PER_MPH;
      distStart = dist;
      headingAtEvent = psi;
      xE = X;
      yE = Y;
      if (cs == FULL_BRAKE) in.brk = 1.0f;
      if (cs == KILL) in.estop = true;
      if (cs == FAULT_TURN) in.steerFault = true;
    }
    // ---- controller step + left frame every 50 ms; right frame 25 ms later ----
    if (t >= nextStep - 1e-9) {
      nextStep += CMD_PERIOD_S;
      tMs += CMD_PERIOD_MS;
      in.nowMs = tMs;
      in.kmhL = (float)(BUS_KMH_SIGN_L * kmhL);
      in.kmhR = (float)(BUS_KMH_SIGN_R * kmhR);
      in.gyroOk = true;
      in.yawRadS = (float)gyro;
      controlStep(st, in, out);
      dCmdL = out.disable ? 0.0 : out.cmdL / 1000.0;
      kmhL = k.rw * wL * 3.6;  // left reply
      pendingR = out.cmdR;
      rightPending = true;
      nextRight = t + 0.025;
    }
    if (rightPending && t >= nextRight - 1e-9) {
      rightPending = false;
      dCmdR = out.disable ? 0.0 : pendingR / 1000.0;
      kmhR = k.rw * wR * 3.6;  // right reply
    }
    // ---- boards: input filter ----
    dL += (dCmdL - dL) * dt / k.tauBoard;
    dR += (dCmdR - dR) * dt / k.tauBoard;
    // ---- loads ----
    double Nr = k.m * G * 0.65 + k.m * axF * k.h / k.L;
    double dN = 0.65 * k.m * ayF * k.h / k.T;
    double N[2] = {std::fmax(0.0, Nr / 2 - dN), std::fmax(0.0, Nr / 2 + dN)};  // left, right
    // ---- tires ----
    double w[2] = {wL, wR}, d[2] = {dL, dR}, ys[2] = {k.T / 2, -k.T / 2};
    double Fx[2], Fy[2], Tm[2];
    double utilMax = 0;
    for (int s = 0; s < 2; s++) {
      double vxw = vx - r * ys[s], vyw = vy - r * k.bcg;
      double den = std::fmax(std::fabs(vxw), 0.5);  // slip-velocity floor (numerics at a near-stop)
      double sx = (w[s] * k.rw - vxw) / den;
      double al = std::atan2(vyw, den);
      double fx = k.Cs * N[s] * sx, fy = -k.Ca * N[s] * al;
      double mag = std::hypot(fx, fy), lim = k.mu * N[s];
      if (mag > lim && mag > 0) {
        fx *= lim / mag;
        fy *= lim / mag;
      }
      Fx[s] = fx;
      Fy[s] = fy;
      double util = lim > 0 ? std::hypot(fx, fy) / lim : 1.0;
      utilMax = std::fmax(utilMax, util);
      double I = (d[s] * k.V - k.Ke * w[s]) / k.R;
      Tm[s] = k.Ke * I;
      // lock detection
      if (eventDone && !stoppedFlag && std::fabs(vxw) > 0.5 && std::fabs(w[s] * k.rw) < 0.1 * std::fabs(vxw)) {
        lockTimer[s] += dt;
        if (lockTimer[s] > 0.05) res.lock = true;
      } else {
        lockTimer[s] = 0;
      }
    }
    if (gTrace && it % 200 == 0 && t > tEvent - 2.1)
      std::printf("t=%.2f vx=%.3f wL=%.3f wR=%.3f util=%.2f NL=%.0f FxL=%.0f FyL=%.0f vRef=%.3f aRef=%.2f cmd=%d/%d ax=%.2f r=%.3f\n", t - tEvent, vx, wL * k.rw, wR * k.rw, utilMax, N[0], Fx[0], Fy[0], st.vRef, st.aRef, out.cmdL, out.cmdR, ax / G, r);
    if (it == 0 || (t > preRoll - 0.5 && !eventDone)) res.utilBefore = std::fmax(res.utilBefore, utilMax);
    if (steadyOnly && t >= preRoll) {
      res.latHeldG = ayF / G;
      res.latCmdG = vx * vx * st.kappa / G;
      res.vEvent = vx / MPS_PER_MPH;
      res.utilBefore = utilMax;
      return res;
    }
    if (eventDone && !stoppedFlag) res.peakUtil = std::fmax(res.peakUtil, utilMax);
    // ---- dynamics ----
    double sumFx = Fx[0] + Fx[1], sumFy = Fy[0] + Fy[1];
    ax = sumFx / k.m;
    ay = sumFy / k.m;
    axF += (ax - axF) * dt / 0.020;
    ayF += (ay - ayF) * dt / 0.020;
    double rdot = (-k.bcg * sumFy + k.T / 2 * (Fx[1] - Fx[0])) / k.Iz;
    vx += (ax + r * vy) * dt;
    vy += (ay - r * vx) * dt;
    r += rdot * dt;
    wL += (Tm[0] - Fx[0] * k.rw) / k.Jw * dt;
    wR += (Tm[1] - Fx[1] * k.rw) / k.Jw * dt;
    psi += r * dt;
    X += (vx * std::cos(psi) - vy * std::sin(psi)) * dt;
    Y += (vx * std::sin(psi) + vy * std::cos(psi)) * dt;
    dist += std::hypot(vx, vy) * dt;
    gyro += (r - gyro) * dt / 0.0038;
    if (eventDone && !stoppedFlag) {
      res.slideFt += std::fabs(vy - r * k.bcg) * dt / FT;  // rear axle sliding sideways
      axWin.push_back(-ax);
      if (axWin.size() > 400) axWin.erase(axWin.begin());  // 20 ms average
      double avg = 0;
      for (double a : axWin) avg += a;
      avg /= axWin.size();
      res.peakG = std::fmax(res.peakG, avg / G);
      if (std::hypot(vx, vy) < 0.02 && t > tEvent + 0.2) {
        stoppedFlag = true;
        tStop = t - tEvent;
        // lateral offset from the tangent line at the event (toward the turn)
        double dx = X - xE, dy = Y - yE;
        offsetDir = -std::sin(headingAtEvent) * dx + std::cos(headingAtEvent) * dy;
        break;
      }
    }
  }
  res.dist = (dist - distStart) / FT;
  res.time = stoppedFlag ? tStop : -1;
  res.offsetFt = offsetDir / FT;
  return res;
}

// ./build/sim                       full table
// ./build/sim trace RIDER MPH CASE    time trace at mu 0.35 (CASE 0 brake, 1 kill, 2 fault mid-turn)
int main(int argc, char **argv) {
  if (argc > 1 && !std::strcmp(argv[1], "trace")) {
    gTrace = true;
    runCase(0.35, argc > 2 ? atof(argv[2]) : 120, argc > 3 ? atof(argv[3]) : 4, argc > 4 ? (Case)atoi(argv[4]) : FULL_BRAKE);
    return 0;
  }
  const double mus[] = {0.35, 0.45, 0.55};
  const double riders[] = {120, 200};
  const double speeds[] = {4, 7, 8, 10};
  const char *names[] = {"full brake", "kill switch", "fault mid-turn"};
  std::printf("Reboot Kart sim (controller code + kart model; ESTIMATES). Brake cap %.2f g, fault %.2f g, jerk %.1f g/s, "
              "turn cap %.2f g, kappa slew %.1f 1/m/s. Kart 121 lb, V 40.0.\n\n",
              BRAKE_CAP_G, FAULT_DECEL_G, JERK_G_PER_S, TURN_CAP_G, KAPPA_SLEW_PER_M_PER_S);
  std::printf("| mu | rider lb | from mph | case | stop ft | time s | peak g | peak grip used | lock | "
              "rear slide ft | offset ft | flag |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n");
  int flagged = 0;
  for (double mu : mus)
    for (double rider : riders)
      for (double v : speeds)
        for (int c = 0; c < 3; c++) {
          Result r = runCase(mu, rider, v, (Case)c);
          const char *flag = "";
          if (r.lock) flag = "LOCK";
          else if (r.peakUtil >= 0.999) flag = "SLIDE";
          else if (v == 10 && r.dist > 15.0) flag = ">15 ft";
          else if (v == 8 && r.dist > 10.0) flag = ">10 ft";
          if (*flag) flagged++;
          bool turn = c == FAULT_TURN;
          char slide[16] = "-", off[16] = "-";
          if (turn) {
            std::snprintf(slide, sizeof slide, "%.2f", r.slideFt);
            std::snprintf(off, sizeof off, "%.1f", r.offsetFt);
          }
          std::printf("| %.2f | %.0f | %.0f (%.1f) | %s | %.1f | %.2f | %.3f | %.0f %% | %s | %s | %s | %s |\n", mu,
                      rider, v, r.vEvent, names[c], r.dist, r.time, r.peakG, 100 * r.peakUtil,
                      r.lock ? "YES" : "no", slide, off, flag);
        }
  std::printf("\n%d flagged cases\n", flagged);
  // Yaw balance at the turn cap, steady state (independent of mass and speed: every force scales with m g).
  {
    double L = 48 * IN, h = 12.4 * IN, b = 0.35 * L, T = TRACK_M, a = TURN_CAP_G;
    double Nr = 0.65, dN = 0.65 * a * h / T;            // per unit m g
    double NL = Nr / 2 - dN, NR = Nr / 2 + dN;           // inner (left turn) / outer
    double dFx = 2 * b * a / T;                          // F_xR - F_xL
    double fyL = a * NL / Nr, fyR = a * NR / Nr;
    std::printf("\nYaw balance, steady turn at the %.2f g turn cap (all lateral force on the rear, b = %.0f in behind the CG):\n"
                "differential thrust F_xR - F_xL = %.3f m g; inner rear load %.3f m g, outer %.3f m g.\n\n"
                "| mu | inner rear tire grip used | outer rear tire grip used |\n|---|---|---|\n",
                a, b / IN, dFx, NL, NR);
    for (double mu : mus)
      std::printf("| %.2f | %.0f %% | %.0f %% |\n", mu, 100 * std::hypot(dFx / 2, fyL) / (mu * NL),
                  100 * std::hypot(dFx / 2, fyR) / (mu * NR));
  }
  // Steering yaw balance: hold a full-lock request for 4 s (turn cap applies) and see what lateral g the
  // controller actually holds. Open-loop mix + yaw hold (YAW_KP, +-YAW_CORR_MAX) on voltage-mode boards.
  std::printf("\nSteady turn, full lock requested, 4 s (no event):\n\n| mu | rider lb | mph | lat g commanded | lat g held | "
              "held / commanded | grip used |\n|---|---|---|---|---|---|---|\n");
  for (double mu : mus)
    for (double rider : riders)
      for (double v : speeds) {
        Result r = runCase(mu, rider, v, FAULT_TURN, false, true);
        std::printf("| %.2f | %.0f | %.0f (%.1f) | %.3f | %.3f | %.0f %% | %.0f %% |\n", mu, rider, v, r.vEvent, r.latCmdG,
                    r.latHeldG, r.latCmdG > 0 ? 100 * r.latHeldG / r.latCmdG : 0.0, 100 * r.utilBefore);
      }
  return 0;
}
