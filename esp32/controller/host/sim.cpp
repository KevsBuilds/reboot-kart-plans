// Kart sim around the real controller code (../src/control.cpp). Run: make -C esp32/controller/host sim
// ESTIMATES ONLY: every vehicle number below is a CAD / datasheet guess until the Jan 10 scales and runs.
//
// Model (planar, 3 DOF body + 2 wheel spins), x forward, y left, yaw + = counter-clockwise from above:
//  - Rear-wheel drive and braking only. Front swivel casters carry load but give NO lateral or braking force.
//  - Load transfer: geometry from Fusion (GEO_* below: rear 66.3 %, h/L = 16.43/47); braking moves load off the rear (N_rear = m g GEO_REAR +
//    m a_x h/L); lateral transfer at the rear = GEO_REAR m a_y h / track (rear share of the roll moment).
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
static const double SPORT_MPH = SPEED_MODES_MPH[MODE_SPORT];
// Kart geometry from Fusion, Dec 8 (Kart Assembly with a 150 lb rider body): CG 15.84 in ahead of the rear
// axle centre, 13.2 in above it, axle 3.23 in above the ground -> CG height 16.43 in; wheelbase (caster
// pivot to rear axle) 47 in = WHEELBASE_M. Was: 48 in, 12.4 in, rear 65 %.
static const double GEO_L_IN = 47.0, GEO_H_IN = 16.43, GEO_B_IN = 15.84;
static const double GEO_REAR = 1.0 - GEO_B_IN / GEO_L_IN;  // static rear share, 0.663
static const double GEO_HL = GEO_H_IN / GEO_L_IN;          // 0.350

struct Kart {
  double m, Iz, L, h, bcg, T, rw, Jw, Ke, R, V, mu;
  double tauBoard = 0.064;
  double Cs = 12.0, Ca = 10.0;  // normalized tire stiffness: per unit slip ratio / per rad
};

struct Result {
  double vEvent, dist, time, peakG, peakUtil, utilBefore, slideFt, offsetFt;
  double latHeldG, latCmdG;  // steady-turn mode: lateral g held vs commanded (v^2 kappa)
  double yawRatio, gripPeakSteady;  // steady-turn mode: yaw achieved / commanded (last 1 s), peak grip used
  double leadScaleEnd;
  bool lock, padsCapped;
};

// Per-run options (defaults = firmware behaviour, no pads).
struct Opts {
  double brakeCapG = 0;      // 0 = firmware BRAKE_CAP_G; otherwise controlSetBrakeCap()
  bool yawClosedLoop = YAW_CLOSED_LOOP;
  double leadScale0 = -1;    // < 0 = boot value (1.0); else a learned trim from an earlier stop
  double padMu = 0;          // scrub pads at the end of pedal travel (FULL_BRAKE only); 0 = no pads
};
static Opts gOpt;
// Scrub pads: spring-limited to 60 lb normal force per side, engage over 0.1 s once the pedal is at the
// end of travel, rub on the rear tire tread; the pad force can't exceed that tire's grip (mu N).
static const double PAD_SPRING_N = 60 * 0.45359237 * 9.80665, PAD_ENGAGE_S = 0.1;

enum Case { FULL_BRAKE, KILL, FAULT_TURN };

static bool gTrace = false;
// balanced: start in a steady turn with the yaw balance already met (rear lateral force, slip angle,
// differential thrust and load transfer all at their steady values) and fire the event 25 ms in.
// steadyOnly: no event; hold the turn for 4 s and report the lateral g the controller actually holds.
static Result runCase(double mu, double riderLb, double v0Mph, Case cs, bool balanced = true, bool steadyOnly = false) {
  Kart k;
  k.m = (121.0 + riderLb) * LB;
  k.L = GEO_L_IN * IN;
  k.h = GEO_H_IN * IN;
  k.bcg = GEO_B_IN * IN;  // CG ahead of the rear axle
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
  if (gOpt.brakeCapG > 0) controlSetBrakeCap(st, (float)gOpt.brakeCapG);
  st.yawClosedLoop = gOpt.yawClosedLoop;
  if (gOpt.leadScale0 > 0) st.leadScale = (float)gOpt.leadScale0;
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
  // Sport is 7.5 mph (Dec 10). 10 mph runs are a what-if at the 10 mph ceiling (later unlock only).
  const double capMph = v0Mph <= SPORT_MPH ? SPORT_MPH : SPEED_CAP_MPH;
  controlSetModeCap(st, MODE_SPORT, (float)capMph);
  float upm = unitsPerMps((float)k.V);
  in.thr = (float)(v0 * upm / (capMph / SPEED_CAP_MPH * BUS_MAX_SPEED));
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
    double Nr = k.m * G * GEO_REAR, dN = GEO_REAR * k.m * ay * k.h / k.T;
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
  double yawSum = 0, yawCmdSum = 0;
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
      // Full pedal travel engages the scrub pads AND opens the end-of-travel switch in the e-stop chain
      // (CLAUDE.md), so a pad stop is a fault stop on the real kart (Dec 8).
      if (cs == FULL_BRAKE) {
        in.brk = 1.0f;
        if (gOpt.padMu > 0) in.estop = true;
      }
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
    double Nr = k.m * G * GEO_REAR + k.m * axF * k.h / k.L;
    double dN = GEO_REAR * k.m * ayF * k.h / k.T;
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
      if (gOpt.padMu > 0 && cs == FULL_BRAKE && eventDone) {
        double pad = gOpt.padMu * PAD_SPRING_N * std::fmin(1.0, (t - tEvent) / PAD_ENGAGE_S);
        if (pad > k.mu * N[s]) {
          pad = k.mu * N[s];
          res.padsCapped = true;
        }
        Tm[s] -= pad * k.rw * std::tanh(w[s] * k.rw / 0.02);  // kinetic friction, smooth through 0
      }
      // lock detection
      if (eventDone && !stoppedFlag && std::fabs(vxw) > 0.5 && std::fabs(w[s] * k.rw) < 0.1 * std::fabs(vxw)) {
        lockTimer[s] += dt;
        if (lockTimer[s] > 0.05) res.lock = true;
      } else {
        lockTimer[s] = 0;
      }
    }
    if (gTrace && it % 200 == 0 && (t > tEvent - 0.05 || steadyOnly))
      std::printf("t=%.2f vx=%.3f wL=%.3f wR=%.3f util=%.2f NL=%.0f FxL=%.0f FyL=%.0f vRef=%.3f aRef=%.2f cmd=%d/%d ax=%.2f r=%.3f aEst=%.3f ls=%.2f yI=%.2f st=%s\n", t - tEvent, vx, wL * k.rw, wR * k.rw, utilMax, N[0], Fx[0], Fy[0], st.vRef, st.aRef, out.cmdL, out.cmdR, ax / G, r, out.aEstG, st.leadScale, st.yawI, out.status);
    if (it == 0 || (t > preRoll - 0.5 && !eventDone)) res.utilBefore = std::fmax(res.utilBefore, utilMax);
    if (steadyOnly) {
      if (t > 0.5) res.gripPeakSteady = std::fmax(res.gripPeakSteady, utilMax);
      if (t > preRoll - 1.0) {  // average the last 1 s
        yawSum += r;
        yawCmdSum += vx * st.kappa;
      }
      if (t >= preRoll) {
        res.latHeldG = ayF / G;
        res.latCmdG = vx * vx * st.kappa / G;
        res.vEvent = vx / MPS_PER_MPH;
        res.yawRatio = yawCmdSum != 0 ? yawSum / yawCmdSum : 0;
        res.leadScaleEnd = st.leadScale;
        return res;
      }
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
  res.leadScaleEnd = st.leadScale;
  res.dist = (dist - distStart) / FT;
  res.time = stoppedFlag ? tStop : -1;
  res.offsetFt = offsetDir / FT;
  return res;
}

// ./build/sim                       full table
// ./build/sim point MU CAP RIDER MPH CASE          one stop (CAP 0 = firmware cap)
// ./build/sim trace RIDER MPH CASE [MU CAP PADMU YAWCL STEADY]   time trace (CASE 0 brake, 1 kill, 2 fault mid-turn)
int main(int argc, char **argv) {
  if (argc > 1 && !std::strcmp(argv[1], "point")) {  // point MU CAP RIDER MPH CASE  (CAP 0 = firmware cap)
    double mu = atof(argv[2]);
    gOpt.brakeCapG = atof(argv[3]);
    Result r = runCase(mu, atof(argv[4]), atof(argv[5]), (Case)atoi(argv[6]));
    std::printf("mu %.2f cap %.3f rider %.0f from %g mph case %d: %.1f ft, peak %.3f g, grip %.0f %%, lock %s\n", mu,
                gOpt.brakeCapG, atof(argv[4]), atof(argv[5]), atoi(argv[6]), r.dist, r.peakG, 100 * r.peakUtil,
                r.lock ? "YES" : "no");
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "trace")) {
    gTrace = true;
    double mu = argc > 5 ? atof(argv[5]) : 0.35;
    if (argc > 6) gOpt.brakeCapG = atof(argv[6]);
    if (argc > 7) gOpt.padMu = atof(argv[7]);
    if (argc > 8) gOpt.yawClosedLoop = atoi(argv[8]) != 0;
    bool steady = argc > 9 && atoi(argv[9]) != 0;
    runCase(mu, argc > 2 ? atof(argv[2]) : 120, argc > 3 ? atof(argv[3]) : 4, argc > 4 ? (Case)atoi(argv[4]) : FULL_BRAKE,
            !steady, steady);
    return 0;
  }
  const double mus[] = {0.35, 0.45, 0.55};
  const double riders[] = {120, 200};
  const double speeds[] = {4, 7, SPORT_MPH, 10};
  const char *names[] = {"full brake", "kill switch", "fault mid-turn"};
  std::printf("Reboot Kart sim (controller code + kart model; ESTIMATES). Brake cap %.2f g, fault %.2f g, brake jerk %.1f g/s, "
              "turn cap %.2f g, kappa slew %.1f 1/m/s, brake lead starts at %.2f. Kart 121 lb, V 40.0.\n"
              "Sport = %g mph (Dec 10); 10 mph rows are a what-if at the 10 mph ceiling. Stop targets are regen-only: "
              "7 mph <= 12 ft, %g mph <= 15 ft.\n\n",
              BRAKE_CAP_G, FAULT_DECEL_G, JERK_BRAKE_G_PER_S, TURN_CAP_G, KAPPA_SLEW_PER_M_PER_S, LEAD_SCALE_BOOT,
              SPORT_MPH, SPORT_MPH);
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
          else if (v == 7 && r.dist > 12.0) flag = ">12 ft";
          else if (v == SPORT_MPH && r.dist > 15.0) flag = ">15 ft";
          else if (v == 10 && r.dist > 15.0) flag = "(what-if >15 ft)";
          if (*flag) flagged++;
          bool turn = c == FAULT_TURN;
          char slide[16] = "-", off[16] = "-";
          if (turn) {
            std::snprintf(slide, sizeof slide, "%.2f", r.slideFt);
            std::snprintf(off, sizeof off, "%.1f", r.offsetFt);
          }
          std::printf("| %.2f | %.0f | %g (%.1f) | %s | %.1f | %.2f | %.3f | %.0f %% | %s | %s | %s | %s |\n", mu,
                      rider, v, r.vEvent, names[c], r.dist, r.time, r.peakG, 100 * r.peakUtil,
                      r.lock ? "YES" : "no", slide, off, flag);
        }
  std::printf("\n%d flagged cases\n", flagged);
  // Yaw balance at the turn cap, steady state (independent of mass and speed: every force scales with m g).
  {
    double h = GEO_H_IN * IN, b = GEO_B_IN * IN, T = TRACK_M, a = TURN_CAP_G;
    double Nr = GEO_REAR, dN = GEO_REAR * a * h / T;            // per unit m g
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
  // ---- Decel trim: first stop after boot (lead scale 1.0) vs the next stop (scale learned on the first) ----
  std::printf("\nDecel trim (full brake, cap %.2f g, goal peak <= %.3f g): first stop after boot (lead scale starts at %.2f) "
              "vs the next stop with the learned scale.\n\n| mu | rider lb | from mph | first: peak g / ft / scale after | learned: peak g / ft "
              "| meets cap + 5 %%? |\n|---|---|---|---|---|---|\n",
              BRAKE_CAP_G, BRAKE_CAP_G * (1 + DECEL_TRIM_OVER_FRAC), LEAD_SCALE_BOOT);
  for (double mu : {0.45})
    for (double rider : riders)
      for (double v : speeds) {
        gOpt = Opts();
        Result a = runCase(mu, rider, v, FULL_BRAKE);
        gOpt.leadScale0 = a.leadScaleEnd;
        Result b = runCase(mu, rider, v, FULL_BRAKE);
        gOpt = Opts();
        double lim = BRAKE_CAP_G * (1 + DECEL_TRIM_OVER_FRAC) + 5e-4;
        std::printf("| %.2f | %.0f | %g | %.3f / %.1f / %.2f | %.3f / %.1f | first %s, learned %s |\n", mu, rider, v,
                    a.peakG, a.dist, a.leadScaleEnd, b.peakG, b.dist, a.peakG <= lim ? "yes" : "NO",
                    b.peakG <= lim ? "yes" : "NO");
      }

  // ---- Steering: open-loop yaw hold vs closed-loop yaw-rate mode, steady turn at full lock ----
  std::printf("\nSteady turn, full lock requested, 4 s, no event. Yaw = achieved / commanded (v x kappa, last 1 s); grip = "
              "peak rear tire use after 0.5 s.\nOpen loop: P %.2f, clamp +-%.0f %%. Closed loop: PI %.1f / %.1f, clamp "
              "+-%.0f %%.\n\n| mu | rider lb | mph | lat g cmd | open loop: yaw / grip | closed loop: yaw / grip |\n"
              "|---|---|---|---|---|---|\n",
              YAW_HOLD_KP, 100 * YAW_HOLD_CLAMP_FRAC, YAW_CL_KP, YAW_CL_KI, 100 * YAW_CL_CLAMP_FRAC);
  for (double mu : mus)
    for (double rider : riders)
      for (double v : {4.0, 7.0, 10.0}) {
        gOpt = Opts();
        gOpt.yawClosedLoop = false;
        Result o = runCase(mu, rider, v, FAULT_TURN, false, true);
        gOpt.yawClosedLoop = true;
        Result c = runCase(mu, rider, v, FAULT_TURN, false, true);
        gOpt = Opts();
        std::printf("| %.2f | %.0f | %g | %.3f | %.0f %% / %.0f %% | %.0f %% / %.0f %%%s |\n", mu, rider, v, o.latCmdG,
                    100 * o.yawRatio, 100 * o.gripPeakSteady, 100 * c.yawRatio, 100 * c.gripPeakSteady,
                    c.gripPeakSteady >= 0.999 ? " SLIDE" : "");
      }

  // ---- Grip-test scenario: brake cap from a measured mu, with and without the scrub pads ----
  std::printf("\nGrip-test scenario: brake cap = 0.85 x %.3f mu / (1 + %.3f mu) (Fusion CG), clamped to the %.2f g ceiling; tire mu = "
              "that mu; full pedal (pads engage at end of travel, 60 lb/side spring, never above tire grip). First stop "
              "after boot. Cells: stop ft, peak g. Targets are regen-only (pads never count): 7 mph <= 12 ft, %g mph <= 15 ft "
              "(10 mph: what-if vs 15 ft); OK / MISS on the no-pads column only.\n\n"
              "| mu | cap g | rider lb | from mph | no pads | pads mu 0.15 | pads mu 0.5 |\n|---|---|---|---|---|---|---|\n",
              GEO_REAR, GEO_HL, BRAKE_CAP_CEILING_G, SPORT_MPH);
  for (double mu : {0.35, 0.45, 0.55, 0.65}) {
    double capRaw = 0.85 * GEO_REAR * mu / (1 + GEO_HL * mu), cap = std::fmin(capRaw, (double)BRAKE_CAP_CEILING_G);
    for (double rider : riders)
      for (double v : {7.0, SPORT_MPH, 10.0}) {
        char cells[3][64];
        double padMus[3] = {0, 0.15, 0.5};
        for (int q = 0; q < 3; q++) {
          gOpt = Opts();
          gOpt.brakeCapG = cap;
          gOpt.padMu = padMus[q];
          Result r = runCase(mu, rider, v, FULL_BRAKE);
          double target = v == 7.0 ? 12.0 : 15.0;
          const char *mark = q != 0 ? "" : (r.dist <= target ? "OK" : "MISS");
          std::snprintf(cells[q], sizeof cells[q], "%.1f ft, %.2f g %s%s%s", r.dist, r.peakG, mark, r.lock ? " LOCK" : "",
                        r.peakUtil >= 0.999 && !r.lock ? " SLIDE" : "");
        }
        gOpt = Opts();
        char capS[32];
        std::snprintf(capS, sizeof capS, capRaw > cap ? "%.3f (calc %.3f)" : "%.3f", cap, capRaw);
        std::printf("| %.2f | %s | %.0f | %g | %s | %s | %s |\n", mu, capS, rider, v, cells[0], cells[1], cells[2]);
      }
  }
  return 0;
}
