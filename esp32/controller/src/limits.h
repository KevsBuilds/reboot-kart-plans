#pragma once
// Motion limits for the Reboot Kart controller: ONE header, units in every name.
// Approved Dec 7, 2026 (docs/braking.md "Approved limits (Dec 7)"). Pure C++: no Arduino, so the
// host tests and the kart sim (esp32/controller/host/) compile the same numbers as the firmware.
// Every value is an estimate until the Jan 10 / Feb 7 runs. Change a number here and in its lock at the end of this file.

#include <stdint.h>

static constexpr float G_MPS2 = 9.80665f;
static constexpr float MPS_PER_MPH = 0.44704f;

// ---- Hard ceilings: no runtime cap may exceed these (checked by static_assert below) ----
static constexpr float BRAKE_CAP_CEILING_G = 0.30f;
static constexpr float TURN_CAP_CEILING_G  = 0.18f;

// ---- Braking (deceleration commands, g) ----
static constexpr float BRAKE_CAP_G          = 0.18f;  // runtime brake cap = friction-ellipse brake axis
static constexpr float BRAKE_PEDAL_MIN_G    = 0.10f;  // pedal just past BRAKE_OVERRIDE_THRESH (Dec 7b; was 0.08): never weaker than lift
static constexpr float BRAKE_PEDAL_MAX_G    = 0.18f;  // full pedal (was 0.30)
static constexpr float FAULT_DECEL_G        = 0.18f;  // every hard fault and the kill switch / e-stop (was 0.30)
static constexpr float LIFT_DECEL_G         = 0.10f;  // throttle lift / reduced, overspeed governor
static constexpr float LOWBATT_STOP_DECEL_G = 0.10f;  // battery below VBAT_STOP_V
static constexpr float REBOOT_STOP_DECEL_G  = 0.10f;  // ESP32 rebooted while rolling

// ---- Acceleration and jerk ----
static constexpr float ACCEL_BEGINNER_G = 0.15f;  // 4 mph mode
static constexpr float ACCEL_NORMAL_G   = 0.15f;  // 7 mph mode
static constexpr float ACCEL_SPORT_G    = 0.20f;  // sport mode
static constexpr float JERK_DRIVE_G_PER_S = 0.50f;  // acceleration, throttle lift, governor, reboot-while-rolling stop
static constexpr float JERK_BRAKE_G_PER_S = 1.50f;  // brake pedal, kill switch / faults, low-battery stop (Dec 7b)

// ---- Steering (rear-wheel speed difference, front swivel casters) ----
static constexpr float TURN_CAP_G             = 0.14f;  // lateral cap: kappa_max = TURN_CAP_G*g / max(v, floor)^2
static constexpr float CURV_V_FLOOR_MPS       = 1.0f;   // speed floor in the kappa cap
static constexpr float VIRTUAL_LOCK_DEG       = 30.0f;  // full steering-wheel lock acts like a 30 deg car wheel
static constexpr float WHEEL_LOCK_DEG         = 90.0f;  // steering-wheel hard stops +-90 deg
// Curvature slew. Lock-to-lock = 2 x tan(30 deg) / WHEELBASE_M = 0.967 1/m -> 1.07 s at 0.9 (>= 1.0 s).
// At walking pace (1.3 m/s) the grip cap (0.81 1/m) is above the 30 deg lock, so the slew alone sets it.
static constexpr float KAPPA_SLEW_PER_M_PER_S = 0.90f;

// ---- Closed-loop decel trim (Dec 7b) ----
// The brake lead is sized for 320 lb, so a light rider brakes harder than asked. The controller
// estimates the real decel from the wheel speeds (low-pass, then derivative, low-pass again); if it is
// more than 5 % over the active brake decel for > 100 ms, the lead is scaled down; it creeps back up
// while under. The scale is kept between stops (it learns the rider), reset to 1 at boot.
static constexpr float DECEL_TRIM_OVER_FRAC   = 0.05f;
static constexpr uint32_t DECEL_TRIM_OVER_MS  = 100;
static constexpr float DECEL_TRIM_DOWN_PER_S  = 3.0f;   // lead scale reduction rate while over
static constexpr float DECEL_TRIM_UP_PER_S    = 0.05f;  // recovery rate: profile at full decel and real decel > 5 % under
static constexpr uint32_t DECEL_TRIM_SETTLE_MS = 300;  // trim-up only after the profile has held full decel this long (Dec 7c)
static constexpr float DECEL_TRIM_MIN         = 0.40f;  // never below 40 % of the nominal lead
static constexpr float LEAD_SCALE_BOOT        = 0.85f;  // trim starts here every boot (Dec 7c; was 1.0), learns from there
static constexpr float DECEL_EST_TAU_S        = 0.025f;  // wheel-speed and decel low-pass time constants

// ---- Yaw hold (open loop, default) and closed-loop yaw-rate mode (Dec 7b) ----
// Open loop: the curvature split is feedforward; a P correction of YAW_HOLD_KP x (target - measured)
// x track/2 m/s per side, clamped to +-YAW_HOLD_CLAMP_FRAC of |speed command|.
static constexpr float YAW_HOLD_KP          = 0.5f;
static constexpr float YAW_HOLD_CLAMP_FRAC  = 0.10f;
static constexpr float YAW_HOLD_MIN_MPS     = 0.5f;
// Closed loop (OFF until tuned on the kart): target yaw rate v x kappa, PI on the gyro, output in m/s
// per side on top of the curvature split, clamped to +-YAW_CL_CLAMP_FRAC of |speed command|; the
// integrator stops while saturated (anti-windup) and resets below YAW_HOLD_MIN_MPS, on a fault stop,
// or without a good gyro. Both modes only redistribute: while braking they may only reduce one side's
// braking (never add braking); while driving the two sides move by equal and opposite amounts.
static constexpr bool YAW_CLOSED_LOOP       = false;
static constexpr float YAW_CL_KP            = 1.0f;   // (m/s per side) per (rad/s)
static constexpr float YAW_CL_KI            = 2.0f;   // (m/s per side) per rad
static constexpr float YAW_CL_CLAMP_FRAC    = 0.30f;
static constexpr float YAW_CL_I_MAX_MPS     = 1.0f;   // integrator clamp (m/s per side)

// ---- Battery (12S LiFePO4), master's bus-reply voltage ----
static constexpr float VBAT_ARM_MAX_V        = 40.8f;  // resting average above this -> "PACK TOO FULL", no arming
static constexpr uint32_t VBAT_REST_AVG_MS   = 1000;   // resting window: wheels stopped, command 0
static constexpr float VBAT_SPORT_LOCK_V     = 42.0f;  // sport locked out above this (cap 7)
static constexpr float VBAT_WARN_V           = 37.2f;
static constexpr float VBAT_LIMP_V           = 36.0f;  // limp: 4 mph mode
static constexpr float VBAT_STOP_V           = 34.8f;  // stop at LOWBATT_STOP_DECEL_G
static constexpr uint32_t VBAT_DEBOUNCE_MS    = 1500;   // each low-battery level, set and clear
static constexpr float VBAT_PEAK_FLAG_V      = 43.5f;  // log flag: dump circuit on point (was 46.0)
static constexpr uint32_t VBAT_IGNORE_MS     = 10000;  // board's battery reading starts at a guess (SPEC)
static constexpr float VBAT_DEFAULT_V        = 41.4f;  // ramp conversion until the master's reading is valid

// ---- Fault checks ----
// Gyro yaw-rate vs commanded yaw (v x kappa). Conservative start (wide band): tripped only by a spin,
// a locked or dead wheel, or a wrong-sign sensor, not by normal tracking error. At the turn cap the
// commanded yaw is 0.31 rad/s (10 mph) to 0.82 rad/s (1.7 m/s, full lock); TRACK/WHEELBASE are +-10 %
// estimates and the curvature lags the command ~0.1-0.2 s through the board filter, so the band is
// 0.35 rad/s (20 deg/s) + 50 % of the target. Tighten after the Jan 10 logs.
static constexpr float YAW_MISMATCH_RAD_S   = 0.35f;
static constexpr float YAW_MISMATCH_FRAC    = 0.50f;
static constexpr uint32_t YAW_MISMATCH_MS   = 250;
static constexpr float YAW_CHECK_MIN_MPS    = 1.0f;
// Left/right wheel speed difference vs the kinematic split v x kappa x track (Dec 7b: not the command,
// because a yaw correction on voltage-mode boards shows up as force, not speed). Normal residual is the
// unachieved part of the turn, <= ~0.6 m/s at full lock (sim); a dead, stalled or runaway wheel gives ~v.
// Threshold max(1.0 m/s, 30 % of v).
static constexpr float WHEEL_MISMATCH_MPS   = 1.0f;
static constexpr float WHEEL_MISMATCH_FRAC  = 0.30f;
static constexpr uint32_t WHEEL_MISMATCH_MS = 300;
static constexpr float WHEEL_CHECK_MIN_MPS  = 1.0f;
static constexpr float REBOOT_ROLLING_MPH   = 0.5f;    // at boot: above this -> gentle stop
static constexpr uint32_t MANUAL_RESET_HOLD_MS = 3000; // mode button hold, stopped: clears watchdog / board-fault latch
static constexpr uint32_t AS5600_AGC_FAULT_MS  = 60;   // AGC pinned at a limit this long -> steering fault
static constexpr uint8_t AS5600_STATUS_BAD_READS = 2;  // MD=0, ML or MH on this many consecutive reads -> fault (Dec 7b)
static constexpr uint32_t LOOP_WDT_TIMEOUT_MS  = 1000; // loop stuck this long -> task watchdog reboot (Dec 7b; was 5 s)
static constexpr uint32_t GYRO_STILL_MS        = 2000; // wheels at 0 this long before the gyro bias is taken

// ---- Scrub pads: per-wheel regen limit (used only with PAD_SWITCHES_FITTED, params.h) ----
// The pads add braking the motors don't know about, so a wheel's regen is cut when its pad switch opens
// and refilled slowly until the measured total (pads + regen) reaches the request.
static constexpr float PAD_TOTAL_G            = 0.18f;  // measured pads + regen
static constexpr float PAD_WHEEL_SHARE_G      = 0.09f;  // one wheel's most regen in a pad stop (g of the whole kart)
static constexpr float PAD_REFILL_MIN_MPH     = 1.0f;   // no refill below this wheel speed
static constexpr float PAD_REFILL_G_PER_S     = 0.30f;  // PROPOSED: fastest refill per wheel (0 -> share in 0.3 s)
static constexpr float PAD_REFILL_GAIN_PER_S  = 2.0f;   // PROPOSED: refill slows down close to the total (loop lag ~0.15 s)
static constexpr uint32_t PAD_SETTLE_MS       = 200;    // PROPOSED: wait after a cut, measured decel lags the pads
static constexpr float PAD_LAG_S              = 0.10f;  // PROPOSED: speed reply age + board input filter (64 ms)
static constexpr float PAD_BACKSTOP_G         = 0.24f;  // PROPOSED: measured decel above this = pads on with a closed switch
static constexpr uint8_t PAD_BACKSTOP_READS   = 2;      // PROPOSED: consecutive fresh 50 ms steps above it
static constexpr uint8_t PAD_FRESH_READS      = 4;      // PROPOSED: fresh replies in a row before the backstop counts (a late one fakes a speed drop)
static constexpr float PAD_LOCK_MARGIN_MPS    = 0.30f;  // PROPOSED: one wheel slow in a pad stop = pad lock, not a board fault, while the other
static constexpr float PAD_LOCK_DECEL_G       = 0.05f;  //           wheel stays under (speed at contact + margin - this decel x time)
static constexpr uint32_t PAD_RELEASE_MS      = 100;    // PROPOSED: switch closed this long = pad released (opening acts at once)
static constexpr uint32_t PAD_PAIR_MS         = 200;    // PROPOSED: only one switch open this long = switch or cable fault
static constexpr uint32_t PAD_CELL_DEAD_MS    = 200;    // PROPOSED: switch open with no pedal force this long = load cell or wire fault
static constexpr float PAD_STOMP_MIN          = 0.50f;  // PROPOSED: brake input (0..1) that counts as a full stomp; calibrate on the bench

// ---- Compile-time ceilings ----
static_assert(PAD_TOTAL_G <= BRAKE_CAP_G, "pad stop total above the brake cap");
static_assert(PAD_WHEEL_SHARE_G > 0.0f && 2.0f * PAD_WHEEL_SHARE_G <= PAD_TOTAL_G, "two wheel shares above the pad stop total");
static_assert(PAD_BACKSTOP_G > PAD_TOTAL_G && PAD_BACKSTOP_G <= BRAKE_CAP_CEILING_G, "pad backstop must sit between the total and the ceiling");
static_assert(PAD_REFILL_G_PER_S > 0.0f && PAD_REFILL_G_PER_S <= PAD_WHEEL_SHARE_G / 0.2f, "pad refill must take >= 0.2 s");
static_assert(PAD_STOMP_MIN > 0.05f && PAD_STOMP_MIN <= 1.0f, "stomp threshold");
static_assert(BRAKE_CAP_G <= BRAKE_CAP_CEILING_G, "brake cap above ceiling");
static_assert(BRAKE_PEDAL_MAX_G <= BRAKE_CAP_G && FAULT_DECEL_G <= BRAKE_CAP_G, "decel above brake cap");
static_assert(LIFT_DECEL_G <= BRAKE_CAP_G && LOWBATT_STOP_DECEL_G <= BRAKE_CAP_G && REBOOT_STOP_DECEL_G <= BRAKE_CAP_G,
              "decel above brake cap");
static_assert(BRAKE_PEDAL_MIN_G <= BRAKE_PEDAL_MAX_G, "pedal range");
static_assert(BRAKE_PEDAL_MIN_G >= LIFT_DECEL_G, "a light brake press must never be weaker than lift-off");
static_assert(JERK_DRIVE_G_PER_S > 0.0f && JERK_BRAKE_G_PER_S >= JERK_DRIVE_G_PER_S, "jerk limits");
static_assert(YAW_HOLD_CLAMP_FRAC <= 0.30f && YAW_CL_CLAMP_FRAC <= 0.30f, "yaw authority above 30 %");
static_assert(DECEL_TRIM_MIN > 0.0f && DECEL_TRIM_MIN <= 1.0f, "trim range");
static_assert(LEAD_SCALE_BOOT >= DECEL_TRIM_MIN && LEAD_SCALE_BOOT <= 1.0f, "boot lead scale inside the trim range");
static_assert(TURN_CAP_G <= TURN_CAP_CEILING_G, "turn cap above ceiling");
static_assert(ACCEL_BEGINNER_G <= BRAKE_CAP_CEILING_G && ACCEL_NORMAL_G <= BRAKE_CAP_CEILING_G &&
              ACCEL_SPORT_G <= BRAKE_CAP_CEILING_G, "accel above ceiling");
static_assert(VBAT_STOP_V < VBAT_LIMP_V && VBAT_LIMP_V < VBAT_WARN_V && VBAT_WARN_V < VBAT_ARM_MAX_V, "battery levels");
static_assert(KAPPA_SLEW_PER_M_PER_S > 0.0f && KAPPA_SLEW_PER_M_PER_S <= 0.967f, "lock-to-lock must take >= 1.0 s");

// ---- Locks on the current values (not proof of approval) ----
// If one fails, don't revert or edit it just to pass: ask Kevin, then change the value and its lock together.
static_assert(BRAKE_CAP_CEILING_G == 0.30f && TURN_CAP_CEILING_G == 0.18f, "locked: hard ceilings");
static_assert(BRAKE_CAP_G == 0.18f && TURN_CAP_G == 0.14f, "locked: brake and turn caps");
static_assert(BRAKE_PEDAL_MIN_G == 0.10f && BRAKE_PEDAL_MAX_G == 0.18f, "locked: pedal braking");
static_assert(FAULT_DECEL_G == 0.18f, "locked: fault and kill-switch stop");
static_assert(LIFT_DECEL_G == 0.10f && LOWBATT_STOP_DECEL_G == 0.10f && REBOOT_STOP_DECEL_G == 0.10f, "locked: gentle stops");
static_assert(ACCEL_BEGINNER_G == 0.15f, "locked: beginner acceleration (Dec 10 docs: 0.10, and 0.08 below 1.5 mph; not in this code yet)");
static_assert(ACCEL_NORMAL_G == 0.15f && ACCEL_SPORT_G == 0.20f, "locked: acceleration");
static_assert(JERK_DRIVE_G_PER_S == 0.50f, "locked: drive jerk");
static_assert(JERK_BRAKE_G_PER_S == 1.50f, "locked: brake jerk (Dec 10 docs: 2.5; not in this code yet)");
static_assert(VBAT_ARM_MAX_V == 40.8f && VBAT_SPORT_LOCK_V == 42.0f && VBAT_WARN_V == 37.2f && VBAT_LIMP_V == 36.0f &&
              VBAT_STOP_V == 34.8f, "locked: battery levels");
static_assert(VBAT_DEBOUNCE_MS == 1500 && LOOP_WDT_TIMEOUT_MS == 1000 && MANUAL_RESET_HOLD_MS == 3000, "locked: debounce, watchdog, manual reset");
static_assert(AS5600_AGC_FAULT_MS == 60 && AS5600_STATUS_BAD_READS == 2, "locked: steering sensor faults");
static_assert(PAD_TOTAL_G == 0.18f && PAD_WHEEL_SHARE_G == 0.09f && PAD_REFILL_MIN_MPH == 1.0f, "locked: pad stop total, share and refill speed");
static_assert(PAD_REFILL_G_PER_S == 0.30f && PAD_REFILL_GAIN_PER_S == 2.0f && PAD_SETTLE_MS == 200 && PAD_LAG_S == 0.10f, "locked: pad regen refill");
static_assert(PAD_BACKSTOP_G == 0.24f && PAD_BACKSTOP_READS == 2 && PAD_FRESH_READS == 4, "locked: pad backstop");
static_assert(PAD_LOCK_MARGIN_MPS == 0.30f && PAD_LOCK_DECEL_G == 0.05f, "locked: pad wheel lock");
static_assert(PAD_RELEASE_MS == 100 && PAD_PAIR_MS == 200 && PAD_CELL_DEAD_MS == 200 && PAD_STOMP_MIN == 0.50f, "locked: pad switch checks");
