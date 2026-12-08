#pragma once
// Motion limits for the Reboot Kart controller: ONE header, units in every name.
// Approved Dec 7, 2026 (docs/braking.md "Approved limits (Dec 7)"). Pure C++: no Arduino, so the
// host tests and the kart sim (esp32/controller/host/) compile the same numbers as the firmware.
// Every value is an estimate until the Jan 10 / Feb 7 runs. Change a number here, nowhere else.

#include <stdint.h>

static constexpr float G_MPS2 = 9.80665f;
static constexpr float MPS_PER_MPH = 0.44704f;

// ---- Hard ceilings: no runtime cap may exceed these (checked by static_assert below) ----
static constexpr float BRAKE_CAP_CEILING_G = 0.30f;
static constexpr float TURN_CAP_CEILING_G  = 0.18f;

// ---- Braking (deceleration commands, g) ----
static constexpr float BRAKE_CAP_G          = 0.18f;  // runtime brake cap = friction-ellipse brake axis
static constexpr float BRAKE_PEDAL_MIN_G    = 0.08f;  // pedal just past BRAKE_OVERRIDE_THRESH (unchanged)
static constexpr float BRAKE_PEDAL_MAX_G    = 0.18f;  // full pedal (was 0.30)
static constexpr float FAULT_DECEL_G        = 0.18f;  // every hard fault and the kill switch / e-stop (was 0.30)
static constexpr float LIFT_DECEL_G         = 0.10f;  // throttle lift / reduced, overspeed governor
static constexpr float LOWBATT_STOP_DECEL_G = 0.10f;  // battery below VBAT_STOP_V
static constexpr float REBOOT_STOP_DECEL_G  = 0.10f;  // ESP32 rebooted while rolling

// ---- Acceleration and jerk ----
static constexpr float ACCEL_BEGINNER_G = 0.15f;  // 4 mph mode
static constexpr float ACCEL_NORMAL_G   = 0.15f;  // 7 mph mode
static constexpr float ACCEL_SPORT_G    = 0.20f;  // 10 mph mode
static constexpr float JERK_G_PER_S     = 0.50f;  // limit on both accel and decel commands

// ---- Steering (rear-wheel speed difference, front swivel casters) ----
static constexpr float TURN_CAP_G             = 0.14f;  // lateral cap: kappa_max = TURN_CAP_G*g / max(v, floor)^2
static constexpr float CURV_V_FLOOR_MPS       = 1.0f;   // speed floor in the kappa cap
static constexpr float VIRTUAL_LOCK_DEG       = 30.0f;  // full steering-wheel lock acts like a 30 deg car wheel
static constexpr float WHEEL_LOCK_DEG         = 90.0f;  // steering-wheel hard stops +-90 deg
// Curvature slew. Lock-to-lock = 2 x tan(30 deg) / WHEELBASE_M = 0.967 1/m -> 1.07 s at 0.9 (>= 1.0 s).
// At walking pace (1.3 m/s) the grip cap (0.81 1/m) is above the 30 deg lock, so the slew alone sets it.
static constexpr float KAPPA_SLEW_PER_M_PER_S = 0.90f;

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
// Left/right wheel speed vs the commanded split. Normal residual <= ~25 % of v (yaw hold <= 10 % per side,
// kappa error ~10 %); a dead, stalled or runaway wheel gives ~100 %. Threshold max(1.0 m/s, 30 % of v).
static constexpr float WHEEL_MISMATCH_MPS   = 1.0f;
static constexpr float WHEEL_MISMATCH_FRAC  = 0.30f;
static constexpr uint32_t WHEEL_MISMATCH_MS = 300;
static constexpr float WHEEL_CHECK_MIN_MPS  = 1.0f;
static constexpr float REBOOT_ROLLING_MPH   = 0.5f;    // at boot: above this -> gentle stop
static constexpr uint32_t MANUAL_RESET_HOLD_MS = 3000; // mode button hold, stopped: clears watchdog / board-fault latch
static constexpr uint32_t AS5600_AGC_FAULT_MS  = 60;   // AGC pinned at a limit this long -> steering fault
static constexpr uint32_t GYRO_STILL_MS        = 2000; // wheels at 0 this long before the gyro bias is taken

// ---- Compile-time ceilings ----
static_assert(BRAKE_CAP_G <= BRAKE_CAP_CEILING_G, "brake cap above ceiling");
static_assert(BRAKE_PEDAL_MAX_G <= BRAKE_CAP_G && FAULT_DECEL_G <= BRAKE_CAP_G, "decel above brake cap");
static_assert(LIFT_DECEL_G <= BRAKE_CAP_G && LOWBATT_STOP_DECEL_G <= BRAKE_CAP_G && REBOOT_STOP_DECEL_G <= BRAKE_CAP_G,
              "decel above brake cap");
static_assert(BRAKE_PEDAL_MIN_G <= BRAKE_PEDAL_MAX_G, "pedal range");
static_assert(TURN_CAP_G <= TURN_CAP_CEILING_G, "turn cap above ceiling");
static_assert(ACCEL_BEGINNER_G <= BRAKE_CAP_CEILING_G && ACCEL_NORMAL_G <= BRAKE_CAP_CEILING_G &&
              ACCEL_SPORT_G <= BRAKE_CAP_CEILING_G, "accel above ceiling");
static_assert(VBAT_STOP_V < VBAT_LIMP_V && VBAT_LIMP_V < VBAT_WARN_V && VBAT_WARN_V < VBAT_ARM_MAX_V, "battery levels");
static_assert(KAPPA_SLEW_PER_M_PER_S > 0.0f && KAPPA_SLEW_PER_M_PER_S <= 0.967f, "lock-to-lock must take >= 1.0 s");
