#pragma once
// Geometry, bus scaling and calibration values for the controller. Pure C++ (no Arduino) so the host
// tests and the kart sim use the same numbers. Motion LIMITS (g, jerk, caps, voltages, fault
// thresholds) are in limits.h, not here.

#include <stdint.h>
#include "limits.h"

// ---- Speed modes (Dec 2: sport 10 (12 = later unlock only); gym max 7) ----
static constexpr float SPEED_MODES_MPH[] = { 4.0f, 7.0f, 10.0f };
static constexpr float MODE_ACCEL_G[]    = { ACCEL_BEGINNER_G, ACCEL_NORMAL_G, ACCEL_SPORT_G };
static constexpr uint8_t NUM_SPEED_MODES = 3;
static constexpr uint8_t MODE_SPORT      = 2;
static constexpr float SPEED_CAP_MPH     = 10.0f;

// ---- Hoverboard bus ----
static constexpr uint8_t ID_LEFT          = 0;      // Gyroor master
static constexpr uint8_t ID_RIGHT         = 1;      // Gyroor slave
static constexpr uint32_t FRAME_MS        = 25;     // alternate wheels -> 50 ms per board
static constexpr uint32_t LINK_TIMEOUT_MS = 300;    // no reply from one board -> motor-board fault
static constexpr int16_t BUS_MAX_SPEED    = 1000;   // Gen2.x full scale
static constexpr uint8_t WSTATE_DISABLE   = 64;     // board firmware: input 0, filter-14 soft brake, then PWM off
// Sign of the bus-reply km/h for forward travel (right motor is mirror-mounted). BENCH CHECK Dec 13:
// only used to pick the stop direction after an ESP32 reboot while rolling.
static constexpr float BUS_KMH_SIGN_L    = 1.0f;
static constexpr float BUS_KMH_SIGN_R    = -1.0f;
static constexpr float KMH_PER_MPH        = 1.609344f;
static constexpr float CMD_PERIOD_S       = 0.050f; // control step (both wheels updated once per 2 frames)
static constexpr uint32_t CMD_PERIOD_MS   = 50;
// Bus units -> speed is NOT calibrated yet: throttle maps mode/cap onto BUS_MAX_SPEED, and the overspeed
// governor (wheel km/h from the bus replies) holds each mode's cap. Command 1000 = 100 % PWM ~ no-load
// wheel speed at the pack voltage (Kv ~16 rpm/V -> ~0.307 mph/V; check wheels-up on the Dec 13 bench).
static constexpr float MPH_PER_VOLT       = 0.307f;
// Brake feedforward: the command is held 'lead' below the speed profile, which sets the braking current
// (I = lead/1000 x V / R). 950 units per g at 41.4 V assumes R ~0.40 ohm line-line, Ke 0.597 V*s/rad,
// 320 lb (estimates). The profile (not the measured wheel) is the reference, so a wrong lead or a
// lighter/heavier rider changes the lag, not the decel rate. Calibrate Feb 7.
static constexpr float BRAKE_LEAD_PER_G   = 950.0f;
static constexpr float THR_ARM_MAX        = 0.05f;  // throttle released (arm / re-arm)
static constexpr float BRAKE_OVERRIDE_THRESH = 0.05f; // brake input above this overrides throttle
static constexpr float STOPPED_KMH        = 0.1f;   // both wheel replies below this = stopped

// ---- Steering geometry (Dec 2) ----
static constexpr float WHEELBASE_M        = 1.194f;  // 47 in, rear axle to caster pivots (ESTIMATE, CAD)
static constexpr float TRACK_M            = 0.744f;  // 29.3 in, rear wheel centers (ESTIMATE, CAD)
// Gyro yaw-rate hold (MPU6050, optional: missing or bad read -> open-loop mix, NOT a fault)
static constexpr float YAW_KP             = 0.5f;    // (m/s per side) per (rad/s) x 2/TRACK; tune at 4 / 7 mph before Feb 7
static constexpr float YAW_CORR_MAX       = 0.10f;   // correction clamp, fraction of |command|
static constexpr float YAW_MIN_SPEED_MS   = 0.5f;    // hold only above this measured speed
