#pragma once

#include <stdint.h>

#define BRAKE_INPUT_LOADCELL 1
#define BRAKE_INPUT_HALL     2

#if !defined(BRAKE_INPUT) || (BRAKE_INPUT != BRAKE_INPUT_LOADCELL && BRAKE_INPUT != BRAKE_INPUT_HALL)
#error "Define BRAKE_INPUT as BRAKE_INPUT_LOADCELL or BRAKE_INPUT_HALL"
#endif

// ---- Pin map (pcb/ELEC-control-board/SPEC.md) ----
static const int PIN_BUS_RX     = 26;
static const int PIN_BUS_TX     = 27;
static const uint32_t BUS_BAUD  = 19200;

static const int PIN_THR_ADC    = 32;  // J7.3 via 10k/12k divider
static const int PIN_BRK_IN     = 33;  // J8.3 via 10k (HX711 DOUT or Hall brake)
static const int PIN_BRK_SCK    = 15;  // J8.4 (HX711 SCK)

static const int PIN_ESTOP      = 34;  // J11.1, NC to GND (HIGH = pressed/cut)
static const int PIN_MODE       = 39;  // J11.2, momentary to GND
static const int PIN_DIR        = 14;  // J11.3, fwd/rev toggle to GND
static const int PIN_VBAT_SENSE = 36;  // 100k/5.6k divider

// ---- Speed modes (Dec 2: sport 10 (12 = later unlock only); gym max 7) ----
static const float SPEED_MODES_MPH[] = { 4.0f, 7.0f, 10.0f };
static const uint8_t NUM_SPEED_MODES = 3;
static const float SPEED_CAP_MPH     = 10.0f;  // Dec 2: sport 10 (12 = later unlock only); gym max 7

// ---- Hoverboard bus ----
static const uint8_t ID_LEFT         = 0;      // Gyroor master
static const uint8_t ID_RIGHT        = 1;      // Gyroor slave
static const uint32_t FRAME_MS       = 25;     // alternate wheels -> 50 ms per board
static const uint32_t LINK_TIMEOUT_MS = 300;   // no reply -> stop
static const int16_t BUS_MAX_SPEED   = 1000;   // Gen2.x full scale
// Bus units -> mph is NOT calibrated yet: throttle maps mode/cap onto BUS_MAX_SPEED, and the
// overspeed governor (wheel km/h from the bus replies) is what actually holds each mode's cap.
static const float KMH_PER_MPH       = 1.609344f;
// Ramps, applied once per 50 ms cycle. RAMP_UP copied from esp32/bench-keyboard (Nov 21 bench).
static const int16_t RAMP_UP         = 15;     // ~300 units/s
static const float CMD_PERIOD_S      = 0.050f; // speedNow updates once per two frames

// ---- Braking (Dec 2) ----
// Slowing down is set as a deceleration in g and turned into a ramp step using the master's voltage.
// Command 1000 = 100 % PWM ~ no-load wheel speed at the pack voltage (Kv ~16 rpm/V -> ~0.307 mph/V,
// design-notes; estimate, check wheels-up on the Dec 13 bench). The Gyroor boards have no current
// limit, so this ramp IS the braking-torque limit. All braking is regen (block commutation, complementary
// PWM); near 0 it becomes shorted-winding braking.
static const float MPH_PER_VOLT      = 0.307f; // no-load mph per pack volt at 100 % command (estimate)
static const float LIFT_DECEL_G      = 0.10f;  // throttle released or reduced, overspeed governor, low battery
static const float BRAKE_MIN_G       = 0.08f;  // brake just past BRAKE_OVERRIDE_THRESH
static const float BRAKE_MAX_G       = 0.30f;  // full electronic brake. + scrub pads ~0.13 g = ~0.43 g; rear grip ~0.45 g
static const float FAULT_DECEL_G     = 0.30f;  // e-stop / end-of-travel switch / sensor fault / link lost
static const float VBAT_REGEN_SOFT_V = 42.0f;  // above this, scale braking down (full pack -> BMS trip risk)
static const float VBAT_REGEN_HARD_V = 44.5f;
static const float REGEN_SOFT_FLOOR  = 0.5f;   // never less than half the requested braking
static const float VBAT_OV_FLAG_V    = 46.0f;  // flag in the log (board caps are 50 V)
static const float VBAT_DEFAULT_V    = 41.4f;  // used for the ramp until the master's reading is valid
// Feedforward for active braking (pedal or fault): command = wheel speed (in command units) minus a lead.
// The lead sets the braking current: I = lead/1000 * V / R. Without it the motor lags a plain ramp by
// ~0.5 s (~+10 ft from 12 mph). 950 units per g at 41.4 V assumes R ~0.40 ohm line-line, Ke 0.597 V*s/rad,
// 320 lb kart + rider (estimates). Calibrate on the Feb 7 runs: measured decel / requested decel.
static const float BRAKE_LEAD_PER_G  = 950.0f;
static const float THR_ARM_MAX       = 0.05f;  // throttle must be released to arm / re-arm

// ---- Throttle / Hall fault window (after 10k/12k divider) ----
static const float HALL_MIN_V        = 0.30f;
static const float HALL_MAX_V        = 2.45f;
static const float THR_ACTIVE_MIN_V  = 0.45f;  // placeholder until Dec 13 bench cal
static const float THR_ACTIVE_MAX_V  = 2.20f;

// ---- Brake ----
static const uint32_t HX711_TIMEOUT_MS    = 100;
static const int32_t  HX711_FULL_SCALE    = 200000;  // placeholder until Dec 13 bench cal
static const float    BRK_HALL_MIN_V      = 0.45f;   // placeholder until Dec 13 bench cal
static const float    BRK_HALL_MAX_V      = 2.20f;
static const float    BRAKE_OVERRIDE_THRESH = 0.05f;

// ---- Battery (12S LiFePO4, SPEC.md) ----
static const float VBAT_WARN_V       = 37.2f;
static const float VBAT_LIMP_V       = 36.0f;
static const float VBAT_STOP_V       = 34.8f;
static const uint32_t VBAT_IGNORE_MS = 10000;  // board's battery reading starts at a guess (SPEC)

// ---- Steering (Dec 2): rear-wheel speed difference, front 5 in swivel casters ----
// Rear-wheel-drive power-wheelchair layout: the ESP32 turns the steering-wheel angle into a path
// curvature and splits the rear wheel speeds. No steering at all without the ESP32 and both boards.
static const int PIN_I2C_SDA          = 21;      // J9.3 (AS5600) / J14.3 (MPU6050, planned)
static const int PIN_I2C_SCL          = 22;      // J9.4 / J14.4
static const uint32_t I2C_HZ          = 100000;
static const uint16_t I2C_TIMEOUT_MS  = 5;
static const uint32_t I2C_POLL_MS     = 10;      // AS5600 + MPU6050 read period
static const float WHEELBASE_M        = 1.194f;  // 47 in, rear axle to caster pivots (ESTIMATE, CAD)
static const float TRACK_M            = 0.744f;  // 29.3 in, rear wheel centers (ESTIMATE, CAD)
static const float WHEEL_LOCK_DEG     = 90.0f;   // steering wheel hard stops +-90 deg
static const float VIRTUAL_LOCK_DEG   = 30.0f;   // full lock acts like a 30 deg car front wheel
static const float LAT_G_MAX          = 0.40f;   // lateral limit, steady speed / accelerating (ESTIMATE)
static const float COMBINED_G_MAX     = 0.35f;   // friction circle, pedal braking / hard fault only: a_lat = sqrt(0.35^2 - decel^2)
static const float STEER_LIMIT_TAU_S  = 0.25f;   // kappa limit falls with this time constant (rises at once)
static const float STEER_LIMIT_FALL   = CMD_PERIOD_S / STEER_LIMIT_TAU_S;  // 0.2 per 50 ms cycle
static const float STEER_FAULT_SLEW_S = 0.3f;    // hard fault: kappa ramps from its last value to 0 in this time
static const float V2_FLOOR           = 0.25f;   // (m/s)^2: kappa limit uses max(v^2, 0.25) so it can't blow up at 0
static const uint16_t STEER_CENTER_RAW = 2048;   // PLACEHOLDER: AS5600 raw angle with the wheel straight (Dec 13 bench)
static const float STEER_DIR          = 1.0f;    // + wheel angle must = turn left (right wheel faster); flip on the bench
static const uint32_t STEER_TIMEOUT_MS = 100;    // no good AS5600 read -> steering fault (ramped stop)
// Gyro yaw-rate hold (MPU6050, optional: missing or bad read -> open-loop mix, NOT a fault)
static const float YAW_KP             = 0.5f;    // (m/s per side) per (rad/s) x 2/TRACK; tune at 4 / 7 mph before Feb 7
static const float YAW_CORR_MAX       = 0.10f;   // correction clamp, fraction of |speedNow|
static const float YAW_MIN_SPEED_MS   = 0.5f;    // hold only above this measured speed
static const float GYRO_SIGN          = 1.0f;    // + = counter-clockwise from above (chip flat, face up); bench check
static const uint32_t GYRO_CAL_MS     = 2000;    // bias averaging window (wheels stopped)
static const float GYRO_CAL_SPREAD_DPS = 2.0f;   // window restarts if the kart is bumped
static const uint8_t GYRO_MAX_FAILS   = 5;       // consecutive bad reads -> treat as missing, re-init each 1 s

// ---- Lights (Dec 2): brake / tail / reverse on the J13 WS2812B strip, docs/lights.md ----
// Display only. Worst-case current: 24 x 20 mA (red 255) + 2 white x 60 mA (REVERSE_BRIGHT 255) ~ 0.6 A,
// well under the 1.5 A buck; brightness values below are the cap (255 = full).
static const int PIN_LED_DATA          = 2;     // J13 via R19 470 ohm; GPIO2 is a strapping pin (unplug J13 if USB flashing fails)
static const uint16_t NUM_LEDS         = 24;
static const uint16_t REVERSE_LEDS     = 2;     // center LEDs turn white in reverse
static const uint8_t TAIL_BRIGHT       = 51;    // ~20 % red whenever powered
static const uint8_t BRAKE_BRIGHT      = 255;   // 100 % red
static const uint8_t REVERSE_BRIGHT    = 200;   // white, per channel
static const uint32_t LIGHTS_PERIOD_MS = 20;    // ~50 Hz
static const float LIGHT_BRAKE_ON_G    = 0.13f; // commanded slow-down that lights the brake (lift 0.10 and governor stay dark)
static const float LIGHT_BRAKE_OFF_G   = 0.11f; // hysteresis: off below this; must stay above LIFT_DECEL_G (0.10) so lift never holds the light
static const uint32_t LIGHT_BRAKE_HOLD_MS = 300; // stay lit at least this long once lit
static const uint32_t LIGHT_FLASH_HZ   = 4;     // fault while moving
static const uint32_t LIGHT_PULSE_MS   = 1000;  // stopped and disarmed after a fault
