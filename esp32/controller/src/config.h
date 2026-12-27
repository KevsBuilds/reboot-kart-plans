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

#include "params.h"   // geometry, bus scaling, calibration (pure C++)
#include "limits.h"   // all motion limits (g, jerk, caps, voltages, fault thresholds)

// ---- Throttle / Hall fault window (after 10k/12k divider) ----
static const float HALL_MIN_V        = 0.30f;
static const float HALL_MAX_V        = 2.45f;
static const float THR_ACTIVE_MIN_V  = 0.45f;  // placeholder until Dec 13 bench cal
static const float THR_ACTIVE_MAX_V  = 2.20f;

// ---- Brake ----
static const uint32_t HX711_TIMEOUT_MS    = 100;
static_assert(HX711_TIMEOUT_MS == 100, "locked: sensor timeout");
static const uint32_t HX711_EXPECT_MS     = 20;      // 80 Hz RATE mod -> 12.5 ms; warn at boot if slower than this
static const int32_t  HX711_FULL_SCALE    = 200000;  // placeholder until Dec 13 bench cal
static const uint32_t HX711_TARE_MS       = 500;     // zero = average over this window at power-up (Dec 8; was 1 sample)
static const int32_t  HX711_TARE_SPREAD   = HX711_FULL_SCALE / 50;  // window restarts if it moves > 2 % (foot on pedal)
static const float    BRK_HALL_MIN_V      = 0.45f;   // placeholder until Dec 13 bench cal
static const float    BRK_HALL_MAX_V      = 2.20f;

// ---- I2C sensors (AS5600 on J9, MPU6050 on J14) ----
static const int PIN_I2C_SDA          = 21;      // J9.3 / J14.3
static const int PIN_I2C_SCL          = 22;      // J9.4 / J14.4
static const uint32_t I2C_HZ          = 100000;
static const uint16_t I2C_TIMEOUT_MS  = 5;       // Wire.setTimeOut: a stuck bus must not stall the loop
static const uint32_t I2C_POLL_MS     = 10;      // AS5600 + MPU6050 read period
static const uint16_t STEER_CENTER_RAW = 2048;   // PLACEHOLDER: AS5600 raw angle with the wheel straight (Dec 13 bench)
static const float STEER_DIR          = 1.0f;    // + wheel angle must = turn left (right wheel faster); flip on the bench
static const uint32_t STEER_TIMEOUT_MS = 100;    // no good AS5600 read -> steering fault (ramped stop)
static_assert(STEER_TIMEOUT_MS == 100, "locked: sensor timeout");
static const uint8_t AS5600_AGC_MAX   = 128;     // 3.3 V supply: AGC range 0..128 (255 in 5 V mode); 0 or max = at limit
static const float GYRO_SIGN          = 1.0f;    // + = counter-clockwise from above (chip flat, face up); bench check
static const float GYRO_CAL_SPREAD_DPS = 2.0f;   // bias window restarts if the kart is bumped
static const uint8_t GYRO_MAX_FAILS   = 5;       // consecutive bad reads -> treat as missing, re-init each 1 s
static const uint8_t MPU_DLPF_CFG     = 3;       // gyro DLPF ~42-44 Hz, ~4.8 ms delay (was 4: ~20 Hz, ~8.3 ms)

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
static constexpr float LIGHT_BRAKE_ON_G  = 0.13f; // commanded slow-down that lights the brake (lift 0.10 and governor stay dark)
static constexpr float LIGHT_BRAKE_OFF_G  = 0.11f; // hysteresis: off below this; must stay above LIFT_DECEL_G (0.10) so lift never holds the light
static_assert(LIGHT_BRAKE_OFF_G > LIFT_DECEL_G && LIGHT_BRAKE_ON_G > LIGHT_BRAKE_OFF_G, "lift must never light the brake");
static const uint32_t LIGHT_BRAKE_HOLD_MS = 300; // stay lit at least this long once lit
static const uint32_t LIGHT_FLASH_HZ   = 4;     // fault while moving
static const uint32_t LIGHT_PULSE_MS   = 1000;  // stopped and disarmed after a fault
