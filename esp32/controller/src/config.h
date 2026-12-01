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

// ---- Speed modes (Nov 30, 2026: hard cap 12 mph everywhere) ----
static const float SPEED_MODES_MPH[] = { 4.0f, 7.0f, 12.0f };
static const uint8_t NUM_SPEED_MODES = 3;
static const float SPEED_CAP_MPH     = 12.0f;  // gym max 7.0f; sport outdoors only

// ---- Hoverboard bus ----
static const uint8_t ID_LEFT         = 0;      // Gyroor master
static const uint8_t ID_RIGHT        = 1;      // Gyroor slave
static const uint32_t FRAME_MS       = 25;     // alternate wheels -> 50 ms per board
static const uint32_t LINK_TIMEOUT_MS = 300;   // no reply -> stop
static const int16_t BUS_MAX_SPEED   = 1000;   // Gen2.x full scale
// Bus units -> mph is NOT calibrated yet: throttle maps mode/cap onto BUS_MAX_SPEED, and the
// overspeed governor (wheel km/h from the bus replies) is what actually holds each mode's cap.
static const float KMH_PER_MPH       = 1.609344f;
// Ramps copied from esp32/bench-keyboard (Nov 21 bench), applied once per 50 ms cycle.
static const int16_t RAMP_UP         = 15;     // ~300 units/s
static const int16_t RAMP_DOWN       = 30;     // ~600 units/s (braking, overspeed)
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
