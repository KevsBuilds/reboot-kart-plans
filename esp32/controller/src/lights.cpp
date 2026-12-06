#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "lights.h"

static Adafruit_NeoPixel strip(NUM_LEDS, PIN_LED_DATA, NEO_GRB + NEO_KHZ800);
static char state = 'T';
static bool brakeOn = false, faultLatched = false;
static uint32_t brakeSinceMs = 0, lastDrawMs = 0;

void lightsInit() {
  strip.begin();  // RMT driver (Adafruit_NeoPixel >= 1.11 on ESP32), no interrupt lockout
  strip.clear();
  strip.show();
}

char lightsState() { return state; }

void lightsUpdate(uint32_t now, const LightsIn &in) {
  if (now - lastDrawMs < LIGHTS_PERIOD_MS) return;
  lastDrawMs = now;

  // Brake light: on at >= LIGHT_BRAKE_ON_G (or pedal), off below LIGHT_BRAKE_OFF_G, held >= LIGHT_BRAKE_HOLD_MS.
  bool want = in.pedalBrake || in.slowG >= LIGHT_BRAKE_ON_G;
  bool keep = in.pedalBrake || in.slowG >= LIGHT_BRAKE_OFF_G;
  if (!brakeOn && want) {
    brakeOn = true;
    brakeSinceMs = now;
  } else if (brakeOn && !want && !keep && now - brakeSinceMs >= LIGHT_BRAKE_HOLD_MS) {
    brakeOn = false;
  }

  if (in.fault) faultLatched = true;
  else if (in.armed) faultLatched = false;

  uint8_t red = TAIL_BRIGHT;
  if (in.fault && in.moving) {
    state = 'F';
    red = ((now / (500 / LIGHT_FLASH_HZ)) % 2 == 0) ? BRAKE_BRIGHT : 0;  // half period in ms
  } else if (in.fault || (faultLatched && !in.armed)) {
    state = 'P';
    float ph = (now % LIGHT_PULSE_MS) / (float)LIGHT_PULSE_MS;  // triangle 0..1..0
    float tri = ph < 0.5f ? ph * 2.0f : (1.0f - ph) * 2.0f;
    red = (uint8_t)(TAIL_BRIGHT + tri * (BRAKE_BRIGHT - TAIL_BRIGHT));
  } else if (brakeOn) {
    state = 'B';
    red = BRAKE_BRIGHT;
  } else {
    state = 'T';
  }

  bool rev = in.reverse && (in.moving || in.armed);
  uint16_t mid = NUM_LEDS / 2;
  for (uint16_t i = 0; i < NUM_LEDS; i++) {
    bool isRev = rev && i >= mid - REVERSE_LEDS / 2 && i < mid - REVERSE_LEDS / 2 + REVERSE_LEDS;
    strip.setPixelColor(i, isRev ? strip.Color(REVERSE_BRIGHT, REVERSE_BRIGHT, REVERSE_BRIGHT)
                                 : strip.Color(red, 0, 0));
  }
  strip.show();
}
