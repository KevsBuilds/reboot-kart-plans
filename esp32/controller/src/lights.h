#pragma once
#include <stdint.h>

// Brake / tail / reverse lights on the J13 WS2812B strip (docs/lights.md). Display only: it reports
// what the controller already decided and never changes a command.
struct LightsIn {
  bool fault;        // hard fault active (e-stop, sensor, link lost, ...) or battery stop
  bool moving;       // wheels turning or a non-zero command
  bool armed;
  bool pedalBrake;   // brake input above BRAKE_OVERRIDE_THRESH
  float slowG;       // commanded slow-down in g, 0 when not slowing (lift = 0.10 -> no light)
  bool reverse;      // dirSign < 0
};

void lightsInit();
void lightsUpdate(uint32_t now, const LightsIn &in);  // call every loop(); draws at ~50 Hz
char lightsState();                                   // 'T' tail, 'B' brake, 'F' flash, 'P' pulse
