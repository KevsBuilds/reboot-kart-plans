# Brake, tail and reverse lights (Dec 2, 2026)

Teacher requirement, approved in the project chat Dec 2. The lights only **report** what the controller already decided; they never change a command or a safety limit. Code: `esp32/controller/src/lights.cpp`; constants in `config.h` ("Lights").

## Hardware
- **Strip:** WS2812B (5 V), 24 LEDs across the back (`NUM_LEDS`); the 2 center LEDs (`REVERSE_LEDS`) are the reverse lights.
- **Data:** GPIO2 -> R19 470 ohm -> J13 -> strip DIN. Driver: Adafruit NeoPixel 1.12.3 (pinned in `platformio.ini`), which uses the ESP32 RMT peripheral and does not disable interrupts.
- **Power:** its own 5 V buck, **never** the control board's +5V. **1 A time-delay DC fuse, rated >= 60 V, on the battery side** of the buck. Common ground between the buck, strip and control board (J13 GND).
- **Level shift:** if the data run is over ~1 m, add a 74AHCT125 at the board end (3.3 V data into a 5 V strip gets marginal on long wires).
- **Current:** red at 255 is ~20 mA per LED, so 24 LEDs ~0.5 A; 2 white at 200 ~0.1 A. Worst case ~0.6 A, under the 1.5 A buck. Brightness constants (`TAIL_BRIGHT`, `BRAKE_BRIGHT`, `REVERSE_BRIGHT`) are the cap.
- **GPIO2 is a strapping pin.** If USB flashing fails with J13 plugged in, unplug J13, flash, plug it back in.
- **Timing:** `show()` for 24 LEDs is ~0.75 ms (24 x 24 bits x 1.25 us + latch) by calculation, **not measured**; it runs at most every 20 ms (~50 Hz) and is small against the 25 ms bus frame. Measure on the Dec 13 bench.

## Behavior (top row wins)
| Priority | State | Condition | Light | Log `lt=` |
|---|---|---|---|---|
| 1 | Fault, moving | any hard fault (e-stop, end-of-travel, sensor, link lost, battery stop) while wheels turn or a command is non-zero | red flash 4 Hz | `F` |
| 2 | Fault, stopped | fault active and stopped, or disarmed after a fault until re-armed | red pulse ~1 Hz | `P` |
| 3 | Brake | pedal above `BRAKE_OVERRIDE_THRESH`, or commanded slow-down >= 0.13 g; off below 0.11 g (and pedal released); lit >= 0.3 s | red 100 % | `B` |
| 4 | Tail | powered | red ~20 % | `T` |
| + | Reverse | direction switch = reverse and (moving or armed) | center 2 LEDs white, on top of any state | n/a |

Wireless kill switch: not built yet; when it is, it joins the fault row.

## Why 0.13 g on / 0.11 g off
Regen braking has no brake-pedal switch, so the light follows the deceleration the controller commands, like the rule for cars with regen (light on at about 0.13 g). Throttle lift (`LIFT_DECEL_G` 0.10 g) and the overspeed governor (0.10 g) sit just below the 0.11 g off threshold, so they stay dark and, after braking, never hold the light on (Dec 5: off was 0.07 g, which kept it lit through the whole lift-off slowdown). The pedal always lights it. The 0.3 s hold stops flicker when the command wobbles around the threshold.

## Bench test (Dec 13, wheels up)
1. Power on: tail (20 % red) on.
2. Brake pedal: full red; release: back to tail after >= 0.3 s.
3. Throttle lift from a spin: stays tail (no brake light).
4. E-stop while spinning: 4 Hz flash, then ~1 Hz pulse once stopped; stays pulsing until the throttle is released and it re-arms.
5. Direction switch to reverse: 2 white LEDs in the middle.
6. Check the serial `lt=` letter matches, and measure `show()` time (toggle a spare pin or `micros()`).
