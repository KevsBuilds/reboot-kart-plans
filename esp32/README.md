# ESP32 code

Coming soon:
- `controller/`: reads the KY-035 (49E linear Hall) magnetic foot throttle pedal (J7 / GPIO32, 3.3 V, 1.35–2.60 V fault window) and foot brake input (J8, selected at build time via `BRAKE_INPUT`: `LOADCELL` for HX711 or `HALL` for Hall foot brake pedal; no grip controls), applies safety rules (e-stop, fault windows, brake-overrides-throttle, speed modes), and sends left/right wheel commands over UART → VESC 1 → CAN → VESC 2.
  - Build (compile only): `cd esp32/controller && pio run -e loadcell -e hall`
- `killswitch/`: the wireless remote. Sends a heartbeat every 50 ms over ESP-NOW; the kart stops after 200 ms of silence.

Bench testing currently uses laptop keyboard commands through the ESP32.
