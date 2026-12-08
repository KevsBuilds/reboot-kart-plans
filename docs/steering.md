# Steering (Dec 2, 2026)

> **Dec 7 (approved): the limits below are superseded.** Turn cap 0.14 g (was 0.40 g lateral / 0.35 g friction circle), kappa_max = 0.14 g / max(v, 1.0 m/s)^2 with the 30 deg lock kept, curvature slew 0.9 1/m/s (lock-to-lock >= 1.07 s), braking + turning as a friction ellipse (braking wins), fault stops slew the curvature to straight, yaw hold may only reduce braking while braking, AS5600 STATUS/AGC checks, gyro yaw-mismatch fault, MPU6050 DLPF 3 (~44 Hz). All values in `esp32/controller/src/limits.h`; table and sim in [braking.md](braking.md#approved-limits-dec-7). The steering logic is now in `control.cpp` (`mixWheels()` is gone). Sim finding: on the voltage-mode boards the open-loop mix holds only 13-38 % of the commanded lateral g in a steady turn; see braking.md.

Decided Dec 2 in the project chat. Geometry and grip numbers are estimates until the Dec 13 bench and the Feb 7 runs. Constants are in `esp32/controller/src/config.h`; the code is `esp32/controller/src/steering.cpp` (sensors) and `mixWheels()` in `main.cpp`.

## Decision
- **Front: two 5 in swivel casters** (McMaster 23355T52). The kart steers by the **rear wheel speed difference** (drive-by-wire), like a rear-wheel-drive power wheelchair. That layout is stable, but casters can shimmy above ~7 mph, so the speed ladder below sets the sport cap.
- **Skipped:** fixed front wheels (would scrub or fight the rear differential), pivot turns (unsafe with a rider, and hard on the hub motors), mechanical steering (more parts and CAD before the Dec 20 freeze). Mechanical steering stays the upgrade path.
- **Known limit: no steering without power.** If the ESP32 or either motor board dies, the kart can't steer, and with no power the scrub pads are the only brake. A lost steering *sensor* is handled (ramped stop, below); a lost controller is not.

## How it works
1. **Wheel angle.** AS5600 on the steering column (I2C 0x36, GPIO21/22, 100 kHz) read every 10 ms: STATUS (MD bit) + RAW ANGLE. Angle = raw - `STEER_CENTER_RAW`, wrapped to +-180 deg, times `STEER_DIR`, clamped to +-90 deg (the column's hard stops).
2. **Curvature.** The wheel angle is scaled onto a virtual car front wheel: delta = wheelDeg / 90 x 30 deg, kappa = tan(delta) / wheelbase.
3. **Grip limit at the measured speed** (v = mean of both wheels' bus-reply speed, m/s):
   - lateral limit a_lat = `LAT_G_MAX` (0.40 g); only when braking with the pedal or in a hard fault a_lat = sqrt(max(0, 0.35^2 - decel^2)) (friction circle, `COMBINED_G_MAX`). Throttle lift and the overspeed governor (0.10 g) keep 0.40 g, so the limit doesn't flip every time the target dips below the current command;
   - **slew:** the limit used rises at once but falls with tau ~0.25 s (`STEER_LIMIT_TAU_S`; each 50 ms cycle kMaxUsed += (kMax - kMaxUsed) x 0.2). Braking mid-turn opens the turn over ~0.5 s instead of in one step;
   - |kappa| <= a_lat x 9.81 / max(v^2, 0.25). The 0.25 floor keeps the limit finite near 0;
   - |kappa| <= tan(30 deg) / wheelbase (geometric lock).
4. **Mix.** left = speedNow x (1 - kappa x track / 2), right = speedNow x (1 + kappa x track / 2). Ramps, braking and feedforward all act on `speedNow` first; the mix is applied after. speedNow = 0 gives 0 on both wheels (no pivot turns). Reverse uses the same formula (car-like reverse). If either side would pass +-1000, both are scaled by the same factor. All results are clamped to +-1000 before the int16 cast. The right wheel is still sent inverted.
5. **Gyro yaw hold (optional).** MPU6050 (0x68, same bus, +-250 deg/s, DLPF ~20 Hz) reads yaw rate. Target yaw = v x kappa (v signed with the direction of travel). Correction = `YAW_KP` x (target - measured) x track / 2, converted to command units with the same mph-per-unit as `stepForDecel()`, clamped to +-10 % of |speedNow|, added to the right wheel and taken from the left. Only above 0.5 m/s, and never during a hard-fault stop.
   - **Bias:** averaged over 2 s while both wheels read 0 (first time after boot, or after the gyro came back); after that it is refreshed only when stopped and disarmed. The window restarts if the reading spreads more than 2 deg/s (kart bumped).
   - **Missing or bad read = open-loop mix, not a fault.** Logged on the serial port. 5 bad reads in a row -> treated as missing and re-initialised once a second (bias kept).
6. **Steering fault = hard fault.** No magnet (MD = 0, immediate), or no good AS5600 read for > 100 ms (I2C errors), or never read since boot -> disarm and ramped stop at `FAULT_DECEL_G` (0.30 g), with kappa ramped from its last value (the last good angle on a steering-sensor fault) to 0 over ~0.3 s (`STEER_FAULT_SLEW_S`), on every hard fault. Gyro hold stays off during the stop. The kart can't arm until the AS5600 reads.

### Sign convention
+kappa = right wheel faster = **turns left** going forward. `STEER_DIR` flips the sensor so that turning the steering wheel left gives +kappa; `GYRO_SIGN` flips the gyro so that a counter-clockwise turn (seen from above) reads +. Both are set on the bench (below). In reverse, +kappa makes the kart's yaw go clockwise, like a car backing up with the wheel turned left.

### What the limits give (estimates)
| Speed | Max curvature from | Tightest radius | Wheel split at full lock |
|---|---|---|---|
| 0-6.4 mph | 30 deg virtual lock | 2.07 m (6.8 ft) | +-18 % |
| 7 mph | 0.40 g | 2.5 m (8.2 ft) | +-15 % |
| 10 mph (old sport cap; ceiling since Dec 7c) | 0.40 g | 5.1 m (17 ft) | +-7 % |
| 10 mph, full brake (0.30 g) | 0.18 g left in the friction circle | 11.3 m (37 ft) | +-3 % |

Braking hard in a turn widens the turn (the grip goes to braking). Since Dec 2 evening the limit slews (tau ~0.25 s) instead of stepping; check how it feels on the Feb 7 runs.

## Constants
| Constant | Value | Notes |
|---|---|---|
| `WHEELBASE_M` | 1.194 (47 in) | rear axle to caster pivots, **estimate** from CAD |
| `TRACK_M` | 0.744 (29.3 in) | rear wheel centers, **estimate** |
| `WHEEL_LOCK_DEG` | 90 | column hard stops |
| `VIRTUAL_LOCK_DEG` | 30 | full lock = 30 deg car wheel |
| `LAT_G_MAX` | 0.40 | **estimate** |
| `COMBINED_G_MAX` | 0.35 | friction circle, pedal braking / hard fault only, **estimate** |
| `STEER_LIMIT_TAU_S` | 0.25 s | kappa limit fall time constant (rises at once) |
| `STEER_FAULT_SLEW_S` | 0.3 s | hard fault: kappa to 0 in this time |
| `V2_FLOOR` | 0.25 (m/s)^2 | low-speed floor in the kappa limit |
| `YAW_KP` | 0.5 | tune at 4 and 7 mph before Feb 7 |
| `YAW_CORR_MAX` | 0.10 | fraction of the speedNow magnitude |
| `YAW_MIN_SPEED_MS` | 0.5 | gyro hold off below this |
| `STEER_CENTER_RAW` | 2048 | **placeholder**, calibrate Dec 13 |
| `STEER_DIR`, `GYRO_SIGN` | +1 | flip on the bench if wrong |
| `STEER_TIMEOUT_MS` | 100 | AS5600 fault timeout |

## Serial log
Each 200 ms line ends with `st=<wheel deg> k=<kappa 1/m> yaw=<target>/<measured rad/s> gyro=<0/1> stF=<steering fault> L<cmd> R<cmd>` (commands before the right-wheel inversion).

## Bench steps (Dec 13, wheels up)
1. **Center.** Steering wheel straight, power on, read the raw angle (temporary print of the raw value, or `st=` with `STEER_CENTER_RAW` 2048 and back-calculate: raw = 2048 + st x 4096 / 360). Put it in `STEER_CENTER_RAW`, rebuild, confirm `st=0` straight and about +-90 at the stops.
2. **Steering sign.** Turn the wheel left: `st=` must go positive. If not, set `STEER_DIR = -1.0f`.
3. **Mix sign, wheels up.** Low mode, small throttle, wheel left: the log must show R > L and the right wheel must physically spin faster forward. Repeat in reverse. If the kart would turn the wrong way, fix `STEER_DIR` (sensor) or `invertRight` (motor), not the formula.
4. **Steering fault.** Unplug J9 (or pull the magnet) while driving wheels-up: ramped stop, `stF=1`, won't re-arm until it reads again and the throttle is released.
5. **Gyro sign.** Wheels on the floor, disarmed: wait 2 s for `gyro: bias ...` in the log, then turn the kart by hand counter-clockwise (seen from above): measured yaw must go positive. If not, `GYRO_SIGN = -1.0f`.
6. **Gyro optional.** Unplug the MPU6050: the log says open-loop, `gyro=0`, the kart keeps driving.

## Caster speed ladder (outdoors, before setting the sport cap)
Run 4 -> 7 -> 8 -> 10 mph on a straight, smooth path, filming the casters from the side at each step (temporarily set mode 2's cap one step at a time). If they wobble below 10 mph, cap sport just under the speed where the wobble starts. Stop the ladder at the first wobble. (12 mph was the old cap; it is a possible later unlock only.)

## To calibrate
- `STEER_CENTER_RAW`, `STEER_DIR`, `GYRO_SIGN`: Dec 13 bench.
- `YAW_KP` and straight-line drift at 4 and 7 mph: before Feb 7.
- `WHEELBASE_M`, `TRACK_M`: measure the built frame.
