# Braking (Dec 2, 2026; limits approved Dec 7)

Numbers below are design estimates from a host simulation, not measurements. **All limits are in `esp32/controller/src/limits.h`** (one header, units in the names); geometry and calibration in `params.h`; the logic in `control.cpp`. Host tests + sim: `make -C esp32/controller/host` (compile only, no hardware).

**Status (Dec 7):** battery current sensor added (INA228 + 50 A shunt, see `pcb/ELEC-control-board/SPEC.md`); no braking constants change. **Regen current cap: none for now.** The INA228 measures peak regen current first; cap only if Bioenno's limit (call pending) is lower than the measured peak.

## Approved limits (Dec 7)
Approved by Kevin Dec 7, 2026. Code: `esp32/controller/src/limits.h`. Proposed values marked **(proposed)** are Claude's picks inside the brief; check them.

| Constant (limits.h) | Old (Dec 2) | New | Notes |
|---|---|---|---|
| `BRAKE_PEDAL_MAX_G` | 0.30 (`BRAKE_MAX_G`) | **0.18**, approved Dec 7 | proportional pedal |
| `BRAKE_PEDAL_MIN_G` | 0.08 (`BRAKE_MIN_G`) | 0.08 (unchanged) | just past the 5 % threshold; below lift-off 0.10 (old quirk, kept) |
| `FAULT_DECEL_G` | 0.30 | **0.18**, approved Dec 7 | every hard fault + kill switch / e-stop; always ramped |
| `LIFT_DECEL_G` | 0.10 | 0.10, approved Dec 7 | throttle lift, overspeed governor |
| `LOWBATT_STOP_DECEL_G` | 0.10 (used lift) | 0.10, approved Dec 7 | battery stop |
| `REBOOT_STOP_DECEL_G` | none | **0.10**, approved Dec 7 | ESP32 rebooted while rolling |
| `BRAKE_CAP_G` | none | **0.18**, approved Dec 7 | runtime cap; brake axis of the ellipse |
| `BRAKE_CAP_CEILING_G` | none | **0.30** static_assert, approved Dec 7 | also caps braking current if a wheel runs ahead of the profile |
| `TURN_CAP_G` | 0.40 (`LAT_G_MAX`) / 0.35 (`COMBINED_G_MAX`) | **0.14**, approved Dec 7 | kappa_max = 0.14 g / max(v, 1 m/s)^2 |
| `TURN_CAP_CEILING_G` | none | **0.18** static_assert, approved Dec 7 | |
| `ACCEL_BEGINNER_G` / `NORMAL` / `SPORT` | `RAMP_UP` 15 units/50 ms (~0.17 g at 41.4 V) | **0.15 / 0.15 / 0.20**, approved Dec 7 | |
| `JERK_G_PER_S` | none | **0.5**, approved Dec 7 | accel and decel commands; drive torque drops at once when a slow-down starts |
| `KAPPA_SLEW_PER_M_PER_S` | `STEER_LIMIT_TAU_S` 0.25 / `STEER_FAULT_SLEW_S` 0.3 | **0.9 (proposed)** | lock-to-lock 0.967 1/m -> 1.07 s (>= 1.0 s at walking pace) |
| `CURV_V_FLOOR_MPS` | `V2_FLOOR` 0.25 (m/s)^2 = 0.5 m/s | **1.0**, approved Dec 7 | |
| `VIRTUAL_LOCK_DEG` | 30 | 30 (kept) | |
| `VBAT_REGEN_SOFT_V` / `HARD_V` / `REGEN_SOFT_FLOOR` | 42.0 / 44.5 / 0.5 | **removed**, approved Dec 7 | no braking softening |
| `VBAT_SPORT_LOCK_V` | 42.0 (shared soft-V) | 42.0 (kept) | sport locked out above |
| `VBAT_ARM_MAX_V` | none | **40.8**, approved Dec 7 | 1 s resting average, wheels stopped, before every arm -> "PACK TOO FULL" |
| `VBAT_WARN_V` / `LIMP_V` / `STOP_V` | 37.2 / 36.0 / 34.8, instant | same, **debounced 1.5 s** (set and clear), approved Dec 7 | |
| `VBAT_PEAK_FLAG_V` | 46.0 (`VBAT_OV_FLAG_V`) | **43.5**, approved Dec 7 | dump circuit on point |
| `YAW_MISMATCH_RAD_S` / `FRAC` / `MS` | none | **0.35 rad/s + 50 % of target, > 0.25 s, above 1 m/s (proposed)** | conservative start; tighten after Jan 10 logs |
| `WHEEL_MISMATCH_MPS` / `FRAC` / `MS` | none | **max(1.0 m/s, 30 % of v), > 0.3 s, above 1 m/s (proposed)** | vs the commanded left/right split |
| `LINK_TIMEOUT_MS` | 300, hard fault, throttle re-arm | 300, **motor-board fault**: Disable to both boards, manual reset | |
| `AS5600_AGC_FAULT_MS` | none | **60**, approved Dec 7 | MD=0 / ML / MH fault at once |
| `MANUAL_RESET_HOLD_MS` | none | **3000**, approved Dec 7 | after a watchdog/panic reboot or a motor-board fault |
| `GYRO_STILL_MS` | 2000 (`GYRO_CAL_MS`) | 2000 | bias only with both wheels at 0 the whole window |
| MPU6050 `DLPF_CFG` | 4 (~20 Hz) | **3 (~44 Hz)**, approved Dec 7 | config.h `MPU_DLPF_CFG` |
| `HX711_EXPECT_MS` | none | 20 (warn) | 80 Hz RATE mod assumed; timeout stays 100 ms |
| Board bus timeout | 200 ms | 200 ms (no change) | rekart-firmware |

### What changed in the code (Dec 7)
- **Speed profile.** Every command is a jerk-limited speed profile (m/s) converted to bus units at the master's voltage. A slow-down starts from the measured wheel speed and drops drive torque at once; braking holds the command `lead` below the **profile** (not the measured wheel), so a wrong lead or a lighter/heavier rider changes the lag, not the long-run decel rate. Braking current is capped at the 0.30 g ceiling's lead if a wheel runs ahead of the profile, and the command never goes above the profile while braking.
- **Brake overrides throttle in one place:** `throttleTargetMps()` is the only source of a non-zero speed target and returns 0 when brake > 5 % (unit-tested).
- **Friction ellipse:** lateral cap = 0.14 x sqrt(1 - (decel/0.18)^2) whenever the profile is slowing down; braking wins, curvature drops at the slew limit. A hard-fault stop slews curvature to straight.
- **Yaw hold while braking** may only raise one side's command (less braking on the side the kart pulls toward), at most that side's whole lead.
- **Faults.** Gyro yaw mismatch -> hard fault. AS5600 STATUS (MD/ML/MH) and AGC every 10 ms. Motor-board fault (one board silent > 300 ms, or left/right mismatch) -> `wState` Disable (bit 64) to **both** boards = the boards' own soft brake, the same thing a board does on a bus timeout, so both sides behave alike even if one no longer hears the ESP32; latched until the 3 s mode-button hold.
- **ESP32 reboot.** Disable frames until both boards answer (a board only replies to a frame); if > 0.5 mph, a 0.10 g stop in the direction both replies agree on (if they disagree: boards stay disabled, manual reset); stays stopped until speed 0 and throttle 0. `esp_reset_reason()` logged every boot; watchdog/panic -> manual reset. `enableLoopWDT()` added (5 s).
- **Re-arm** after any other fault: stopped (profile 0, both wheels < 0.1 km/h) + throttle released + fresh resting-voltage check. Arming at boot now waits ~11 s (10 s for the board's voltage reading + 1 s average).
- **I2C:** any error -> bus recovery (9 SCL clocks, STOP, re-init), counted as `i2cErr=` in the log; not a fault by itself.

## Sim (Dec 7, approved limits)
Host build of the real controller code + kart model (`esp32/controller/host/sim.cpp`): mu, load transfer (rear 65 % static, h/L 12.4/48), rear-only braking, casters with no lateral or braking force, rear friction circles, yaw balance, motor/board model, 50 ms bus timing. Kart 121 lb, 40.0 V. Full 72-row table: [`esp32/controller/host/sim-results-dec7.md`](../esp32/controller/host/sim-results-dec7.md). Summary (stop ft; identical within 0.1 ft across mu 0.35-0.55 because no case locks):

| From | 120 lb rider: brake / kill / fault mid-turn | 200 lb rider | Flag |
|---|---|---|---|
| 4 mph | 4.6 / 4.6 / 4.8 ft | 5.4 / 5.4 / 5.6 ft | 120 lb at mu 0.35: rear tires at 100 % (sliding, no lock) |
| 7 mph | 11.3 / 11.3 / 11.4 ft | 12.7 / 12.7 / 12.8 ft | |
| 8 mph | 14.3 / 14.3 / 14.4 ft | 15.9 / 15.9 / 16.0 ft | **all > 10 ft** |
| 10 mph | 21.5 / 21.5 / 20.9 ft | 23.5 / 23.5 / 22.9 ft | **all > 15 ft** |

- **No wheel lock in any case.** Peak decel 0.18-0.19 g (200 lb) and **0.20-0.215 g (120 lb)**: the lead is sized for 320 lb, so a light rider brakes ~15 % above the 0.18 g cap until the profile catches up. Grip used peaks at 97-100 % at mu 0.35 (120 lb), 86-93 % (200 lb), 55-86 % at mu 0.45-0.55. Fix: calibrate `BRAKE_LEAD_PER_G` Feb 7, or add measured-decel trim later.
- **Fault mid-turn** (started from a balanced steady turn at 0.14 g): curvature slews to straight while braking; rear-axle side slide 0.02-0.05 ft, path ends 1.1-1.8 ft to the inside of the start tangent. No lock.
- **Stop distances miss 10 ft / 15 ft by physics, not tuning:** v^2 / 2a at 0.18 g is already 11.9 ft from 8 mph and 18.6 ft from 10 mph, before the jerk ramp (~0.36 s), 50-75 ms bus delay and the 64 ms board filter. Meeting them needs the scrub pads (+~0.13 g, not modeled) or revised targets.
- **Yaw balance at the turn cap:** all lateral force is on the rear, 17 in behind the CG, so a steady 0.14 g turn needs 0.32 m g of differential thrust. Inner rear tire: **101 % of grip at mu 0.35**, 79 % at 0.45, 64 % at 0.55. The turn cap has no margin on a 0.35 surface.
- **Steady-turn tracking:** with voltage-mode PWM boards (~133 N per m/s of speed error per wheel) the open-loop mix plus the 10 % yaw-hold clamp holds only **38 % (4 mph) down to 13 % (10 mph)** of the commanded lateral g; the yaw-mismatch fault (conservative band) does not trip on this. Steering will feel weak at speed until `YAW_KP` / `YAW_CORR_MAX` are tuned (Jan 10 / Feb 7) or the boards run speed mode.
- Low speed: below ~1 m/s the braking command reaches 0 (shorted-winding braking), so the last ~0.5 ft is a slow exponential tail; "time" in the full table includes it.

## Speed cap: 10 mph (Dec 2 evening)
Sport is **10 mph, hard cap 10** (was 12). Loaded top speed is only ~11 mph anyway (12 only on a fresh charge, when sport is locked above 42 V). Dec 2 host sim at the old 0.30 g limits (**superseded by the Dec 7 sim above**):

| From 10 mph | Regen only | With scrub pads |
|---|---|---|
| 320 lb kart + rider | ~15 ft | ~12 ft |
| 360 lb (heaviest rider) | ~15 ft | ~11 ft |

From 12 mph the heaviest rider missed 15 ft even with the pads. 12 mph = possible later unlock only.
**Sport rules:** outdoors only, and only after the scrub pads pass, the Feb 7 tests pass, the caster speed ladder shows no wobble up to 10 mph, and stops from 10 mph are <= 15 ft with the heaviest rider. Gym and Showcase: 7 mph max.

## Why it works this way
The Gyroor boards have no current limit and only a ~64 ms input filter. Setting the command to 0 instantly would dump ~77 A per motor and lock the rear wheels (front casters, so the kart would spin). So the ESP32 never jumps to 0: every slow-down is a ramp, and that ramp is the braking-torque limit.

## How it works
- **Regen from the boards.** All electronic braking is regen (block commutation); near 0 speed it becomes shorted-winding braking.
- **Ramp set in g.** `stepForDecel()` turns a deceleration (g) into a command step per 50 ms using the master's voltage (1000 units ~ V x 0.307 mph). 0.30 g at 41.4 V is about 26 units per step.
- **Proportional pedal.** Brake input above 5 % overrides throttle: 0.08 g at the threshold up to **0.18 g** (Dec 7; was 0.30) at full load-cell (or Hall trigger) travel. Jerk-limited at 0.5 g/s.
- **Lift-off** (throttle released or reduced, overspeed governor): 0.10 g. Low-battery stop and reboot-while-rolling stop: 0.10 g.
- **Faults** (kill switch / e-stop, end-of-travel switch, throttle/brake fault, AS5600, gyro yaw mismatch): ramped stop at **0.18 g** (Dec 7; was 0.30), never an instant 0. Re-arm: stopped + throttle released. Motor-board fault: Disable to both boards, manual reset.
- **Feedforward.** While slowing, the command is held `lead` below the speed profile (Dec 7: profile, not measured wheel), so braking current builds now. The profile starts from the measured wheel speed.
- **~~Softening above 42 V~~ removed Dec 7.** Instead arming is blocked above 40.8 V resting ("PACK TOO FULL"). Sport mode is locked out above 42 V (cap 7). Peak voltage is logged as `pk=`, flagged above 43.5 V (was 46).
- **Scrub pads.** The last part of the pedal travel pulls a cable to mechanical tire pads, about +0.13 g, spring-limited so they can't lock the wheels. With 0.18 g electronic, 0.31 g total; the Dec 7 sim does not model the pads.
- **No power = no electronic braking.** Board bus timeout is 200 ms (was 500; 4 missed 50 ms frames), then a soft brake (tau ~1 s); if the ESP32 dies the boards start braking ~0.3 s sooner than before (~3-4 ft less at 10 mph, estimate). The scrub pads are the only brake with no power.

## Constants (Dec 2, superseded by the Dec 7 table above)
| Constant | Value | Notes |
|---|---|---|
| `LIFT_DECEL_G` | 0.10 | lift-off, governor, low battery |
| `BRAKE_MIN_G` / `BRAKE_MAX_G` | 0.08 / 0.30 | pedal range |
| `FAULT_DECEL_G` | 0.30 | all hard faults |
| `VBAT_REGEN_SOFT_V` / `HARD_V` | 42.0 / 44.5 | softening window |
| `REGEN_SOFT_FLOOR` | 0.5 | minimum fraction of requested braking |
| `VBAT_OV_FLAG_V` | 46.0 | log flag |
| `VBAT_DEFAULT_V` | 41.4 | used for the first 10 s / bad reading |
| `MPH_PER_VOLT` | 0.307 | estimate (Kv ~16 rpm/V); check wheels-up Dec 13 |
| `BRAKE_LEAD_PER_G` | 950 | estimate; calibrate Feb 7 |

Tuning: if the kart brakes softer than the pedal asks, raise `BRAKE_LEAD_PER_G`; if harder, lower it. Calibrated value = 950 x requested g / measured g. Stopping feels too grabby or too slow overall: change `BRAKE_MAX_G`, not the lead.

## Test plan
| Date | Test | Pass |
|---|---|---|
| Dec 13 | Wheels-up e-stop ramp: check the command ramps (no jump to 0), `MPH_PER_VOLT`, board behavior | ramp smooth, no board fault |
| Jan 10 | Stops from 4 and 7 mph (pedal, e-stop, lift-off); log battery current on every stop | straight, no skid |
| Feb 7 | 20 runs at 8 mph, full pedal | <= 10 ft each; calibrate `BRAKE_LEAD_PER_G` |
| Before sport | Stop from 10 mph with pads, heaviest rider | <= 15 ft, no skid |

## Predicted vs measured (Dec 7)
Keep the first prediction and any updated one side by side; fill in "Measured" at the test date.

| Quantity | Prediction (source) | Measured at |
|---|---|---|
| Stop from 7 mph, full brake | sim re-run with Fusion mass/CG | Jan 10 |
| Stop from 8 mph, full brake | sim (<= 10 ft target); Dec 7 sim, motors only: 14.3 ft (120 lb) / 15.9 ft (200 lb) | Feb 7 |
| Stop from 10 mph, motors only / + pads, heaviest rider | 15.5 / 11.7 ft at 320 lb (Dec 2 sim, 0.30 g); Dec 7 sim motors only 23.5 ft (200 lb) | before sport |
| Peak decel, lightest rider | ~0.42 g, no lock (Dec 2 sim); Dec 7 sim 0.215 g, no lock | Jan 10 |
| Steady-turn lateral g held at full lock | Dec 7 sim: 38 % (4 mph) to 13 % (10 mph) of 0.14 g | Jan 10 |
| Peak regen current, full brake from 8 mph | ~20-30 A (estimate) | Feb 7 (INA228) |
| Peak pack voltage during a hard stop | < 46 V (flag) | Feb 7 |
| Mass, CG, rear weight share | Fusion KART-MASTER, ~65 % rear | Jan 10 scales |
| No-load speed at 30 V / 41.4 V | ~9.2 / ~12.7 mph | Dec 13 / pack bench |
| Energy use per mode | Wh/mi estimate before the runs | spring break (INA228) |
| Braking energy recovered | % of kinetic energy per stop (estimate) | spring break |
| Range on one pack | Wh/mi x usable Wh | spring break (extrapolated) |
