# Braking (Dec 2, 2026; limits approved Dec 7; updated Dec 10)

Numbers below are design estimates from a host simulation, not measurements. **All limits are in `esp32/controller/src/limits.h`** (one header, units in the names); geometry and calibration in `params.h`; the logic in `control.cpp`. Host tests + sim: `make -C esp32/controller/host` (compile only, no hardware).

**Status (Dec 10, 2026 — late changes):** primary controllers switched to **2x Flipsky 75100 VESC** (dump circuit dropped). **⚠️ Battery Current Max Regen: −5 A per VESC** (10 A pack = Bioenno's only stated charge current; was −8 A; no cutout testing). **⚠️ Motor Current Max Brake: −25 A** (~0.22 g, under ~0.24 g gym lock point; raise to −35 A only after grip test); Battery drive +14 A/VESC (28 A < 30 A fuse), Motor drive +35 A. **⚠️ Max ERPM: 5,900** (~7.5 mph; was 6,600); Sensorless ERPM 3,500 with Hall interpolation on. **⚠️ Timeout brake current: 18 A** (~0.16 g; was 15 A); if VESC 2's CAN telemetry is lost, ESP32 commands VESC 1 to the same timeout brake. **⚠️ Contactor opens 3.0 s after heartbeat loss** (was 4.5 s; runaway fast-open 0.5 s unchanged). **⚠️ Charging stops at 41.0 V under charge** (~90 %, estimate). **⚠️ ESP32 regen taper: full regen at 41.6 V → 0 A at 42.8 V.** **⚠️ Arming blocked above 40.8 V resting.** **⚠️ Brake feel:** `max(0.10 g lift regen, pedal regen)` (0–5 % none, 5–80 % progressive, 80–100 % hold at cap, end of travel = pads); apply rate 2.5 g/s (accel/lift 0.5 g/s, jerk limit on increases only); pad contact cuts that wheel's regen to 0 at once, then refills to 0.18 g total with the pads ([pad rules](#scrub-pad-rules-dec-28), Dec 28; was a fixed 0.065 g cut); low speed down to ~0.3 mph then VESC handbrake 10 A while pedal > 15 %; 50 Hz mirror-clamp + clipping flag (≤ 90 % commanded at battery limit). Throttle-lift regen (`0.10 g`) counts inside the brake/turn friction ellipse. **Modes: 4 / 7 / 7.5 mph** (sport 7.5 mph; 10 mph tier dropped). **Stop sim (−5 A regen, 0.18 g cap, 0.2 s lag, estimates):** 7 mph 12.2 ft, 7.5 mph 14.6 ft, 8 mph 17.5 ft, 10 mph 33.5 ft.

## Approved limits (Dec 7)
Approved by Kevin Dec 7, 2026. Code: `esp32/controller/src/limits.h`. Proposed values marked **(proposed)** are Claude's picks inside the brief; check them.

| Constant (limits.h) | Old (Dec 2) | New | Notes |
|---|---|---|---|
| `BRAKE_PEDAL_MAX_G` | 0.30 (`BRAKE_MAX_G`) | **0.18**, approved Dec 7 | proportional pedal |
| `LEAD_SCALE_BOOT` | 1.0 (7b) | **0.85**, approved Dec 7 (7c) | decel trim start each boot; trim-up gated by `DECEL_TRIM_SETTLE_MS` 300 (7c fix) |
| `SPEED_MODES_MPH` | 4 / 7 / 10 | **4 / 7 / 7.5**, Dec 10 late | sport 7.5 mph (was 8); 10 mph tier dropped; gym 7 mph, public rides 4 mph |
| `BENCH_REGEN_OFF` | none | **0 (flag)**, approved Dec 7 (7c) | bench env only, 3 mph cap; refused in ride builds |
| `BRAKE_PEDAL_MIN_G` | 0.08 (`BRAKE_MIN_G`) | **0.10**, approved Dec 7 (7b) | a light press is never weaker than lift-off (static_assert) |
| `FAULT_DECEL_G` | 0.30 | **0.18**, approved Dec 7 | every hard fault + kill switch / e-stop; always ramped |
| `LIFT_DECEL_G` | 0.10 | 0.10, approved Dec 7 (Dec 10: counts inside friction ellipse) | throttle lift, overspeed governor |
| `LOWBATT_STOP_DECEL_G` | 0.10 (used lift) | 0.10, approved Dec 7 | battery stop |
| `REBOOT_STOP_DECEL_G` | none | **0.10**, approved Dec 7 | ESP32 rebooted while rolling |
| `BRAKE_CAP_G` | none | **0.18**, approved Dec 7 | runtime cap; brake axis of the ellipse |
| `BRAKE_CAP_CEILING_G` | none | **0.30** static_assert, approved Dec 7 | also caps braking current if a wheel runs ahead of the profile |
| `TURN_CAP_G` | 0.40 (`LAT_G_MAX`) / 0.35 (`COMBINED_G_MAX`) | **0.14**, approved Dec 7 | kappa_max = 0.14 g / max(v, 1 m/s)^2 |
| `TURN_CAP_CEILING_G` | none | **0.18** static_assert, approved Dec 7 | |
| `ACCEL_BEGINNER_G` / `NORMAL` / `SPORT` | `RAMP_UP` 15 units/50 ms (~0.17 g at 41.4 V) | **0.10 (0.08 < 1.5 mph) / 0.15 / 0.20**, Dec 10 late | throttle curve `throttle^1.6` |
| `JERK_BRAKE_G_PER_S` | none | **2.5**, Dec 10 late | brake apply rate (jerk limit on increases only) |
| `JERK_DRIVE_G_PER_S` | none | **0.5**, approved Dec 7 | acceleration, throttle lift, governor, reboot-while-rolling stop; drive torque drops at once when a slow-down starts |
| `KAPPA_SLEW_PER_M_PER_S` | `STEER_LIMIT_TAU_S` 0.25 / `STEER_FAULT_SLEW_S` 0.3 | **0.9 (proposed)** | lock-to-lock 0.967 1/m -> 1.07 s (>= 1.0 s at walking pace) |
| `CURV_V_FLOOR_MPS` | `V2_FLOOR` 0.25 (m/s)^2 = 0.5 m/s | **1.0**, approved Dec 7 | |
| `VIRTUAL_LOCK_DEG` | 30 | 30 (kept) | |
| `VBAT_REGEN_TAPER` | 42.0 / 44.5 / 0.5 | **41.6 V (full) → 42.8 V (0 A)**, Dec 10 | ESP32 regen taper (replaces old softening) |
| `VBAT_SPORT_LOCK_V` | 42.0 (shared soft-V) | 42.0 (kept) | sport locked out above |
| `VBAT_ARM_MAX_V` | none | **40.8 V resting**, Dec 7 / Dec 10 | arming blocked above 40.8 V resting ("PACK TOO FULL"); charge stop 41.0 V under charge |
| `VBAT_WARN_V` / `LIMP_V` / `STOP_V` | 37.2 / 36.0 / 34.8, instant | same, **debounced 1.5 s** (set and clear), approved Dec 7 | |
| `VBAT_PEAK_FLAG_V` | 46.0 (`VBAT_OV_FLAG_V`) | **43.5**, approved Dec 7 | dump circuit on point |
| `YAW_MISMATCH_RAD_S` / `FRAC` / `MS` | none | **0.35 rad/s + 50 % of target, > 0.25 s, above 1 m/s (proposed)** | conservative start; tighten after Jan 10 logs |
| `WHEEL_MISMATCH_MPS` / `FRAC` / `MS` | none | **max(1.0 m/s, 30 % of v), > 0.3 s, above 1 m/s (proposed)** | vs the commanded left/right split |
| `LINK_TIMEOUT_MS` | 300, hard fault, throttle re-arm | 300, **motor-board fault**: Disable to both boards, manual reset | |
| `AS5600_AGC_FAULT_MS` | none | **60**, approved Dec 7 | |
| `AS5600_STATUS_BAD_READS` | 1 (at once) | **2 consecutive reads** (20 ms), approved Dec 7 (7b) | MD=0 / ML / MH |
| `LOOP_WDT_TIMEOUT_MS` | 5000 (IDF default) | **1000**, approved Dec 7 (7b) | `esp_task_wdt_reconfigure`, panic -> reboot -> manual reset |
| `DECEL_TRIM_*` | none | **over 5 % for 100 ms -> lead x down 3.0/s, up 0.05/s, min 0.40; estimate tau 25 ms** (rates proposed), approved Dec 7 (7b) | closed-loop decel trim on the brake lead |
| `YAW_HOLD_KP` / `YAW_HOLD_CLAMP_FRAC` | `YAW_KP` 0.5 / `YAW_CORR_MAX` 0.10 (params.h) | same values, moved to limits.h (7b) | open-loop yaw hold |
| `YAW_CLOSED_LOOP` | none | **false** (flag), approved Dec 7 (7b) | PI yaw-rate mode: KP 1.0, KI 2.0 (proposed), clamp +-30 %, integrator +-1.0 m/s |
| `MANUAL_RESET_HOLD_MS` | none | **3000**, approved Dec 7 | after a watchdog/panic reboot or a motor-board fault |
| `GYRO_STILL_MS` | 2000 (`GYRO_CAL_MS`) | 2000 | bias only with both wheels at 0 the whole window |
| MPU6050 `DLPF_CFG` | 4 (~20 Hz) | **3 (~44 Hz)**, approved Dec 7 | config.h `MPU_DLPF_CFG` |
| `HX711_EXPECT_MS` | none | 20 (warn) | 80 Hz RATE mod assumed; timeout stays 100 ms |
| Board bus timeout | 200 ms | 200 ms (no change) | rekart-firmware |

### What changed in the code (Dec 7)
- **Speed profile.** Every command is a jerk-limited speed profile (m/s) converted to bus units at the master's voltage. A slow-down starts from the measured wheel speed and drops drive torque at once; braking holds the command `lead` below the **profile** (not the measured wheel), so a wrong lead or a lighter/heavier rider changes the lag, not the long-run decel rate. Braking current is capped at the 0.30 g ceiling's lead if a wheel runs ahead of the profile, and the command never goes above the profile while braking.
- **Brake overrides throttle in one place:** `throttleTargetMps()` is the only source of a non-zero speed target and returns 0 when brake > 5 % (unit-tested).
- **Friction ellipse:** lateral cap = 0.14 x sqrt(1 - (decel/0.18)^2) whenever the profile is slowing down (including throttle-lift regen 0.10 g); braking wins, curvature drops at the slew limit. A hard-fault stop slews curvature to straight. Pad contact (switch on each pad arm): [pad rules](#scrub-pad-rules-dec-28), not in the code yet. Low speed: brake current down to ~0.3 mph, then VESC handbrake 10 A while pedal > 15 %. Mirror-clamp stronger wheel's brake current to weaker wheel's measured current at 50 Hz.
- **Yaw hold while braking** may only raise one side's command (less braking on the side the kart pulls toward), at most that side's whole lead.
- **Faults.** Gyro yaw mismatch -> hard fault. AS5600 STATUS (MD/ML/MH) and AGC every 10 ms. Motor-board fault (one board silent > 300 ms, or left/right mismatch) -> `wState` Disable (bit 64) to **both** boards = the boards' own soft brake, the same thing a board does on a bus timeout, so both sides behave alike even if one no longer hears the ESP32; latched until the 3 s mode-button hold.
- **ESP32 reboot.** Disable frames until both boards answer (a board only replies to a frame); if > 0.5 mph, a 0.10 g stop in the direction both replies agree on (if they disagree: boards stay disabled, manual reset); stays stopped until speed 0 and throttle 0. `esp_reset_reason()` logged every boot; watchdog/panic -> manual reset. `enableLoopWDT()` added (5 s).
- **Re-arm** after any other fault: stopped (profile 0, both wheels < 0.1 km/h) + throttle released + fresh resting-voltage check. Arming at boot now waits ~11 s (10 s for the board's voltage reading + 1 s average).
- **I2C:** any error -> bus recovery (9 SCL clocks, STOP, re-init), counted as `i2cErr=` in the log; not a fault by itself.

## Dec 8: fixes from the Gemini review (decided by Claude, delegated by Kevin)
Gemini reviewed 297fe47; every finding was checked against the code and the sim before changing anything. Applied:

| # | Finding | Fix |
|---|---|---|
| 1 | **Decel trim ran during fault stops.** Full pedal opens the e-stop chain *and* engages the scrub pads, so the trim read pads + regen as overshoot and cut the regen lead within ~0.5 s: the pads added almost nothing, and the small lead carried into later stops. (Confirmed in the sim.) | No trim while `faultStop`; trim-down also restarts the trim-up settle timer. |
| 2 | **Motor could drive against the pads** near the end of a pad stop (sim: +10 to +17 units, ~1.7 A, 120 lb, pads mu 0.5). | While braking, the command is never above the measured wheel speed (both boards answering). |
| 3 | **Ceiling current clamp overridden by the profile cap**: once the wheel ran > 1 ceiling lead (~1.6 m/s) ahead of the profile, and when the profile hit 0 with the wheels still rolling, braking current exceeded the 0.30 g ceiling. | Upper bound = measured wheel (profile only if a board is silent). New **tail**: after a braking profile reaches 0, the wheels keep braking at the requested decel's lead referenced to the wheel, only while both roll in the travel direction. (Gemini's own fix, a floor on the profile, was not used: a stuck-high speed reading would have kept the kart from ever stopping.) |
| 4 | **Wheel-mismatch check missed** a locked wheel at 4 mph (mean < 1 m/s) and wheels spinning opposite ways (magnitudes). | Signed speeds (`BUS_KMH_SIGN_L/R`, Dec 13 bench check: a wrong sign = board fault on the first run, fails safe), gated on the faster wheel. |
| 5 | While braking, a yaw-released wheel above 1000 scaled both wheels down (more braking on the other). | No common scaling while braking; each side clamped alone. |
| 6 | Yaw release could use the nominal lead even when the clamp had already removed it. | Release bounded by the lead actually applied. |
| 7 | Closed-loop yaw integrator kept through a stop. | Reset while braking (mode still off by default). |
| 8 | **Dead pack (< 34.8 V) could arm for ~0.5 s** (1 s rest average vs 1.5 s debounce). | Arming also needs the rest average >= 34.8 V. |
| 9 | **Bench build drove the motors when the disarmed kart was pushed**, and against the roll if pushed backward; coast used the mean speed in a turn. | Coast only while armed and both wheels roll in the travel direction; each wheel gets its own measured speed. |
| 10 | NaN/Inf inputs; `millis()` wrap could latch a false board fault (~1 ms window every 49.7 days). | NaN-safe clamp, non-finite brake = brake, voltage sanity 20-60 V; `lastMs` never 0; voltage-ignore window latched. |
| 13 | **HX711 zeroed on its first sample** (a foot on the pedal at power-up became zero). | Zero = 0.5 s average that must stay within 2 % of full scale, else the window restarts; brake reads as a fault (no arming) until then. A perfectly still foot can't be detected: the logged zero is checked on the bench. |

Not changed: timers fire one 50 ms tick after the limit (matches "for > X ms"); brownout reboot still doesn't need the manual reset (brownouts happen at battery connect); the 48 in sim wheelbase is Kevin's h/L figure. Sim: pad runs now open the e-stop chain. New tests for 1-4, 8-10 (`make -C esp32/controller/host test`: 1232 + 12 checks).

Sim effect ([`sim-results-dec8.md`](../esp32/controller/host/sim-results-dec8.md)): regen-only stops unchanged (200 lb still 12.1 ft from 7 mph, 15.2 ft from 8 mph: the open issue stands); pad stops 0.1-0.8 ft shorter because regen now keeps working with the pads (e.g. mu 0.45, 200 lb, 10 mph, pads mu 0.5: 14.8 -> 13.9 ft).

## Measured geometry (Fusion, Dec 8)
Kart Assembly with a 150 lb rider body: **CG 15.84 in ahead of the rear axle centre, 13.2 in above it; axle 3.23 in above the ground -> CG height 16.43 in.** Wheelbase (caster pivot to rear axle) 47 in. So **rear static share 66.3 %** (was assumed 65 %) and **h/L 0.350** (was CG height ÷ wheelbase from KART-MASTER (Dec 20; 0.258 is the placeholder); the CG is 4 in higher than assumed). A uniform rider block probably puts the rider CG slightly high (a seated person is ~9-10 in above the seat), so h may really be ~15 in. Sim updated (`host/sim.cpp` GEO_*); full tables: [`sim-results-dec8-geometry.md`](../esp32/controller/host/sim-results-dec8-geometry.md).

**Grip-rule cap with the measured geometry: cap = 0.85 x 0.663 mu / (1 + 0.350 mu)**, ceiling 0.30 g:

| mu | 0.35 | 0.382 | 0.45 | 0.55 | 0.65 |
|---|---|---|---|---|---|
| cap | 0.176 g | **0.190 g** | 0.219 g | 0.260 g | 0.298 g |

Effects: regen-only stops at the 0.18 g cap unchanged (grip isn't the limit there); a 0.19 g cap now needs **mu >= 0.382** (was 0.38); the turn-cap yaw balance eases (inner rear tire 98 % at mu 0.35, was 101 %) because the CG is closer to the axle; sideways tip-over starts near 0.89 g (track 29.3 in / (2 x 16.4 in)), far above the 0.14 g turn cap.

**10 mph with 140-160 lb riders (kill switch, regen only, cap from the rule):** mu 0.45: 18.3 / 18.8 ft; mu 0.55: 16.2 / 16.8 ft; mu 0.65: 15.5 / 16.3 ft. So 10 mph within 15 ft is not reachable with rear-only braking; a separate 10 mph target (e.g. <= 20 ft, outdoors, mu >= 0.45) passes. Battery is already over the rear axle; moving the seat back is the remaining weight lever (~+1 ft).

## Dec 8: 200 lb stop-distance gap, options sweep and decision
Open issue: at the 0.18 g cap the 200 lb rider stops in 12.1 ft from 7 mph (target <= 12) and 15.2 ft from 8 mph (target <= 15), regen only. Swept in the host sim on 6e6d29f (scratch copy, mu 0.45; "pedal / kill" = pedal stop short of end-of-travel / kill switch or end-of-travel switch, both fault stops with no trim):

| Option | 200 lb 7 mph pedal / kill (<= 12 ft) | 200 lb 8 mph pedal / kill (<= 15 ft) | 120 lb max peak (limit cap + 5 %) | Grip used mu 0.35 | Result |
|---|---|---|---|---|---|
| Current (0.85 boot lead, trim up 0.05/s) | 12.1 / 12.1 | 15.2 / 15.3 | 0.186 g | 88 % | misses by 0.1-0.3 ft |
| (a) trim-up 0.5 / 1.0 per s | 11.8 / 12.1 | 14.8-14.9 / 15.3 | 0.186 g | 90-91 % | kill switch unchanged (no trim in fault stops) |
| (b) profile-tracking term Kt 0.3 / 0.6 | 11.8 / 11.5 | 14.8 / 14.5 | **0.193 / 0.200 g** | 89 % | light-rider overshoot |
| (c) boot lead 0.90 / 0.95 | 11.9 / 11.7 | 15.0 / 14.8 | **0.192 / 0.198 g** | 88 % | light-rider overshoot |
| (e) tracking term only after 300 ms | 11.6-12.0 | 14.6-14.9 | **0.205-0.232 g** | 93-100 % | worse |
| (d) cap 0.19 g (what-if) | 11.7 / 11.7 | 14.7 / 14.7 | 0.197 g (limit 0.1995) | 92-93 %, no lock | meets all, 0.3 ft margin |

**Decision (Claude, delegated by Kevin, Dec 8): keep `BRAKE_CAP_G` 0.18 g; no code change.** Only (d) meets everything, but it breaks the approved grip rule: cap = 0.85 x 0.65 mu / (1 + (CG height ÷ wheelbase from KART-MASTER (Dec 20; 0.258 is the placeholder)) mu) gives 0.177 g at mu 0.35 (where 0.18 came from); 0.19 g needs **mu >= 0.38** (0.37 -> 0.188, 0.38 -> 0.193, 0.40 -> 0.203 g). Raising it before the floor is measured trades 0.3 ft for slip margin on a slick floor, and a rear skid with front casters can become a spin. The 0.1-0.2 ft miss is inside sim error.

**Rule from here:** after the grip test, set `BRAKE_CAP_G` (and `BRAKE_PEDAL_MAX_G`, `FAULT_DECEL_G` with it) = min(formula(measured mu), 0.30 ceiling), using the measured-geometry formula above. If mu >= 0.382 the cap comes out >= 0.19 g, which clears both targets for 200 lb in the sim. Feb 7 measured stops decide either way; if the heaviest rider misses with mu < 0.38, the options are fewer than 8 mph in sport, or revisit the targets, not a cap above the grip rule.

## Stop targets (approved Dec 7, Dec 7c): regen only
**The scrub pads never count toward a stop target.** Targets are electronic (regen) braking alone, full pedal or kill switch:

| Mode | From | Target |
|---|---|---|
| Normal | 7 mph | <= 12 ft |
| Sport | 7.5 mph | <= 15 ft (Dec 10 −5 A sim: 14.6 ft) |

Sport is **7.5 mph** (Dec 10 late; was 8; 10 mph tier dropped). **Feb 7 acceptance:** sport 7.5 mph stops <= 15 ft (if longer, sport = 7 mph); 20 stops from 7 mph, full pedal, with the lightest **and** the heaviest rider.

## Dec 7c follow-up (approved Dec 7)
- **Brake-lead scale starts at 0.85 every boot** (`LEAD_SCALE_BOOT`; was 1.0); the decel trim learns from there.
- **Trim fix (found while re-running, not in the brief; check it):** the trim's "back up when under" counted the jerk ramp-in, the ~0.3 s motor/board lag and the low-speed tail (command already 0), where real decel is always below the request; so the scale crept up inside every stop and the *next* stop overshot (120 lb: 0.190-0.197 g). Now it scales up only after the profile has held full decel for 300 ms (`DECEL_TRIM_SETTLE_MS`), while the command is not clipped at 0, and only if > 5 % under (symmetric deadband).
- **Sport 7.5 mph** (Dec 10, was 8): `SPEED_MODES_MPH` 4 / 7 / 7.5; `static_assert` that sport = 7.5 and every mode <= `SPEED_CAP_MPH`; mode caps live in `CtrlState::modeCapMph` (`controlSetModeCap()` clamps to the ceiling; the sim uses it for 10 mph what-ifs). Serial dashboard prints the mode name and cap (`BEG 4mph` / `NORM 7mph` / `SPORT 7.5mph`) and the boot banner lists all three plus the ceiling.
- **`BENCH_REGEN_OFF` test build** (`pio run -e bench_regen_off`, default off): pedal and throttle-lift slow-downs coast (command = measured wheel speed, capped at 3 mph, no yaw correction) so the scrub pads can be tested at walking pace; every mode is capped at `BENCH_SPEED_CAP_MPH` 3 mph; hard faults, the kill switch, low-battery and reboot stops **still regen-brake**. `params.h` refuses to compile it without `BENCH_BUILD` or inside a ride build (`REKART_RIDE_BUILD`, set by `loadcell` / `hall`); `make -C esp32/controller/host test` checks all three refusals. Banner + every status line say `BENCH REGEN OFF ... NOT FOR RIDING`.

### Sim, Dec 7c (full table: [`sim-results-dec7c.md`](../esp32/controller/host/sim-results-dec7c.md))
First stop after boot, full brake, mu 0.45 (identical within 0.1 ft at mu 0.35 / 0.55; kill switch the same; fault mid-turn +0.1 ft):

| Rider | 4 mph: peak g / ft | 7 mph: peak g / ft (<= 12) | 8 mph: peak g / ft (<= 15) | 10 mph what-if |
|---|---|---|---|---|
| 120 lb | 0.190 / 4.1 | 0.186 / **10.7 OK** | 0.185 / **13.7 OK** | 0.185 / 20.8 |
| 200 lb | 0.168 / 4.9 | 0.181 / **12.1 MISS (+0.1)** | 0.182 / **15.2 MISS (+0.2)** | 0.183 / 22.6 |

- **Decel trim goal (<= 0.189 g):** met for 120 lb from 7, 8 and 10 mph on the first stop and every later one (0.185-0.186 g); 4 mph peaks 0.190 g (the stop is shorter than the 100 ms trim window). 200 lb never exceeds 0.183 g. The scale ends a stop at 0.85 (120 lb) / 0.86-0.88 (200 lb).
- **The 200 lb rider misses both regen-only targets by 0.1-0.2 ft** at the 0.18 g cap: the 0.85 boot lead makes a heavy rider lag the profile (it was 11.5 / 14.6 ft with the lead at 1.0 in Dec 7b). That is inside sim error, but the Feb 7 heaviest-rider run has no margin. Options: boot scale 0.9-1.0 for heavier riders (light-rider first stop overshoots again), a faster trim-up, or a cap slightly above 0.18 g. Needs Kevin's call.

## Dec 7b follow-up (approved Dec 7)
- **Jerk split:** 1.5 g/s for the pedal, kill switch / faults and the low-battery stop; 0.5 g/s for acceleration, throttle lift, governor and the reboot-while-rolling stop.
- **Pedal minimum 0.10 g** (was 0.08): just past the 5 % threshold the pedal asks 0.104 g, never less than lift-off.
- **Closed-loop decel trim:** real decel = wheel speed through a 25 ms low-pass, derivative, 25 ms low-pass. Over the requested decel by > 5 % for > 100 ms -> brake lead x scale drops 3.0/s (min 0.40); while braking under the request it creeps up 0.05/s (max 1.0). Kept between stops (learns the rider), 1.0 at boot. **Result: the first stop after boot still overshoots** (120 lb peak 0.20-0.21 g, the transient is over before a 100 ms-confirmed trim can act); **every later stop meets cap + 5 %** (learned peak 0.174-0.186 g at 120 lb; 200 lb unchanged at 0.180-0.184 g). Table below.
- **AS5600:** MD=0 / ML / MH must be seen on 2 consecutive 10 ms reads (one bad read only skips the angle); AGC rule unchanged (60 ms).
- **Loop watchdog 1 s** (`esp_task_wdt_reconfigure`, panic on, CPU0 idle still watched); set after the sensors are up.
- **Yaw modes:** gains/clamps named in limits.h. `YAW_CLOSED_LOOP` (default **off**): target v x kappa, PI on the gyro, +-30 % of the speed command on top of the curvature split, conditional-integration anti-windup, integrator frozen while braking and reset on a fault stop / no gyro / < 0.5 m/s. While braking it may only reduce one side's braking; while driving the sides move equal and opposite (redistribution only).
- **Wheel-mismatch check changed** (needed for the closed-loop mode): it now compares |R| - |L| to the kinematic split v x kappa x track, not to the command. On voltage-mode boards a yaw correction appears as force, not wheel speed, so the old check read a working closed-loop turn as a dead wheel and disabled both boards (seen in the sim at 4 and 7 mph).
- **Runtime brake cap** (`controlSetBrakeCap`, clamped to the 0.30 g ceiling) for the sim's grip scenarios; the firmware never calls it (stays `BRAKE_CAP_G`).

### Decel trim (sim, mu 0.45, full brake, cap 0.18 g, goal <= 0.189 g)
| Rider | From | First stop: peak g / ft / scale after | Next stop (learned): peak g / ft |
|---|---|---|---|
| 120 lb | 4 mph | 0.210 / 4.0 / 0.57 | 0.174 / 4.6 |
| 120 lb | 7 mph | 0.204 / 10.9 / 0.76 | 0.186 / 11.0 |
| 120 lb | 8 mph | 0.203 / 13.9 / 0.77 | 0.186 / 13.9 |
| 120 lb | 10 mph | 0.200 / 21.1 / 0.78 | 0.186 / 21.0 |
| 200 lb | 4-10 mph | 0.180-0.184 / 4.7-21.8 / 1.00 | same |

To also fix the first stop: a tracking term on (profile - wheel) or a lower boot lead (heavier riders would then brake softer until it creeps up). Not done; needs approval.

### Steering: open-loop vs closed-loop yaw (sim, steady turn, full lock, 4 s)
Achieved / commanded yaw rate (last 1 s) and peak rear-tire grip use:

| mu | Rider | 4 mph open / closed | 7 mph open / closed | 10 mph open / closed |
|---|---|---|---|---|
| 0.35 | 120 | 38 % (39 %) / 83 % (94 %) | 26 % (25 %) / 95 % (**100 % slide**) | 19 % (21 %) / 85 % (88 %) |
| 0.35 | 200 | 32 % (32 %) / 68 % (74 %) | 21 % (20 %) / 92 % (100 %) | 15 % (17 %) / 77 % (84 %) |
| 0.45 | 120 | 38 % (30 %) / 83 % (73 %) | 26 % (19 %) / 95 % (80 %) | 19 % (16 %) / 85 % (69 %) |
| 0.45 | 200 | 32 % (25 %) / 68 % (58 %) | 21 % (15 %) / 92 % (78 %) | 15 % (13 %) / 77 % (65 %) |
| 0.55 | 120 | 38 % (25 %) / 83 % (60 %) | 26 % (16 %) / 95 % (65 %) | 19 % (13 %) / 85 % (56 %) |
| 0.55 | 200 | 32 % (20 %) / 68 % (47 %) | 21 % (13 %) / 92 % (63 %) | 15 % (11 %) / 77 % (54 %) |

Closed loop gets 68-95 % of the commanded turn (open loop 11-38 %). Once the turn is actually held, the yaw balance makes the 0.14 g turn cap reach the grip limit at mu 0.35 (as the analytic table predicted: 101 % inner tire). Keep `YAW_CLOSED_LOOP` off until it is tuned on the kart (Jan 10 at 4 mph first) and the turn cap is checked against the measured mu.

### Grip-test scenario (sim): brake cap = 0.85 x 0.65 mu / (1 + (CG height ÷ wheelbase from KART-MASTER (Dec 20; 0.258 is the placeholder)) mu)
Full pedal, first stop after boot, tire mu = the scenario mu. Pads: at end of pedal travel, 60 lb/side spring, engage over 0.1 s, pad force never above that tire's grip. Stop ft; **bold = <= 10 ft**, plain = <= 15 ft, x = misses 15 ft. "slide" = a rear tire hit 100 % of its grip (no wheel locked in any case).

| mu (cap) | Rider | From | No pads | Pads mu 0.15 | Pads mu 0.5 |
|---|---|---|---|---|---|
| 0.45 (0.223 g) | 120 | 7 / 8 / 10 | **9.3** / 11.8 / 17.9 x | **7.9** / 10.2 / 15.8 x (slide) | **6.8** / **8.8** / 13.8 (slide) |
| 0.45 (0.223 g) | 200 | 7 / 8 / 10 | 10.1 / 12.7 / 18.6 x | **8.6** / 10.7 / 16.3 x | **7.0** / **9.2** / 14.7 (slide) |
| 0.55 (0.266 g) | 120 | 7 / 8 / 10 | **8.2** / 10.4 / 15.6 x | **7.0** / **9.0** / 13.9 (slide) | **5.9** / **7.6** / 11.7 (slide) |
| 0.55 (0.266 g) | 200 | 7 / 8 / 10 | **9.8** / 12.1 / 17.7 x | **7.8** / **9.8** / 14.5 | **6.3** / **8.1** / 12.6 (slide) |
| 0.65 (0.300 g, calc 0.308, clamped) | 120 | 7 / 8 / 10 | **8.0** / **10.0** / 14.6 | **6.7** / **8.6** / 13.3 | **5.4** / **7.0** / 11.0 (slide) |
| 0.65 (0.300 g) | 200 | 7 / 8 / 10 | **9.8** / 12.1 / 17.7 x | **7.8** / **9.8** / 14.5 | **5.8** / **7.5** / 11.6 (slide) |

- **10 ft from 8 mph** needs pads (mu 0.15 at cap >= 0.266, or mu 0.5 at any cap) for the 200 lb rider. **15 ft from 10 mph** needs pads in every scenario for 200 lb; pads mu 0.5 make it at every cap, but take a rear tire to its grip limit.
- **The 200 lb rider tops out at ~0.24 g electronically** (same at caps 0.266 and 0.300): the 0.30 g-ceiling current clamp uses the measured wheel speed, which is 25-75 ms stale plus the 64 ms board filter, so it bites ~20 % early. Doesn't matter at the approved 0.18 g; matters if the cap is raised after a grip test. Fix would be latency compensation in that clamp (not done; safety logic, needs approval).
- The 120 lb rider overshoots the cap on the first stop (0.25 g at cap 0.223); see the decel trim above.

## Sim (Dec 7, approved limits)
Host build of the real controller code + kart model (`esp32/controller/host/sim.cpp`): mu, load transfer (rear 65 % static, h/L 12.4/48), rear-only braking, casters with no lateral or braking force, rear friction circles, yaw balance, motor/board model, 50 ms bus timing. Kart 121 lb, 40.0 V. Full tables (re-run Dec 7b): [`esp32/controller/host/sim-results-dec7b.md`](../esp32/controller/host/sim-results-dec7b.md). The summary below is the Dec 7 run; with the Dec 7b brake jerk (1.5 g/s) stops are 0.4-1.7 ft shorter (10 mph: 21.1 / 21.8 ft at 120 / 200 lb, was 21.5 / 23.5; 8 mph: 13.9 / 14.6 ft, was 14.3 / 15.9). Dec 7 table kept: `sim-results-dec7.md`. Summary (stop ft; identical within 0.1 ft across mu 0.35-0.55 because no case locks):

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

## Speed cap: 10 mph (Dec 2 evening; sport superseded Dec 7c: sport 8 mph, 10 = ceiling only)
Sport was **10 mph, hard cap 10** (was 12). Loaded top speed is only ~11 mph anyway (12 only on a fresh charge, when sport is locked above 42 V). Dec 2 host sim at the old 0.30 g limits (**superseded by the Dec 7 sim above**):

| From 10 mph | Regen only | With scrub pads |
|---|---|---|
| 320 lb kart + rider | ~15 ft | ~12 ft |
| 360 lb (heaviest rider) | ~15 ft | ~11 ft |

From 12 mph the heaviest rider missed 15 ft even with the pads. 12 mph = possible later unlock only.
**Sport rules (Dec 2; Dec 7c: sport is 8 mph and the stop rule is <= 15 ft from 8 mph, regen only, heaviest rider):** outdoors only, and only after the scrub pads pass, the Feb 7 tests pass, the caster speed ladder shows no wobble up to 10 mph, and stops from 10 mph are <= 15 ft with the heaviest rider. Gym and Showcase: 7 mph max.

## Why it works this way
The Gyroor boards have no current limit and only a ~64 ms input filter. Setting the command to 0 instantly would dump ~77 A per motor and lock the rear wheels (front casters, so the kart would spin). So the ESP32 never jumps to 0: every slow-down is a ramp, and that ramp is the braking-torque limit.

## How it works
- **Regen from the boards.** All electronic braking is regen (block commutation); near 0 speed it becomes shorted-winding braking.
- **Ramp set in g.** `stepForDecel()` turns a deceleration (g) into a command step per 50 ms using the master's voltage (1000 units ~ V x 0.307 mph). 0.30 g at 41.4 V is about 26 units per step.
- **Proportional pedal.** Brake input above 5 % overrides throttle: **0.10 g** (Dec 7b; was 0.08) at the threshold up to **0.18 g** (Dec 7; was 0.30) at full load-cell (or Hall trigger) travel. Jerk-limited at 1.5 g/s (Dec 7b).
- **Lift-off** (throttle released or reduced, overspeed governor): 0.10 g. Low-battery stop and reboot-while-rolling stop: 0.10 g.
- **Faults** (kill switch / e-stop, end-of-travel switch in today's code and the Dec 13 bench only, throttle/brake fault, AS5600, gyro yaw mismatch): ramped stop at **0.18 g** (Dec 7; was 0.30), never an instant 0. Re-arm: stopped + throttle released. Motor-board fault: Disable to both boards, manual reset.
- **Feedforward.** While slowing, the command is held `lead` below the speed profile (Dec 7: profile, not measured wheel), so braking current builds now. The profile starts from the measured wheel speed.
- **Regen taper & voltage limits (Dec 10 late):** charging stops at **41.0 V** under charge (~90 %, estimate). ESP32 regen tapers from full regen at **41.6 V** to **0 A** at **42.8 V**. Arming is blocked above **40.8 V resting** ("PACK TOO FULL"). Battery Current Max Regen is fixed at **−5 A per VESC** (10 A pack = Bioenno's only stated charge current; no cutout testing). Contactor opens **3.0 s** after heartbeat loss (was 4.5 s; runaway fast-open at 0.5 s stays). Sport mode is locked out above 42 V (cap 7). Peak voltage is logged as `pk=`, flagged above 43.5 V (was 46).
- **Backup brake (scrub pads — Dec 10 late):** curved 6061 aluminum shoes (~40 × 50 mm) on top of each rear tread (tire = friction surface, μ ~0.5); cap spring ~39 lbf per side (28-49 over tolerances) for ~0.12 g total with a 200 lb rider at μ 0.5 (Dec 28; was ~42 lbf / ~0.13 g, before that 60 lb); two independent cables, each with its own spring cap (no equalizer) + stiffer spring step before the pads; switch on each pad arm (replaces the pedal end-of-travel switch, and is not a fault stop: [pad rules](#scrub-pad-rules-dec-28)); non-locking pivot (`pivot height ÷ distance ahead < 0.5`) in both directions, stomp-test reverse at 3 mph on Jan 10. Everyday braking is regen only; pads only on a stomp.
- **No power = no electronic braking.** Board bus timeout is 200 ms (was 500; 4 missed 50 ms frames), then a soft brake (tau ~1 s); if the ESP32 dies the boards start braking ~0.3 s sooner than before (~3-4 ft less at 10 mph, estimate). The scrub pads are the only brake with no power.

## Scrub pad rules (Dec 28)
Decided by Claude, delegated by Kevin, after opinions from Codex and Gemini. **Design targets.** The pad logic is written and simulated but **off** (`PAD_SWITCHES_FITTED` 0) and not ready to turn on; the switch inputs are not on the board, and nothing is tested on hardware. **Pads stay off the ground until the checks below pass.**

- **Regen at pad contact.** That wheel's regen goes to 0 at once, then refills slowly until measured pads + regen = **0.18 g total**, never above the wheel's normal share (0.09 g). Cuts are fast, refills slow. No refill below ~1 mph or without a valid speed. Same rule in fault and kill-switch stops. Why: a fixed 0.065 g cut leaves 0.05 g of regen, so the worst pad case (120 lb rider, 49 lbf, μ 0.7: 0.29 g) would reach ~0.34 g, over the 0.30 g ceiling.
- **Pad switch = full brake request, not a fault stop.** Throttle 0, brake to the 0.18 g total, **steering stays live**. One input per pad, each with two NC contacts in series (below), not in the e-stop loop. Brake follows the pedal; throttle stays blocked until the kart is stopped, both switches are closed and the throttle is released.
- **Switch and sensor failures.** Broken wire or stuck open: brakes to a stop with steering, won't arm. Load cell near zero with a switch open: brakes anyway, then manual reset. Stuck closed can't be seen while driving, so every power-up needs one full stomp at standstill (both switches open and close, load cell reads it) before arming.
- **Two NC contacts in series on each pad arm** (approved by Kevin Dec 28). Two separate switches on that pad's one input, so one stuck contact still leaves a working one. Each pad has its own cable. Not drawn or bought yet.
- **Hard limit: measured drag <= 24 lbf per pad** (approved by Kevin Dec 28). Over: lower the cap spring until it passes.
- **Pad force stays at the ~39 lbf spring** (approved by Kevin Dec 28). 42 lbf would save ~1 ft from 7.5 mph but puts the worst case at ~0.31 g.
- **Pins:** no free GPIO. Candidates: GPIO25 (SD_CS) and GPIO13 (LCD backlight); needs a board change.

| Pads alone, total g | μ 0.3 | μ 0.5 | μ 0.7 |
|---|---|---|---|
| 120 lb rider, 39 lbf (49 lbf) | 0.10 (0.12) | 0.16 (0.20) | 0.23 (0.29) |
| 200 lb rider, 39 lbf (49 lbf) | 0.07 (0.09) | 0.12 (0.15) | 0.17 (0.21) |

Stuck-closed switches, peak g with regen (sim estimate Dec 28: 7.5 mph, 120 lb rider, tire μ 0.70, pad contact 0.05-1.6 s after the pedal; ceiling 0.30 g):

| Drag per pad | Both pads' switches work | One pad reads closed | Both pads read closed |
|---|---|---|---|
| 34.3 lbf (49 lbf spring, μ 0.7) | 0.28 | 0.32 | 0.38 |
| 28 lbf | 0.24 | 0.30 | 0.38 |
| **24 lbf (limit)** | 0.21 | **0.28** | 0.35 |

- With the second contact, one stuck contact stays in the "switches work" column. If the second contact opens 50 ms late: 0.24 g at 24 lbf, 0.30 g at 34.3 lbf.
- Why not a softer spring: 0.30 g with both stuck needs a ~18 lbf spring, and then the pads alone (no power) stop a 200 lb rider in ~36 ft instead of ~17.5 ft (pad μ 0.5).
- **Not covered:** the stomp check can't see one stuck contact in a pair, and a cable shorted to ground bypasses both contacts (both cables shorted: 0.35 g at 24 lbf).

Rear tires lock at ~0.21 g at tire μ 0.35 and ~0.24 g at μ 0.42, so grippy pads alone can still lock a light rider's wheels on a dusty floor.

**Before the pads touch the ground:**
- Measured drag of each pad <= 24 lbf (0.20 g total with a 120 lb rider), dry and dusty, forward and reverse. Over: lower the cap spring.
- Each of the four contacts tested alone, before every ride day: hold the other contact of the pair closed, press the pedal, the input must still open.
- Rules above written, simulated (light/heavy rider, one pad, pad μ 0.3-0.7, stuck switch), reviewed, and the switch inputs on the board.
- Bench: switches trip after the spring step and before contact, steering stays live, each broken wire stops the kart. Both contacts of a pair open before contact.

**Open (Kevin, after the VESC bench):** if the ESP32 dies during a stomp nothing cuts regen. The 18 A timeout brake (~0.16 g) plus pads is ~0.32 g or more with a 120 lb rider at pad μ 0.5, until the contactor opens at 3.0 s.

## Constants (Dec 2, superseded by the Dec 7 table above)
| Constant | Value | Notes |
|---|---|---|
| `LIFT_DECEL_G` | 0.10 | lift-off, governor, low battery |
| `BRAKE_MIN_G` / `BRAKE_MAX_G` | 0.08 / 0.30 | pedal range |
| `FAULT_DECEL_G` | 0.30 | all hard faults |
| `VBAT_REGEN_TAPER` | 41.6 V → 42.8 V (0 A) | ESP32 regen taper (Dec 10) |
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
| After the [pad checks](#scrub-pad-rules-dec-28) | Scrub pads alone at walking pace (`bench_regen_off` build, 3 mph cap) | pads stop the kart straight, no lock |
| Feb 7 | **20 stops from 7 mph, full pedal, regen only (pads don't count), lightest and heaviest rider** (Dec 7c) | <= 12 ft each; calibrate `BRAKE_LEAD_PER_G` |
| Before sport | Stops from 7.5 mph, regen only, heaviest rider (Dec 10 late; −5 A sim: 14.6 ft) | <= 15 ft, no skid (else sport = 7 mph) |

## Predicted vs measured (Dec 7)
Keep the first prediction and any updated one side by side; fill in "Measured" at the test date.

| Quantity | Prediction (source) | Measured at |
|---|---|---|
| Stop from 7 mph, full brake | sim re-run with Fusion mass/CG | Jan 10 |
| Stop from 8 mph, full brake | sim (<= 10 ft target); Dec 7 sim, motors only: 14.3 ft (120 lb) / 15.9 ft (200 lb) | Feb 7 |
| Stop from 10 mph, motors only / + pads, heaviest rider | 15.5 / 11.7 ft at 320 lb (Dec 2 sim, 0.30 g); Dec 7 sim motors only 23.5 ft (200 lb); 10 mph is no longer a target (Dec 7c) | - |
| Stop from 7 mph, regen only, lightest / heaviest | Dec 7c sim: 10.7 / 12.1 ft (target <= 12) | Feb 7 |
| Stop from 7.5 mph (sport), regen only (−5 A/VESC) | Dec 10 late sim: 14.6 ft (target <= 15 ft) | Feb 7 |
| Peak decel, lightest rider | ~0.42 g, no lock (Dec 2 sim); Dec 7 sim 0.215 g, no lock | Jan 10 |
| Steady-turn lateral g held at full lock | Dec 7 sim: 38 % (4 mph) to 13 % (10 mph) of 0.14 g | Jan 10 |
| Peak regen current, full brake from 8 mph | ~20-30 A (estimate) | Feb 7 (INA228) |
| Peak pack voltage during a hard stop | < 46 V (flag) | Feb 7 |
| Mass, CG, rear weight share | Fusion KART-MASTER, ~65 % rear | Jan 10 scales |
| No-load speed at 30 V / 41.4 V | ~9.2 / ~12.7 mph | Dec 13 / pack bench |
| Energy use per mode | Wh/mi estimate before the runs | spring break (INA228) |
| Braking energy recovered | % of kinetic energy per stop (estimate) | spring break |
| Range on one pack | Wh/mi x usable Wh | spring break (extrapolated) |
