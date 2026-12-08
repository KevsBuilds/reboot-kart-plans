# Braking (Dec 2, 2026)

Numbers below are design estimates from a host simulation, not measurements. Constants are in `esp32/controller/src/config.h`.

**Status (Dec 7):** battery current sensor added (INA228 + 50 A shunt, see `pcb/ELEC-control-board/SPEC.md`); no braking constants change. **Regen current cap: none for now.** The INA228 measures peak regen current first; cap only if Bioenno's limit (call pending) is lower than the measured peak.

## Speed cap: 10 mph (Dec 2 evening)
Sport is **10 mph, hard cap 10** (was 12). Loaded top speed is only ~11 mph anyway (12 only on a fresh charge, when sport is locked above 42 V). Host sim of the controller code (estimates):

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
- **Proportional pedal.** Brake input above 5 % overrides throttle: 0.08 g at the threshold up to 0.30 g at full load-cell (or Hall trigger) travel.
- **Lift-off** (throttle released, overspeed governor, low battery stop): 0.10 g.
- **Faults** (e-stop, end-of-travel switch, throttle/brake fault, link lost): ramped stop at 0.30 g, never an instant 0. Throttle must be released to re-arm.
- **Feedforward.** While braking or in a fault, the command is held `lead` below the measured wheel speed, so braking current builds now instead of ~0.5 s later (~10 ft from 12 mph, the old cap). It never drops more than one `lead` per cycle, so stale or zero bus replies can't cause a jump.
- **Softening above 42 V.** Braking scales down linearly to 50 % at 44.5 V (full pack, BMS trip risk). Sport mode is locked out above 42 V (cap 7). Peak voltage is logged as `pk=`; `OV!` above 46 V.
- **Scrub pads.** The last part of the pedal travel pulls a cable to mechanical tire pads, about +0.13 g, spring-limited so they can't lock the wheels. Rear grip is ~0.45 g, so 0.30 + 0.13 stays under it.
- **No power = no electronic braking.** Board bus timeout is 200 ms (was 500; 4 missed 50 ms frames), then a soft brake (tau ~1 s); if the ESP32 dies the boards start braking ~0.3 s sooner than before (~3-4 ft less at 10 mph, estimate). The scrub pads are the only brake with no power.

## Constants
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
| Stop from 8 mph, full brake | sim (<= 10 ft target) | Feb 7 |
| Stop from 10 mph, motors only / + pads, heaviest rider | 15.5 / 11.7 ft at 320 lb (sim) | before sport |
| Peak decel, lightest rider | ~0.42 g, no lock (sim) | Jan 10 |
| Peak regen current, full brake from 8 mph | ~20-30 A (estimate) | Feb 7 (INA228) |
| Peak pack voltage during a hard stop | < 46 V (flag) | Feb 7 |
| Mass, CG, rear weight share | Fusion KART-MASTER, ~65 % rear | Jan 10 scales |
| No-load speed at 30 V / 41.4 V | ~9.2 / ~12.7 mph | Dec 13 / pack bench |
| Energy use per mode | Wh/mi estimate before the runs | spring break (INA228) |
| Braking energy recovered | % of kinetic energy per stop (estimate) | spring break |
| Range on one pack | Wh/mi x usable Wh | spring break (extrapolated) |
