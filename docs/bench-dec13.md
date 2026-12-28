# Dec 13 bench sheet (wheels up)

> **Note (Dec 10, 2026):** Dec 13 bench runs on Gen2.x boards; VESC bench test follows when they arrive.

**Updated Dec 8** for the Dec 7-8 firmware (limits in `esp32/controller/src/limits.h`). Collected from CLAUDE.md, [braking.md](braking.md), [steering.md](steering.md), [lights.md](lights.md). Flash on the Windows PC only (ST-Link for boards, USB for the ESP32; see [notes/flashing.md](notes/flashing.md)). Log serial at 115200 and keep it.

## Before the day
- [ ] Flash both boards from rekart-firmware `gyroor-ol20180703` (bus timeout now 200 ms) and the ESP32 (`-e loadcell`, then `-e hall` for the Hall pass, then `-e bench_regen_off` only for check 24).
- [ ] Pack or bench supply at <= 40.8 V resting, or the kart won't arm ("PACK TOO FULL"). Arming takes ~11 s after boot (10 s voltage ignore + 1 s average).
- [ ] Parts: BAT43 diode, 4.7k resistor, load cell + HX711, Hall trigger, NC end-of-travel switch, LED strip + own 5 V buck + 1 A fuse, bench supply, MPU6050.

## Checks
| # | Check | Pass |
|---|---|---|
| 1 | Bus with BAT43 + 4.7k (Nov 21 pass was 1N4148 + 10k) | frames reach both boards |
| 2 | Throttle window (0.30-2.45 V) | out of range -> ramped stop; re-arm only stopped + released |
| 3 | Lift throttle: watch `dec=` and `L`/`R` cmd | `dec=0.10g`, cmd ramps down (0.5 g/s jerk), no jump |
| 4 | E-stop while spinning | `dec=0.18g`, cmd ramps (1.5 g/s jerk), **never jumps to 0**; status FAULT; re-arm stopped + throttle released |
| 5 | `MPH_PER_VOLT` (0.307 estimate): compare wheel km/h at known cmd and `vbat` | note measured value |
| 6 | `pk=` peak voltage log; flag above 43.5 V | `PEAK>43.5!` shows when exceeded |
| 7 | Load cell: unplug HX711 | timeout > 100 ms -> stop |
| 8 | Hall brake build (`-e hall`): cut signal wire | window stop |
| 9 | End-of-travel NC switch opens GPIO34 | e-stop ramp |
| 10 | Bus cable unplug (one board) while driving | `BOARD FAULT: hold mode 3 s`, ` DISABLE` on the status line, both boards soft-brake; no re-arm until mode held 3 s while stopped |
| 11 | Mode button | `BEG 4` -> `NORM 7` -> `SPORT 7.5` -> `BEG 4`; sport skipped when master reads > 42 V |
| 12 | Steering: `STEER_CENTER_RAW`, sign, mix sign, AS5600 unplug = ramped stop, kappa eases to 0 | see steering.md bench steps |
| 13 | Gyro sign; unplug MPU6050 = open loop, keeps driving | `gyro=0` |
| 14 | Lights: tail on; pedal = full red, back to tail after >= 0.3 s; lift stays tail; e-stop = 4 Hz flash then ~1 Hz pulse; reverse = 2 white; measure `show()` time | see lights.md |
| 15 | LED strip port: USB flashing works with J13 plugged in (else unplug J13 to flash) | note result |
| 16 | **Bus speed sign (critical, Dec 8):** spin both wheels forward with a small command; read `km/h L.. R..` | L positive, R negative = `BUS_KMH_SIGN_L/R` +1 / -1 correct. If not, fix params.h **before any ride**: the wheel-mismatch check and the reboot-while-rolling stop use it (wrong sign = board fault on the first run) |
| 17 | Wheel mismatch: hold one wheel still while the other spins > 1 m/s | `BOARD FAULT` after ~0.3 s, both disabled |
| 18 | Boot: `reset reason:` line; press EN while wheels spin (> 0.5 mph) | logs `external pin`; `WAIT BUS` then `REBOOT STOP` at 0.10 g; stays down until stopped + throttle 0 |
| 19 | Watchdog: (dev build only) block `loop()` > 1 s, or trust the log | reboot within 1 s, `TASK WATCHDOG`, `RESET: hold mode 3 s` |
| 20 | Arming voltage: bench supply 41.0 V resting | `PACK TOO FULL`, no arm; 40.6 V arms after 1 s |
| 21 | Low battery debounce: drop supply below 37.2 / 36.0 / 34.8 V for < 1.5 s, then > 1.5 s | short dip: nothing; long: `LOW` / `LIMP` (4 mph) / `STOP` |
| 22 | HX711: boot log `sample interval` (80 Hz mod) and `HX711 zero` | interval <= 20 ms (no WARNING); boot with a foot pressing and moving on the pedal: zero waits until still |
| 23 | AS5600: boot log, `stF=0`; pull the magnet slowly away | `stF=1` (2 bad reads or AGC at limit > 60 ms) -> ramped stop; `i2cErr=` counts any bus errors |
| 24 | `-e bench_regen_off` build (pads test prep): banner says `BENCH ... NOT FOR RIDING`; every mode 3 mph; pedal = coast (L/R cmd = wheel speed); e-stop still regen-brakes | as described; reflash `-e loadcell` after |

## Record
`STEER_CENTER_RAW`, `STEER_DIR`, `GYRO_SIGN`, `BUS_KMH_SIGN_L/R`, `MPH_PER_VOLT`, HX711 full scale, HX711 zero + sample interval, AS5600 AGC at center, throttle/brake voltage ranges, `show()` time, peak `pk=` voltage, reset-reason line.

## Not today
Stops from speed, `BRAKE_LEAD_PER_G` and `YAW_KP` tuning (Jan 10 / Feb 7), grip test (measured mu sets `BRAKE_CAP_G`, see braking.md Dec 8), `YAW_CLOSED_LOOP` trial (Jan 10, 4 mph first), caster speed ladder, sport unlock.
