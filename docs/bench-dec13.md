# Dec 13 bench sheet (wheels up)

Collected from CLAUDE.md, [braking.md](braking.md), [steering.md](steering.md), [lights.md](lights.md). Flash on the Windows PC only (ST-Link for boards, USB for the ESP32; see [notes/flashing.md](notes/flashing.md)). Log serial at 115200 and keep it.

## Before the day
- [ ] Flash both boards from rekart-firmware `gyroor-ol20180703` (bus timeout now 200 ms) and the ESP32 (`-e loadcell`, then `-e hall` for the Hall pass).
- [ ] Parts: BAT43 diode, 4.7k resistor, load cell + HX711, Hall trigger, NC end-of-travel switch, LED strip + own 5 V buck + 1 A fuse, bench supply, MPU6050.

## Checks
| # | Check | Pass |
|---|---|---|
| 1 | Bus with BAT43 + 4.7k (Nov 21 pass was 1N4148 + 10k) | frames reach both boards |
| 2 | Throttle window (0.30-2.45 V) | out of range -> ramped stop, no re-arm until released |
| 3 | Lift throttle: watch `dec=` and `cmd=` | `dec=0.10g`, cmd ramps down, no jump |
| 4 | E-stop while spinning | cmd ramps at 0.30 g, **never jumps to 0** |
| 5 | `MPH_PER_VOLT` (0.307 estimate): compare wheel km/h at known cmd and `vbat` | note measured value |
| 6 | `pk=` peak voltage log; `OV!` flag works | logged |
| 7 | Load cell: unplug HX711 | timeout > 100 ms -> stop |
| 8 | Hall brake build (`-e hall`): cut signal wire | window stop |
| 9 | End-of-travel NC switch opens GPIO34 | e-stop ramp |
| 10 | Bus cable unplug while driving | both wheels soft-brake within ~0.2 s + ramp, stay stopped until re-armed |
| 11 | Mode button | 4 -> 7 -> 10 -> 4; 4 <-> 7 when master reads > 42 V |
| 12 | Steering: `STEER_CENTER_RAW`, sign, mix sign, AS5600 unplug = ramped stop, kappa eases to 0 | see steering.md bench steps |
| 13 | Gyro sign; unplug MPU6050 = open loop, keeps driving | `gyro=0` |
| 14 | Lights: tail on; pedal = full red, back to tail after >= 0.3 s; lift stays tail; e-stop = 4 Hz flash then ~1 Hz pulse; reverse = 2 white; measure `show()` time | see lights.md |
| 15 | LED strip port: USB flashing works with J13 plugged in (else unplug J13 to flash) | note result |

## Record
`STEER_CENTER_RAW`, `STEER_DIR`, `GYRO_SIGN`, `MPH_PER_VOLT`, HX711 full scale, throttle/brake voltage ranges, `show()` time, peak `pk=` voltage.

## Not today
Stops from speed, `BRAKE_LEAD_PER_G` and `YAW_KP` tuning (Jan 10 / Feb 7), caster speed ladder, sport unlock.
