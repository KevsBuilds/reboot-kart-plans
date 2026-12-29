# Reboot Kart — notes for Claude

Product name changed from ReKart to **Reboot Kart** on Dec 3, 2026 (ReKart read aloud sounded like a slur). Repo, folder and file names keep the `rekart` slug.

Hoverboard-based electric go-kart: Reboot Engineering's PLTW senior capstone, **due May 1, 2027**.
**Primary motor controllers (Dec 10, 2026): 2x Flipsky 75100 VESC** (ESP32 → UART → VESC 1 → CAN → VESC 2). Reflashed **Hoverboard-Firmware-Hack-Gen2.x** boards are now "what we tried and learned" (still used for the Dec 13 bench until VESCs arrive); ZS-X11H fallback and the \$112 regen dump circuit are **dropped**. Controls: **KY-035 (49E linear Hall) foot throttle** (right foot, J7, 3.3 V) + **150 kg load-cell foot brake** (left foot, J8; Hall foot brake in published plans); **no grip controls**. Project overview, safety rules and licenses: [README.md](README.md).

## Open items (Dec 10 — late)
- **Battery & regen:** Pack A = kart, Pack B = spare (Showcase day 2, bench; 19.6 × 6.8 × 9.6 in, 41.9 lb). Bioenno call skipped; Battery Current Max Regen fixed at **−5 A per VESC** (10 A pack; no cutout testing). Modes **4 / 7 / 7.5 mph** (10 mph tier dropped).
- **Orders & budget:** budget sheet re-tally before buying metal (Nabeel); order 2x Flipsky 75100 VESCs; HX711 RATE pin check before Dec 13.
- **Dec 11:** Pack B arrival checks at home (no connection to boards until MRBF fuse is in); tube + plate from Metal Supermarkets (Villa Park, IL); gussets to school waterjet by Dec 15 (else SendCutSend).
- **Dec 13:** bench wheels-up on Gen2.x boards (VESC bench follows when they arrive); check AS5600 AGC, HX711 RATE pin, and control-board checks.
- **Jan 10:** ramped-brake grip test (raise brake cap > 0.18 g only if μ ≥ 0.42 over 3 runs); pad-only stops from 7 mph dry and dusty (≤ 22 ft dusty, < 15° drift); steady circle 5–7 mph (no axle slip, yaw error < 0.15 rad/s); regen ladder 4–7 mph confirming total battery regen ≤ 10 A; reverse pad stomp at 3 mph; log real Kt, lag, and regen fade point.
- **Feb 7:** sport 7.5 mph stops ≤ 15 ft (else sport = 7 mph); caster speed ladder to 7.5 mph with no shimmy; asphalt μ.

## Latest changes (Dec 7, grip-limited braking/steering): read first
**Docs and code differ:** sport 7.5 mph is in the code. The Dec 10 docs also say beginner accel 0.10 g (0.08 below 1.5 mph), brake jerk 2.5 g/s and a regen taper from 41.6 to 42.8 V. The code still has the Dec 7 values below and no taper.
Approved by Kevin Dec 7. **All limits in `esp32/controller/src/limits.h`** (units in names, static_assert ceilings); logic in `control.cpp` (pure C++, shared with host tests + sim). Details, sim and the full old -> new table: [docs/braking.md](docs/braking.md#approved-limits-dec-7). Supersedes the Dec 2 braking/steering numbers below.

| Limit | Old -> new (approved Dec 7) |
|---|---|
| Speed modes (7c) | 4 / 7 / 10 -> **4 / 7 / 8 mph** (sport 8); `SPEED_CAP_MPH` 10 = ceiling only |
| Stop targets (7c) | **regen only, pads never count**: normal 7 mph <= 12 ft, sport 8 mph <= 15 ft; Feb 7 = 20 stops from 7 mph <= 12 ft, lightest + heaviest rider |
| Brake lead (7c) | trim starts at **0.85** each boot; trim-up only on the steady part of a stop |
| Bench flag (7c) | `pio run -e bench_regen_off`: pedal/lift coast (pads only), 3 mph cap, faults still regen; refused in ride builds |
| Geometry (Dec 8, Fusion) | CG 15.84 in ahead of rear axle, 16.43 in high, wheelbase 47 in -> **rear 66.3 %, h/L 0.350**; grip cap = 0.85 x 0.663 mu / (1 + 0.350 mu); 0.19 g needs mu >= 0.382; 10 mph <= 15 ft not reachable (140-160 lb: 16-19 ft) |
| 200 lb gap (Dec 8) | sweep done; **cap stays 0.18 g** until the grip test; then cap = grip formula(measured mu), >= 0.19 g needs mu >= 0.38 ([details](docs/braking.md#dec-8-200-lb-stop-distance-gap-options-sweep-and-decision)) |
| Review fixes (Dec 8) | Gemini review checked + applied: no decel trim in fault/pad stops, braking never above wheel speed, current-limited stop tail, signed wheel-mismatch, dead-pack arm block, bench coast only armed/with the roll, HX711 0.5 s zero, NaN/millis-wrap hardening ([details](docs/braking.md#dec-8-fixes-from-the-gemini-review-decided-by-claude-delegated-by-kevin)) |
| Pedal brake | 0.08-0.30 -> **0.10-0.18 g** proportional (min 0.10 in 7b) |
| Fault / kill switch decel | 0.30 -> **0.18 g**, always ramped |
| Lift-off / low-battery stop / reboot-while-rolling stop | 0.10 / 0.10 / (new) **0.10 g** |
| Ceilings (static_assert) | none -> brake **0.30 g**, turn **0.18 g** |
| Acceleration | ~0.17 g ramp -> **0.15 g** (4 / 7 mph), **0.20 g** (sport); jerk **0.5 g/s** (accel, lift, governor), **1.5 g/s** (pedal, faults, low battery; 7b) |
| Turn cap | 0.40 / 0.35 g -> **0.14 g**, kappa_max = 0.14 g / max(v, 1 m/s)^2, 30 deg lock kept |
| Curvature slew | tau 0.25 s / 0.3 s -> **0.9 1/m/s** (lock-to-lock 1.07 s, proposed) |
| Brake + turn | friction circle 0.35 g -> **ellipse** (brake/0.18)^2 + (lat/0.14)^2 <= 1, braking wins |
| Softening above 42 V | 50 % at 44.5 V -> **removed**; sport still locked > 42 V |
| Arming | -> blocked if resting voltage (1 s avg, stopped) > **40.8 V** ("PACK TOO FULL") |
| Low battery 37.2 / 36.0 / 34.8 V | instant -> **debounced 1.5 s** |
| Peak-voltage flag | 46 -> **43.5 V** |
| New faults | gyro yaw mismatch (0.35 rad/s + 50 %, 0.25 s, proposed), AS5600 STATUS/AGC (60 ms), motor-board fault (Disable both boards, manual reset), reboot while rolling (0.10 g stop) |
| Manual reset | after watchdog/panic reboot or motor-board fault: hold mode 3 s while stopped; loop watchdog **1 s** (7b) |
| Sensors | MPU6050 DLPF 4 -> **3** (~44 Hz); I2C bus recovery + error count; HX711 interval logged (warn > 20 ms); AS5600 STATUS fault needs **2 consecutive bad reads** (7b) |
| Decel trim (7b) | brake lead scaled down when real decel > request + 5 % for 100 ms; learned between stops |
| Yaw (7b) | gains/clamps in limits.h; `YAW_CLOSED_LOOP` PI mode (+-30 %) **default off**; wheel-mismatch check now vs kinematic split |

Dec 7c sim: 7 / 8 mph regen-only stops 10.7 / 13.7 ft (120 lb) and **12.1 / 15.2 ft (200 lb, misses 12 / 15 by 0.1-0.2 ft)**; 120 lb peak decel 0.185-0.190 g.
Dec 7b sim (estimates, [details](docs/braking.md#dec-7b-follow-up-approved-dec-7)): decel trim fixes every stop after the first (first stop 120 lb still ~0.20 g); closed-loop yaw holds 68-95 % of the turn (open loop 11-38 %) but hits the grip limit at mu 0.35; pads are needed for 15 ft from 10 mph with 200 lb in every grip scenario.
Dec 7 sim: no wheel lock in any case; stops from 8 mph 14.3-16.0 ft and from 10 mph 20.9-23.5 ft (**miss 10 / 15 ft**: 0.18 g alone can't, pads not modeled); light rider peaks ~0.21 g (lead sized for 320 lb); a 0.14 g steady turn uses 101 % of the inner rear tire at mu 0.35; open-loop steering holds only 13-38 % of commanded lateral g (yaw-hold tuning needed).

## Latest changes (Dec 2 evening)
Kevin approved in the project chat Dec 2 evening. Sim numbers are estimates.
- ~~**Sport 10 mph**~~ **superseded Dec 7c: sport 8 mph, 10 = ceiling only.** Hard cap 10 (was 12; modes 4 / 7 / 10). Loaded top speed is only ~11 mph. Sim, 320 lb: from 10 mph ~15 ft regen only, ~12 ft with pads (360 lb: ~15 / ~11 ft); from 12 mph the heaviest rider missed 15 ft. 12 = possible later unlock only.
- **Sport rules:** outdoors only, after the scrub pads pass, the Feb 7 tests pass, the caster ladder shows no wobble up to 10 mph, and stops from 10 mph are <= 15 ft with the heaviest rider. **Gym and Showcase: 7 mph max.**
- **Board bus timeout 500 -> 200 ms** (rekart-firmware, `LOST_CONNECTION_STOP_MILLIS`): ESP32 sends each board a frame every 50 ms, 4 missed = soft brake.
- **Steering limit smoothed** (`esp32/controller`): friction circle only for pedal braking / hard fault (not throttle lift or governor); kappa limit falls with tau 0.25 s; hard fault ramps kappa to 0 over 0.3 s from the last (good) value. [docs/steering.md](docs/steering.md).

## Latest changes (Dec 2, lights)
- **Brake/tail/reverse lights** on the J13 WS2812B strip (`esp32/controller/src/lights.cpp`, display only): tail 20 %, brake at pedal or >= 0.13 g commanded (off < 0.11 g, hold 0.3 s; lift/governor dark), 4 Hz flash on a fault while moving, 1 Hz pulse when stopped + disarmed, 2 white LEDs in reverse. [docs/lights.md](docs/lights.md). Bench Dec 13.

## Latest changes (Dec 2, steering)
Decided in the project chat Dec 2. Details: [docs/steering.md](docs/steering.md).
- **Front swivel casters kept** (5 in, McMaster 23355T52); steering = rear wheel speed difference (drive-by-wire). No steering without power (known limit).
- **Curvature mix** in `esp32/controller`: AS5600 angle -> virtual 30 deg lock -> kappa = tan(delta) / wheelbase, limited to 0.40 g lateral (friction circle 0.35 g only when pedal braking / hard fault; limit falls with tau 0.25 s) with a max(v^2, 0.25) floor; applied after ramps/feedforward on `speedNow`; no pivot turns; car-like reverse.
- **MPU6050 gyro yaw hold** (0x68, same I2C bus): optional, missing/bad = open-loop mix, **not a fault**. **J14** (JST-XH 4, 3V3/GND/SDA/SCL) added and routed Dec 7 (`705f6e4`); `pcb/check.sh` passes.
- **AS5600 loss (no magnet, or no good read > 100 ms) = hard fault**: ramped stop at 0.30 g, kappa 0.
- **To calibrate:** `STEER_CENTER_RAW` (+ `STEER_DIR`, `GYRO_SIGN`) on the Dec 13 bench; `YAW_KP` and drift at 4 / 7 mph before Feb 7; caster speed ladder sets the sport cap.

## Latest changes (Dec 2, braking)
Decided in the project chat Dec 2. Details: [docs/braking.md](docs/braking.md). Sim numbers below are estimates, not measurements.
- **Braking patch** in `esp32/controller`: slowing is set in g (lift 0.10, pedal 0.08-0.30 proportional, low battery 0.10) and turned into a ramp step from the master voltage; speed feedforward (`BRAKE_LEAD_PER_G`) makes braking start at once; the load cell now sets brake strength.
- **Faults are ramped** at 0.30 g (e-stop, end-of-travel switch, throttle/brake fault, link lost); nothing jumps to command 0. Throttle must still be released to re-arm.
- **Regen softening above 42 V** (floor 50 % at 44.5 V), **sport locked above 42 V** (cap 7, mode button skips it). Peak voltage logged (`pk=`), `OV!` above 46 V.
- **Mechanical scrub pads confirmed** (~0.13 g at the end of pedal travel). Estimated from 12 mph (old cap): ~19 ft motors only, ~14.5 ft with pads. From 10 mph: see Dec 2 evening.
- **To calibrate Feb 7:** `BRAKE_LEAD_PER_G` = 950 x requested g / measured g. Also `MPH_PER_VOLT` on the Dec 13 wheels-up bench.

## Latest changes (Nov 30, 2026): read first
Decided in the Claude project chat on Nov 30, 2026. Anything older that disagrees is superseded.
- **Speed:** ~~hard cap 12 mph (modes 4 / 7 / 12)~~ **superseded Dec 2 evening: cap 10 mph (modes 4 / 7 / 10)**; sport outdoors only; gym max 7.
- **Throttle:** Hall **thumb throttle** on the right grip → J7 / GPIO32 (unchanged circuit). Foot throttle pedal = optional upgrade.
- **Brake, team kart:** one foot pedal. **150 kg load cell + HX711** on J8 (GPIO33 DT, GPIO15 SCK, 3.3 V) = proportional electronic brake; the end of the pedal travel pulls a cable to **mechanical tire scrub pads** (spring-limited, can't lock the wheels). NC microswitch at the end of travel in series with the wheel e-stop (J11.1, GPIO34).
- **Brake, published plans:** base = second Hall thumb throttle as a brake trigger on the left grip (J8, analog); load-cell pedal = optional upgrade.
- **J8 dual build: schematic + PCB DONE (Nov 30).** J8 1 = J8_V, 2 = GND, 3 = BRK_SIG, 4 = BRK_SCK/GPIO15; **JP4** (1-2 +3V3 default/load cell, 2-3 +5V/Hall), **R7 10k** BRK_SIG -> BRK_IN -> GPIO33 (always fitted), **R8 12k** + **C5 100n** BRK_IN -> GND (Hall build only, DNP for load cell). 47 THT parts routed, `pcb/check.sh` passes (ERC 0, DRC 0, 0 unconnected, 0 schematic parity), `tools/check_netlist.py` passes.
- **Firmware: `esp32/controller/` DONE (compile only).** `pio run -e loadcell` / `-e hall` sets `BRAKE_INPUT`. Hall: no INPUT_PULLUP on GPIO33, window 0.30-2.45 V; load cell: not ready > 100 ms -> stop. Only one brake input at a time. Calibration values (throttle/brake ranges, HX711 full scale, bus units vs mph) are placeholders until the Dec 13 bench.
- **Kept:** GPIO2 = LED strip data (drop the port if USB flashing fails with J13 plugged in). No new ESP32.
- **Bench test before the order (Dec 13): full sheet in [docs/bench-dec13.md](docs/bench-dec13.md).** bus with BAT43 + 4.7k (Nov 21 pass was 1N4148 + 10k), throttle window, load cell timeout, Hall trigger build, end-of-travel switch, LED port + flashing.

## Repo map
| Dir | What |
|---|---|
| `pcb/` | KiCad 10 boards, one folder each; `pcb/check.sh` runs the checks. Board rules: [pcb/ELEC-control-board/CLAUDE.md](pcb/ELEC-control-board/CLAUDE.md), spec: [SPEC.md](pcb/ELEC-control-board/SPEC.md) |
| `firmware/` | Gen2.x fork, settings and flashing notes (links only, no firmware binaries): [firmware/README.md](firmware/README.md) |
| `esp32/` | ESP32 code (PlatformIO): `controller/` = main controller (`-e loadcell` / `-e hall`), `bench-keyboard/` = keyboard bench test; kill switch to come |
| `cad/` | Fusion exports: STEP, DXF, drawing PDFs (after the Dec 20, 2026 CAD freeze) |
| `docs/` | Wiring diagram, parts list, build guide, test data |

## Division of work
- **Kevin** draws schematics and routes PCBs in KiCad 10 (OptiPlex Flatpak or Windows KiCad 10).
- **Claude** runs `pcb/check.sh`, reads the reports, and proposes fixes (by ref + pin, against SPEC.md).
- Edit a `.kicad_sch` only when Kevin asks: one change at a time, KiCad closed on that file,
  then re-run `pcb/check.sh` and report. Board-specific rules are in that board's CLAUDE.md.
- Do what's asked. If you notice other work worth doing, list it at the end and leave it alone — no drive-by changes to this safety-critical repo.

## Firmware
- Claude edits and compiles on the OptiPlex, or on the Windows PC in `C:\dev\agents\`
  (never in Kevin's copies in `C:\dev\`).
- Flashing (ST-Link on the hoverboard boards, USB upload to the ESP32) and bench tests happen
  only on Kevin's Windows PC. **Never attempt to flash or upload** (`pio run -t upload`, `st-flash`,
  OpenOCD, etc.), even if a README shows the command.
- How Kevin flashes on Windows (ST-Link, speed 200, CPUTAPID 0, verify): [docs/notes/flashing.md](docs/notes/flashing.md).

## Safety (stop and ask)
Never change any of these without flagging it clearly and waiting for Kevin's OK:
- motor current limits, speed caps, ramp/brake behavior
- battery / BMS values (cell count, voltage thresholds, low-battery limits, fuse ratings)
- kill-switch logic or timeouts, failsafes, link-loss handling, throttle/brake interlocks

The main limits have `static_assert` locks in `limits.h`, `params.h` and `config.h`. If a lock fails the build, stop and ask; change the value and its lock together only after Kevin's OK.

## Git
- Small commits with clear messages; author = Kevin's GitHub noreply email (global git config).
- Never force-push. Never push without Kevin's OK.
- **The repo is public:** no secrets, tokens, email addresses, phone numbers, addresses or other
  personal data, and no hoverboard firmware binaries or stock backups (see `.gitignore`).
- Generated output (`pcb/*/reports/`, `.pio/`, `build/`) stays out of git.

## Commands
```bash
pcb/check.sh                       # every pcb/*/ with a .kicad_pro
pcb/check.sh ELEC-control-board    # one board
```
Writes `<board>/reports/` (erc/drc .json + .rpt, bom.csv, netlist.net). Prints a summary
table; exits 1 on any error-severity violation or any schematic-parity issue (other warnings don't fail).

## Build (hoverboard firmware, compile only)
Source: `~/dev/rekart-firmware` (our Gen2.x fork), branch `gyroor-ol20180703`. PlatformIO is
installed for kevin via pipx (`~/.local/bin/pio`).
```bash
cd ~/dev/rekart-firmware/HoverBoardGigaDevice
pio run -e genericGD32F103C8 -e genericGD32F130C8   # build only: never add -t upload
```
| Board | Env | Layout | Output |
|---|---|---|---|
| Master (Gyroor, GD32F103, bus id 0) | `genericGD32F103C8` | 2.2.20 sub 1 | `.pio/build/genericGD32F103C8/firmware.bin` |
| Slave (Gyroor, GD32F130, bus id 1) | `genericGD32F130C8` | 2.1.20 sub 1 | `.pio/build/genericGD32F130C8/firmware.bin` |

Layout per chip is chosen in `Inc/config.h`. Copy the `.bin` files to Kevin's PC for flashing.

## Build (ESP32 controller, compile only)
```bash
cd ~/dev/rekart-plans/esp32/controller
pio run -e loadcell -e hall   # build only: never add -t upload
pio run -e bench_regen_off    # BENCH ONLY scrub-pad test build (regen off, 3 mph); never a ride build
make -C host                  # host unit tests + kart sim (g++, no hardware)
```
| Env | Brake build | J8 hardware |
|---|---|---|
| `loadcell` | team kart: 150 kg load cell + HX711 | JP4 1-2 (3V3), R8/C5 not fitted |
| `hall` | published plans: Hall brake trigger | JP4 2-3 (5V), R8 12k + C5 100n fitted |
