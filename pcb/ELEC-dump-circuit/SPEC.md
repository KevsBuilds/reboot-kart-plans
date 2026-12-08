# ELEC-dump-circuit — regen dump (brake chopper) spec

**SAFETY-CRITICAL. Design only (Dec 7, 2026): not built, not bench-tested. Kevin approved the current-sense timer, kept the charger rule, and approved the thermal-model timer (Dec 7, §6, §10). v1 = point-to-point by Jan 9 (§10a).**
KiCad 10 schematic `ELEC-dump-circuit.kicad_sch` (ERC 0 errors / 0 warnings), `BOM.csv`, no PCB layout.
All through-hole except the off-board load resistors and heatsink hardware.

`gen_schematic.py` wrote the schematic and BOM from one parts/nets table (every pin = wire stub + net
label; the exported netlist was checked net-by-net against that table). It is a one-shot: once the
schematic is edited in KiCad, the `.kicad_sch` is the source of truth; do not re-run the script over it.

## 1. What it does
If the pack is disconnected (disconnect switch, fuse, BMS cut-off, loose XT60) while the motors
regen-brake, regen current has nowhere to go but the motor boards' bulk caps: the bus climbs in
milliseconds (e.g. 20 A into 2 mF = 10 V/ms) past the 63 V caps and the board MOSFETs.
This circuit sits across the **board-side bus** (after fuse → disconnect → shunt) and burns the
energy in a resistor whenever the bus is too high.

```
 +BUS ──┬───────────┬──────────── J3 ── RL1 3R 100W ──┐            (RL1 || RL2 = 1.5 ohm, off-board,
        │           │                  RL2 3R 100W ──┤             in a cage on a heatsink plate)
        │       D1 freewheel (K)       ┌─────────────┘
        │           │ (A) ──────── J4 = SW_D ──┬── D2 TVS 68 V ── GND
        │                                      │
   R2 47R fusible                         Q1 IRFP4110 "DUMP SW"  ← U4 TC4422 ← DUMP_CMD
   D3 1N4007                                   │ MID                      ↑
   U1 TL783 → +12V (11.8 V)               Q2 IRFP4110 "DUMP EN"  ← U5 TLC555 latch (normally ON)
   U2 LM4040 → VREF 5.000 V                    │                          ↑ FLOW (current in RL?) via Q5
   U3A: SENSE vs VREF → DUMP_CMD             GND                          heat model (§6)
   U3B: UVLO (Vcc < 9.5 V → Q1, Q2 OFF)
```

| Block | Parts | Job |
|---|---|---|
| Power path | J1–J4, RL1/RL2, Q1, Q2, D1, D2, C1–C3, R1 | 1.5 ohm load switched low-side; Q2 in series = independent kill |
| Supply | R2, D3, U1, R3/R4, C4–C6, D4, D5 | 11.8 V from the bus (works with the ESP32 dead); D5 green = powered |
| Reference | R6, U2, C7 | 5.000 V ±0.1 % |
| OV comparator | U3A, R7/R8/R9, C8, R12, SW1/R11 (TEST), JP1/R10 (BENCH) | ON 43.50 V, OFF 42.50 V |
| UVLO | U3B, R13–R17, Q3, Q4 | Vcc < 9.5 V: Q1 and Q2 forced OFF |
| Gate driver | U4, R18, R19, C10, C11 | ~0.2 µs edges on Q1 |
| Flow detect + latch | Q5, R20–R23, R31, R32, D10, D11, C12, D6, U5, R24, C13, D7, C14, R25, R26 | RL heat model: Q2 OFF and latched at 3.5 s of full dump or > 100 W continuous |
| Indicators / status | D8 yellow DUMP, D9 red LATCHED, Q6, U6/U7 + J5 (optional) | ESP32 outputs optional (no free GPIO now) |
| Test points | TP1–TP13 | BUS, GND ×2, SENSE, VREF, G_SW, G_EN, SW_D, FLOW, TIMER, +12V, DUMP_CMD, UV |

## 2. Context and placeholders
| Item | Value | Status |
|---|---|---|
| Pack | 12S LiFePO4, 40.8 V resting max (arming limit), **43.8 V absolute max** (3.65 V/cell) | given |
| Path | pack → 30 A fuse → disconnect → INA228 shunt → **board-side bus** → 2 motor boards | given |
| Motor board bulk caps | re-capped to **63 V** (capacitance: `C_BUS_BOARDS_UF = TBD`, assumed ~2 mF total below) | placeholder |
| Motor board MOSFET Vds rating | **`V_FET_BOARD = TBD Dec 13`** (read the part marking; must exceed ~49 V, §4) | placeholder |
| Peak regen current, 0.18 g from 8 mph | ~18 A estimate (0.92 kW mechanical × 0.85 / 43.5 V); INA228 measures it Feb 7 | estimate |
| Kart + heaviest rider | 145 kg (320 lb) | from braking sim |

## 3. Thresholds
Comparator U3A: `+` = SENSE (bus divider), `−` = VREF. Output (open collector, pulled up to **VREF**
by R12) is DUMP_CMD: high = dump ON. Hysteresis R9 from DUMP_CMD to SENSE.

- **OFF (falling), DUMP_CMD high = 5.000 V = VREF:** at the threshold SENSE = VREF, so R9 has 0 V across it:
  `V_OFF = VREF × (1 + R7/R8) = 5.000 × (1 + 75.0k/10.0k) = 42.50 V`
- **ON (rising), DUMP_CMD low ≈ 0:** R9 is in parallel with R8:
  `V_ON = VREF × (1 + R7/(R8 || R9)) = 5.000 × (1 + 75.0k/9.7396k) = 43.50 V`
- Pulling DUMP_CMD up to VREF (not Vcc) makes **both thresholds independent of Vcc** (the TL783 is only ±4 %).
- Comparator low level: 0.1 V shifts V_ON by 20 mV (0.05 %); included in the budget.
- C8 1 nF: SENSE time constant 8.6 µs (rejects Q1's switching spikes). Total delay bus-crosses-43.5 → Q1 on
  ≈ 9 µs filter + ~1 µs LM2903 + 0.1 µs TC4422 + 0.2 µs edge ≈ **10–12 µs**; at 18 A into 2 mF (9 V/ms) the
  bus overshoots ~0.1 V → **peak ~43.6 V**.

**Accuracy budget, 0–50 °C (worst case = straight sum):**
| Source | Error on threshold |
|---|---|
| LM4040AIZ-5.0 initial | ±0.10 % |
| LM4040 tempco 100 ppm/°C max × 25 K | ±0.25 % |
| LM2903 offset, ≤ 15 mV over temp / 5 V | ±0.30 % |
| R7/R8 ratio, 0.1 % each × (1 − 0.115) | ±0.18 % |
| R7/R8 TCR 25 ppm/°C, opposite, × 25 K | ±0.11 % |
| R9 0.1 % (enters V_ON only through R8 ∥ R9) | ±0.003 % |
| Comparator low level 0.05–0.2 V | ±0.04 % (V_ON only) |
| **Total worst case** | **±0.98 % (V_ON), ±0.94 % (V_OFF)**: ±0.43 V / ±0.40 V |
| Root-sum-square (realistic) | ±0.45 % |

Meets ±1 % with no trimming, but only just in worst case. The two biggest terms are the reference tempco
and comparator offset; a tighter part (LT1009/LT1004 class reference, or a lower-offset comparator)
would buy margin if the bench shows it is needed.

**Hysteresis 1.0 V** = 115 mV at the comparator input, ~10× any realistic noise, so U3A cannot chatter;
open-collector + positive feedback gives one clean edge per crossing.

### Clean on/off (never linear)
- Q1 is driven only by TC4422 (9 A, rail-to-rail 0 / 11.8 V). DUMP_CMD is digital (0 or 5 V) with hysteresis.
- Edges: R18 22 ohm + IRFP4110 Qgd ~43 nC, Miller plateau ~5 V → turn-on ~(11.8−5)/24 ohm = 0.28 A → ~150 ns,
  turn-off 5/24 ohm = 0.21 A → ~200 ns. **< 1 µs**, and slow enough that di/dt ~150 A/µs keeps
  wiring spikes to ~15 V per 100 nH.
- UVLO (below) holds Q1's gate low whenever Vcc is too low to drive it fully on.
- R19 10k G-S on Q1 and R26 10k on Q2 hold both gates off if any driver is unpowered or missing.

### Chopping (normal operation)
With the pack off and regen current I_R < I_dump, the bus saw-tooths between 42.5 and 43.5 V:
`t_on = C·1V/(I_dump − I_R)`, `t_off = C·1V/I_R`, duty = I_R/I_dump.
Example C = 2 mF, I_R = 18 A, I_dump = 29 A: t_on 182 µs, t_off 111 µs, **~3.4 kHz, duty 62 %**.
With the pack connected and above 42.5 V (see §10 item 1) it chops faster (sag through pack resistance);
switching loss is 0.32 mJ per cycle: 0.9 W at 3 kHz, 6.3 W at 20 kHz, fine on the heatsink.

## 4. Load and power
| Quantity | Value |
|---|---|
| R_load | 2 × 3 ohm (HSC1003R0J) in parallel = 1.5 ohm |
| Current at 43.5 / 42.5 V | 29.0 / 28.3 A (always < the 30 A pack fuse, see §8) |
| Power at 43.5 V | **1.26 kW** total, 631 W per resistor (6.3 × rating) |
| Energy, full stop from 10 mph, 145 kg | ½ m v² = **1.45 kJ** (upper bound; ~1.2 kJ after motor/board losses) |
| Energy, 8 mph (sport) | 0.93 kJ |
| Worst case before the latch trips (3.6 s at 100 %) | 4.5 kJ total, 2.3 kJ per resistor |

**Regen the dump can absorb:** at most V²/R. Above 1.26 kW the bus keeps rising to `V = √(P·R)`:
| Regen electrical power | Bus settles at |
|---|---|
| 0.78 kW (0.18 g from 8 mph, approved cap) | dump chops, bus 42.5–43.6 V |
| 1.6 kW (0.30 g ceiling from 10 mph) | 49 V: under 63 V caps, check vs `V_FET_BOARD` |
| 3 kW (a fault that steps the command to 0, ~77 A/motor) | 67 V: **over the 63 V caps**; firmware ramps must keep preventing this |

**Resistor overload (checked Dec 7, §10):** OK. TE's overload curve allows ~7.6–8.2 × at the 3.3–3.6 s full-dump
trip vs 6.3 × applied, and the thermal-model timer keeps every partial duty inside the curve (§6).
The 100 W rating assumes the resistors are bolted to a heatsink plate (thermal compound); the plate and
cage are in the BOM. Surface temperature can exceed 150 °C after repeated dumps: cage it, keep wiring
off it.

## 5. MOSFETs, SOA, heatsink
Q1 and Q2: **IRFP4110PBFXKMA1** (the plain IRFP4110PBF is last-time-buy/obsolete on DigiKey):
100 V, 180 A (Tc), Rds(on) 4.5 mΩ max at 25 °C, Tj max 175 °C, RθJC 0.4 °C/W, TO-247AC.
100 V vs 43.8 V bus: 2.3 × margin; drain spikes clamped by D2 (1.5KE68A, ≤ ~75 V at the few amps a
spike carries) and D1 (freewheel, clamps the load inductance to bus + 0.7 V).

| Check | Q1 (switch) | Q2 (enable) |
|---|---|---|
| Conduction at 29 A | 29² × 4.5 mΩ × 1.6 (hot) = **6.1 W** | 6.1 W |
| Switching (chopping) | 0.9 W at 3 kHz … 6.3 W at 20 kHz | 0 (static) |
| Operating point when on | Vds ≈ 0.13–0.2 V at 29 A: on the Rds(on) line of the SOA, far below the DC limit | same |
| Transition | ~0.2 µs through ~(22 V, 15 A): inside the 10 µs single-pulse line | latch turn-off through R25 470 ohm: Miller 5 V/470 = 11 mA → ~4 µs, ≈ 0.5 × 43.5 V × 29 A × 6 µs ≈ **4 mJ** once: inside the 10 µs/100 µs pulse lines |
| **3–3.6 s at 29 A** | Fully enhanced, never linear: it is a conduction-loss case (12 W into both), not an SOA case. Junction rise in 3 s ≈ 12 W × (0.4 + ~0.5 pad) ≈ **11 °C** | same |
| Continuous (latch failed too) | 6–12 W: < 50 °C rise on a ≤ 2.5 °C/W heatsink | 6 W |

Confirm the figures against the datasheet's SOA (Safe Operating Area) and transient-thermal plots when the part
arrives. Heatsink ≤ 2.5 °C/W; Q1 tab = SW_D and Q2 tab = MID, so **both need insulator pads + shoulder
washers**. D1 is the isolated FullPak (MBRF20100CTG), so it needs no pad.

## 6. Thermal-model latch (dump enable)
### What it measures, and why not the comparator output
The request was "comparator output ON > 3 s". **That signal can't see a shorted Q1:** a short pulls the
bus down through 1.5 ohm, the bus falls below 42.5 V, and the comparator goes **OFF**, while 27 A keeps flowing
from the pack. So the timer watches **current in the load** instead:

- Q5 senses SW_D (Q1 drain). SW_D ≈ bus (> 6.6 V) = no current → Q5 on → FLOW low.
  SW_D ≈ 0.2 V = current flowing (Q1 on *or shorted*, Q2 on) → Q5 off → **FLOW high**.
- This catches every case that heats RL for a long time: Q1 shorted, U3A stuck high, TC4422 stuck high,
  TEST held, BENCH jumper left on, pack too full (> 42.5 V) for seconds.
- What it cannot catch: dump commanded but no current (Q1/Q2/RL open). That is loss of protection, not
  overheating; the TEST button (§11) is how you find it.

### Math (asymmetric RC = resistor heat model; approved by Kevin Dec 7)
C12 (4.7 µF film, 5 %) stands in for the resistors' temperature: it **heats fast** while current flows and
**cools slowly** when it stops. TLC555 THR trips at 2/3 Vcc = 7.87 V.
- **Heat (FLOW high):** FLOW → D10 → R23 649k → C12; charges toward Vcc − 0.45 V = 11.35 V, τ_c = **3.05 s**.
- **Cool (FLOW low):** C12 → R31 + R32 (2 × 8.06 M = 16.1 M) → D11 → FLOW (0.05 V); discharges toward 0.5 V,
  τ_d = **76 s**.
- **Fast end:** 100 % dump trips in **3.5 s** (3.3–3.6 s over C ±5 %). The brief said 3 s; 3.5 s was chosen so the
  worst single stop stays ≤ 60 % of trip (below). TE's curve still allows 7.6–8.2 × at 3.3–3.6 s vs 6.3 × applied.
- **Slow end:** tuned so continuous dumping above **100 W average (7.9 % duty = TE's 2 × 50 W "Without
  Heatsink" rating)** trips; 7.8 % duty settles exactly at the threshold. The 300 × 200 × 3 mm plate
  (60,000 mm², 30 % of TE's 99,500 mm² standard per resistor) puts the real rating between 50 and 100 W each,
  so the slow end is conservative.

Design, tables and tolerance runs: `calc/timer_tune.py` (re-run after any change to R23, R31/R32, C12).

**Worst single stop, pack DISCONNECTED** (10 mph, 145 kg = 200 lb rider + kart, all braking power to the dump,
+5 % rotating inertia, approved jerk 1.5 g/s; 1.52 kJ). Requirement ≤ 60 % of trip:
| Decel | Stop time | Peak timer, nominal | Worst case (C −5 %, D6 leak 50 nA) | C +5 % |
|---|---|---|---|---|
| 0.30 g (ceiling) | 1.62 s | 47 % | 56 % | 46 % |
| 0.18 g (approved cap) | 2.59 s | 51 % | **59 % (≤ 60 %, pass)** | 49 % |
0.18 g is worse than 0.30 g: longer at ~90 % duty. % = timer voltage / 7.87 V trip level.

**Trip time vs TE overload curve** ([TE/Tyco 1773035 "Power Overload" graph](https://www.farnell.com/datasheets/463742.pdf); per resistor, 631 W at 100 %):
| Avg duty | W per resistor | Trip | Allowed, TE basis (× 100 W, std heatsink) | Allowed, strict (× 50 W, no heatsink) |
|---|---|---|---|---|
| 100 % | 631 | 3.5 s | 784 W OK | 392 W over |
| 90 % | 568 | 3.9 s | 684 W OK | 342 W over |
| 80 % | 505 | 4.4 s | 595 W OK | 297 W over |
| 70 % | 442 | 5.0 s | 499 W OK | 249 W over |
| 60 % | 378 | 5.9 s | 463 W OK | 232 W over |
| 50 % | 315 | 7.2 s | 413 W OK | 206 W over |
| 40 % | 252 | 9.2 s | 334 W OK | 167 W over |
| 30 % | 189 | 12.6 s | 264 W OK | 132 W over |
| 20 % | 126 | 20.4 s | 218 W OK | 109 W over |
| 15 % | 95 | 29.7 s | 191 W OK | 95 W OK |
| 10 % | 63 | 58 s | 162 W OK | 81 W OK |
| 7.9 % | 50 | 159 s | 100 W OK | 50 W OK |
| ≤ 7.8 % | ≤ 49 | never | continuous OK | continuous OK |

How to read the strict column: TE's graph multiplies "the rated power (at 20°C) of the standard HS Series
resistor", i.e. the 100 W heatsink rating. Over seconds the heat sits in the element and former, which is the
same with or without a plate, so the TE basis is the right check for the fast end. The 50 W column is a
worst-case bound only. **No timer setting can pass it** without breaking the ≤ 60 % stop rule: one full dump
is 6.3 × 50 W. Passing it too would take more resistor mass, e.g. 4 × HSC1005R6J (5.6 ohm, 1.4 ohm total,
338 W each = 6.8 × 50 W vs ~7.8 × allowed at 3.5 s). Not proposed; noted.

**Repeated full 0.18 g stops from 10 mph, pack disconnected:** every 30 s (51 W avg) never trips; every 20 s
(76 W) trips at stop 11; every 15 s (101 W) at stop 5; every 8–12 s at stop 4. Normal riding has the pack
connected, so the dump only sees spikes.

### Latch
TLC555 (CMOS, rail-to-rail OUT) used as a set/reset flip-flop:
- **SET (Q2 ON):** at power-up TRIG is held low by C13 (R24 100k × 1 µF → ~40 ms below 1/3 Vcc) → OUT high.
  TRIG wins over THR while it is low.
- **RESET (Q2 OFF, latched):** TIMER > 2/3 Vcc → OUT low. TRIG stays high, so it stays low until power is
  removed. DIS (pin 7) sinks at the same time → D9 red LATCHED (+ U7 → DUMP_LATCHED).
- **Reset = power cycle:** D6/D7 empty C12/C13 into the collapsing +12 V rail, so the next power-up is a clean
  SET. If C12 is still charged (power cycled within seconds of a trip), it re-latches: wait until the green
  LED has been off for 10 s.
- **D6 leakage** (reverse-biased, +12V → TIMER) raises C12's resting level by leak × 16 M: 25 nA (1N4148 max
  at 25 °C) = +0.4 V, 50 nA = +0.8 V (included in the worst-case stop). Keep the TIMER node clean.
- Q2 OFF interrupts the current even if Q1 is shorted; R1 10k holds MID at 0 V so Q1's gate-source stays
  sane while Q2 is off.

### Why a fuse can't do this job
1. **Same current, healthy or failed.** The resistor sets the current: 29 A during a legitimate dump and
   27–29 A with a shorted Q1. A fuse only knows current and I²t; it cannot tell "dumping for 1 s" from
   "dumping forever".
2. **The pack fuse never sees it as a fault.** 29 A is below the 30 A fuse rating, so a shorted Q1 drains the
   pack through RL indefinitely: 1.3 kW into 200 W of resistors, fire in minutes.
3. **A smaller fuse in the dump path** (e.g. 10–15 A slow-blow) would either blow during normal 2–3 s
   stops (each stop is ~29 A pulses for seconds) or, sized to survive them, still pass a continuous fault
   for tens of seconds. And when it blows it silently removes the overvoltage protection, without
   any indication, and is not resettable.
4. **With the pack disconnected** (the case this circuit exists for) there is no fuse in the circuit at all;
   the source is the motors.
5. The failure is **thermal and time-based** (resistor energy), so the protection has to be a timer on
   current flow. That is what Q2 + U5 do, and it reports itself (LATCHED LED/output) and resets on power cycle.

## 7. Supply, power-up, power-down, brown-out
- R2 47 ohm **fusible** → D3 1N4007 (reverse protection) → U1 **TL783** (125 V input, so it survives a bus
  runaway to 63 V+) → +12V = 1.27 × (1 + 680/82) = **11.8 V** (±4 %).
  R3 82 ohm draws 15.5 mA = TL783 minimum load. Load ~22 mA idle, ~37 mA max (both LEDs + 20 kHz gate drive).
  U1 dissipation 0.65 W idle, 1.1 W max at 43.8 V: clip-on heatsink (tab = +12V; must touch nothing else).
- D4 1.5KE16A clamps +12V ≤ ~17 V (TLC555 abs max 18 V). If U1 fails short (43 V on +12V), D4 + R2
  conduct ~0.6 A, **R2 fuses open → Vcc = 0 → both gates pulled off (R19, R26) → dump dead, green LED
  off.** Safe-off, but unprotected: the pre-ride check catches it.
- Idle drain ~0.9 W from the pack while the disconnect is closed; open the disconnect when parked.

**UVLO** (U3B): `−` = Vcc/2 (R13/R14), `+` = VREF via R15 100k, hysteresis R16 2.0 M from UV (pulled up to
Vcc). UV high = undervoltage → Q3 pulls DUMP_CMD low (Q1 off), Q4 pulls G_EN low (Q2 off).
`Vcc_fall = 5 × 2.0M/2.1M / 0.5 = 9.52 V`, `Vcc_rise = 5 × 2.0M / (0.5 × 2.1M − 0.1M) = 10.53 V`
(1.0 V hysteresis; nominal 11.8 V, min ~11.3 V). Below ~5.4 V the LM4040 drops out and VREF ≈ Vcc, which still
reads as undervoltage (`+` > Vcc/2), so the failure direction is OFF.

| Condition | Q1 (switch) | Q2 (enable) | LEDs |
|---|---|---|---|
| Bus 0 → ~13 V (Vcc < 10.5 V) | OFF: UV forces DUMP_CMD low; R19 holds gate below Vcc ≤ 2 V | OFF (Q4 / R26) | green rising, others off |
| Vcc > 10.5 V, bus < 43.5 V | OFF (comparator low) | **ON** (555 SET at power-up) | green |
| Bus ≥ 43.5 V (or pack too full at connect) | chops / ON | ON | green + yellow |
| Brown-out: Vcc falls < 9.5 V for any reason | **OFF** within ~1 µs | **OFF** | — |
| Vcc 2–5 V | gate drive ≤ Vcc, DUMP_CMD held low by U3A + Q3 | OFF | — |
| Vcc < 2 V | no drive possible (gate ≤ 2 V, below IRFP4110 Vth min 2 V) | same | dark |
| Power-down | Q1 off at 9.5 V; C12/C13 dump through D6/D7 | off | |

**Never half-on:** Q1's gate is only ever 0 V or the full TC4422 swing (≥ 10.5 V, guaranteed by UVLO).
Q2's gate comes from the TLC555 (rail-to-rail) and is forced low under UV.

## 8. Status, indicators, test points
- **D8 yellow DUMP:** lit while current flows in RL (FLOW, not the command), so it proves the whole path
  (comparator → driver → Q1 → Q2 → RL) works.
- **D9 red LATCHED:** Q2 latched off; dump disabled until power cycle.
- **D5 green PWR:** dump circuit powered. Must be on before every ride.
- **Optional ESP32 outputs** (no free GPIO now): U6/U7 PC817 in series with D8/D9; J5 = DUMP_ACTIVE,
  DUMP_LATCHED, ESP_GND (isolated; collectors need pull-ups to 3V3 on the ESP32 side, active low).
  If U6/U7 are not fitted, fit the wire links R28/R30 or the LED will not light.
  Suggested firmware use later: refuse to arm when DUMP_LATCHED; log DUMP_ACTIVE with `pk=`.
- Test points: TP1 BUS, TP2/TP12 GND, TP3 SENSE, TP4 VREF, TP5 G_SW, TP6 G_EN, TP7 SW_D, TP8 FLOW,
  TP9 TIMER (649k / 16 M source: a 10 M probe changes both heat and cool rates; time the latch with TP8 → TP6 instead),
  TP10 +12V, TP11 DUMP_CMD, TP13 UV.

## 9. Failure modes
| Failure | Effect | Detected / handled by | End state |
|---|---|---|---|
| U3A comparator stuck **high** | Q1 on continuously | FLOW high → latch in ~3.5 s | Q2 latched OFF, red LED; no OV protection until fixed |
| U3A stuck **low** / R7 open / U4 dead | no dump | **not** by hardware; TEST button (no yellow LED), ESP32 `pk=` > 43.5 V flag | silent loss: pre-ride TEST required |
| R8 open | SENSE = bus → dump on | latch ~3.5 s | latched, red |
| Q1 shorted D-S | 27–29 A from pack (comparator goes OFF!) | FLOW → latch ~3.5 s; this is why the timer watches current | Q2 OFF, red |
| Q1 shorted G-D-S | as above; after Q2 opens, the bus back-feeds U4 via R18 | D4 clamps +12V; if it fails short, R18/R2 burn open → Vcc 0 → R26 holds Q2 OFF | safe-off, dark |
| Q1 open / RL open | no dump | TEST button (no yellow LED, no current on INA228) | silent loss until TEST |
| Q2 shorted | latch can't interrupt | only matters with a second fault (Q1 short): then no hardware stop. TEST-hold must show red LED **and current stops** | pre-ride TEST |
| Q2 open | no dump | TEST button | silent loss until TEST |
| Timer/555 fails, Q2 stays ON | no heat-model protection | TEST hold 5 s must latch | pre-ride TEST |
| D10 or R23 open | C12 never heats: never latches | TEST hold 5 s | pre-ride TEST |
| D11 / R31 / R32 open | C12 never cools: latches after a few stops in total | visible (nuisance latch) | safe |
| R31/R32 leakage path (flux, moisture) to GND | C12 cools faster: slow end trips later | bench step 8b | clean + coat the TIMER node |
| 555 fails with OUT low | Q2 OFF: no dump | red LED (DIS low) / TEST | visible |
| C12 open | THR follows CHG: latches on the first full-duty pulse | visible (nuisance latch) | safe |
| C12 shorted / leaky | never latches | TEST hold | pre-ride TEST |
| Supply brown-out (U1 foldback, bus sag) | Vcc < 9.5 V | UVLO: Q1, Q2 OFF | safe-off; returns when Vcc > 10.5 V |
| U1 fails short (bus on +12V) | 43 V on logic | D4 clamps, R2 fuses | safe-off, dark green LED |
| LM4040 open | VREF ≈ Vcc: V_ON ≈ 100 V, and U3B reads undervoltage | Q1/Q2 forced off; TEST gives no yellow LED (SENSE 9.4 V < VREF) | silent until TEST; TP4 ≠ 5.00 V |
| LM4040 short | VREF 0 → dump always on | latch ~3.5 s | latched, red |
| D1 open | load-inductance spike on Q1 drain | D2 clamps, Q1 avalanche-rated | degraded |
| Bus runaway (regen > 1.26 kW, pack off) | bus > 43.5 despite dump | none possible here; firmware ramps + `pk=` flag | see §4 table |
| BENCH jumper left on | dump on at 26 V: pack is dumped | latch ~3.5 s, red LED at power-up | visible, must remove |
| Reverse-polarity bus | D3 protects logic; Q1/Q2 body diodes + D1 conduct → 30 A fuse blows | fuse | — |

Single faults that remove protection without any indication (comparator/driver stuck low, Q1/Q2/RL open,
reference open, timer cap shorted) are all caught by the pre-ride TEST (§11). Reference *drift* is not:
check TP4 = 5.000 V ±5 mV at each service.

## 10. Decisions and open items
**Decided by Kevin, Dec 7:**
- **Timer on load current (SW_D low), not the comparator output: approved** (§6).
- **Charger rule unchanged.** The charger is stopped at ~41.0 V (read while charging; rests ~40.5 V) and
  arming is blocked above 40.8 V. 43.8 V only happens if the charger is left on; then the dump fires when the
  disconnect closes and latches after ~3.5 s (fails safe). Checklist item 1 (measure the pack before closing
  the disconnect) covers it.
- Regen into a connected, nearly full pack can still cross 43.5 V while braking; the dump then shares the
  regen (intended). The Feb 7 INA228 `pk=` log shows how often.

**Before ordering (by Dec 18):**
1. **HSC100 short-time overload: checked Dec 7, OK; timer gap found and fixed (§6).**
   Source: TE/Tyco "Aluminium Housed Power Resistors Type HS Series", Literature No. 1773035 (issued 11-05),
   [https://www.farnell.com/datasheets/463742.pdf](https://www.farnell.com/datasheets/463742.pdf).
   - Rating: HSC100 = "100" W "Dissipation @ 25°C with Heatsink", "50" W "Without Heatsink";
     "Standard Heatsink - Area (mm2): 99500", "Thickness (mm): 3" (aluminium, ~315 × 315 mm **per resistor**).
     "The use of proprietary heat sink compound ... is recommended"; "up rating is not recommended".
   - No single "short-time overload" figure. The "Power Overload" graph "indicates the amount that the rated
     power (at 20°C) of the standard HS Series resistor may be increased for overloads of 100mS to 60S".
     Read from the graph: ~25 × at 1 s, ~13 × at 2 s, **~9 × at 3 s**, ~6.5 × at 4 s, ~5 × at 5 s, ~3 × at 10 s,
     ~1.6 × at 60 s.
   - Our worst case: 631 W per resistor (6.3 ×) until the latch trips at 3.3–3.6 s, where the curve allows
     ~7.6–8.2 ×: **margin ≥ 1.2 ×. OK; 2 × HSC1003R0J stays.**
     A normal stop (~1.45 kJ total, ≤ 0.73 kJ per resistor over ~2.5 s at falling duty) is well inside.
   - The "Pulse Energy HSC100" graph reads only ~330–350 J at 3 ohm, but the sheet gives no pulse length.
     Against the overload curve (≥ 2.5 kJ in 1 s) it can only mean a very short (sub-100 ms) pulse; our events
     last seconds, so the overload curve governs. Treat that as an assumption to confirm with TE if possible.
   - Gap found Dec 7 (old symmetric 2.71 s timer never tripped at ≤ 66 % duty, ~830 W into 200 W of
     resistors): **fixed** with the thermal-model timer, approved by Kevin Dec 7 (§6 tables).
   - **Heatsink (decided Dec 7):** separate ~300 × 200 × 3 mm aluminum plate (not the battery tray), thermal
     compound under both resistors. TE's standard is 99,500 mm² × 3 mm *per resistor*; this plate is ~30 % of
     that, so the slow end of the timer is tuned to the 2 × 50 W no-heatsink rating (§6).
   - Fallback not needed. If it were: TE lists no 6 ohm HSC100 on DigiKey (HSC1006R0J not found); nearest
     are HSC1005R6J (4 × → 1.4 ohm, 31 A) and HSC1006R8J (4 × → 1.7 ohm, 25.6 A; not stocked, 20-week lead).
2. **LM4040 TO-92 pinout: checked Dec 7, matches. No schematic change.**
   Source: TI SNOS633N (LM4040-N, Aug 2025), Table 4-1 Pin Functions, "Figure 4-2 LP Package 3-Pin TO-92
   Bottom View", [https://www.ti.com/document-viewer/LM4040-N/datasheet/GUID-C2D94903-D4F5-4403-A177-28566CD96ADB](https://www.ti.com/document-viewer/LM4040-N/datasheet/GUID-C2D94903-D4F5-4403-A177-28566CD96ADB).
   TI: Cathode = TO-92 pin **2**, Anode = TO-92 pin **3**, pin **1** = "Must float or connect to anode".
   Ours: U2 symbol pin 2 (K) = VREF, pin 3 (A) = GND, pin 1 not on the symbol (floats); footprint
   `TO-92_Inline` pads 1-2-3 = package pins 1-2-3. **Match.**
   Notes: (a) TI's figure is a **bottom view**: wire it by pin number, not by eye. (b) TI recommends tying pin 1
   to the anode in high-EMI / switching designs: **done Dec 7.** U2 now uses the project symbol
   `ELEC-dump-circuit:LM4040LP-5_P1A` (stock LM4040LP-5 + pin 1 "A*"), pin 1 wired to GND; on the perfboard,
   solder pin 1 to GND next to pin 3. (c) TI's LM4040 (A–D grade) datasheet SLOS456
   uses the same TO-92 numbering; the orderable "LM4040AIZ-5.0/NOPB" listing is on TI's LM4040-N
   product page (the SNOS633 pin section lists no orderable PNs).
3. Every "verify in cart" DigiKey PN in BOM.csv; prices are Dec 7 search snapshots.

**Dec 13:** read the motor boards' MOSFET part numbers → `V_FET_BOARD`. With the pack disconnected and
regen at the 0.30 g ceiling the bus can reach **~49 V** (§4), so those FETs must be rated above that.
Board bus capacitance is still a placeholder (§2).

## 10a. Build plan and budget
- **v1 = point-to-point by Jan 9** (not a PCB): Q1, Q2, D1 on the FET heatsink (Q1/Q2 on insulator pads); RL1/RL2
  on a separate ~300 × 200 × 3 mm aluminum plate (offcut from Jeff, not the battery tray) with thermal compound, 12 AWG + M4 ring lugs for the 29 A path, logic on perfboard.
  Keep the §12 rules: short twisted 29 A loop, C2/C3 at Q1/Q2, star ground near J2, short SENSE wiring.
- **Perfboard notes:** U2 LM4040 TO-92 is pin 1 = tie to GND, 2 = cathode (VREF), 3 = anode (GND); TI's drawing
  is a **bottom view**, so check by pin number with a DMM (diode test: anode → cathode ~0.7 V forward) before
  power-up. TIMER node (C12, R23, R31, U5 pin 6, D6): wash off flux with IPA and keep it clear of other traces;
  16 MΩ is sensitive to leakage. Mount C12 flat and glue it down.
- PCB optional, can ride along with the Feb 15 PCBWay order.
- **Built and bench-tested (§11) before anything goes faster than walking pace.**
- Cost ≈ **$112** (Dec 7 snapshots). Heatsink plate + cage from offcuts and no optos (U6/U7/J5; fit R28/R30
  links) → **~$80**. Ask the teacher about class budget for safety hardware. C4 over $400: cut outlet and
  telemetry first, then TF-Luna; the dump circuit stays.

## 11. Bench test (Eventek 30 V max)
**Gear:** Eventek, 2-channel scope (10× probes, ground springs), DMM, a **bench load** of 10–15 ohm ≥ 50 W
in place of RL (≤ 3 A at 30 V, so the Eventek's current limit isn't hit), the real RL1/RL2 for step 6 only,
a 4700 µF+ 63 V capacitor (or the motor boards' bulk caps) for step 5. Safety glasses; nothing touches RL.

**JP1 BENCH** puts R10 91k in parallel with R7 → V_ON 26.10 V / V_OFF 25.56 V (same reference, same
comparator, only the divider ratio changes). **Remove JP1's shunt after testing.**

| # | Setup | Do | Pass |
|---|---|---|---|
| 1 | First power-up: JP1 open, bench load, Eventek CC 0.5 A | Ramp 0 → 30 V slowly | TP10 = 11.8 V ±4 % above ~15 V bus; TP4 = **5.000 V ±5 mV**; green LED; TP11 low; TP6 high (Q2 on) once TP13 drops (Vcc > 10.5 V) |
| 2 | Scope CH1 TP5 (G_SW), CH2 TP10 (+12V), trigger single | Ramp Eventek 0 → 30 → 0 V over ~10 s, **hold SW1 the whole time** | G_SW stays **< 0.5 V** until Vcc > 10.5 V, then one clean edge to ~11.8 V; on the way down one clean falling edge at Vcc ≈ 9.5 V. No partial levels (UVLO / never-half-on). The 3 s latch trips during this test: power-cycle afterwards |
| 3 | JP1 **on**, bench load, CC 3 A; CH1 TP1 (bus), CH2 TP5 | Ramp 24 → 27 V slowly | G_SW rises at **26.10 V ±1.5 %** (25.7–26.5; R10 is a 1 % part), falls at **25.56 V ±1.5 %** when ramped down; hysteresis 0.54 V. Edge 10–90 % **< 1 µs** (expect ~0.2 µs) |
| 4 | same, bus 27 V | Measure DUMP rise/fall delay (TP3 crossing VREF → TP5) | < 15 µs; yellow LED on while above V_ON |
| 5 | JP1 on, cap bank on the bus, Eventek CC 1 A through a 10 ohm series resistor, bench load | Set 29 V. Dump chops: CH1 TP1 AC-coupled, CH2 TP5 | Saw-tooth 25.56 ↔ 26.10 V, clean square gate, no bursts or ringing at the edges > 5 V on TP7 |
| 6 | **Latch, simulated stuck comparator (fast end):** JP1 open, bench load, 30 V | Hold SW1 (TEST). CH1 TP8 (FLOW), CH2 TP6 (G_EN) | Yellow on; G_EN falls **3.3–3.6 s** after FLOW rises; red on, yellow off; releasing SW1 changes nothing; only power cycle (green off ≥ 10 s) clears it |
| 7 | **Latch, simulated shorted Q1:** power off, wire jumper Q1 drain–source, bench load | Power on at 30 V | Current flows (yellow), comparator is low (TP11 low): G_EN falls at ~3 s, current stops (TP7 = bus). Remove jumper |
| 8 | **Normal stops don't latch:** JP1 on, cap bank + Eventek as step 5 | Hold the bus in chopping for 2 s, release, wait 30 s, repeat 5 × | No latch |
| 8b | **Slow end:** bench load, JP1 open, TEST pulsed by hand ~1 s every 10 s (10 % duty) | Time to latch | latches in ~1 min (model: 58 s at 10 %); after a trip, power off ≥ 10 s clears it |
| 9 | **Brown-out:** JP1 on, 27 V (dumping), CH1 TP5, CH2 TP10 | Drop Eventek to 10 V quickly, then back | G_SW goes fully low as Vcc < 9.5 V, no linear level; Q1 stays cool |
| 10 | **Full current with the real RL**, on the kart: pack connected, JP1 open, INA228 logging | Press TEST 1 s | ~26 A (40 V / 1.5 ohm) for 1 s, yellow on; RL warm. Hold 5 s: red, current stops; power cycle clears |
| 11 | **Real thresholds without 43.5 V** (optional, careful): pack in series with the floating Eventek (its − to pack +), Eventek CC 0.5 A, 10 ohm 25 W in series | Raise Eventek 0 → 5 V | Dump turns on at **43.50 V ±1 %** (43.07–43.94) and off at 42.50 V ±1 %. Confirm first that the Eventek output is floating (not earthed). Stop if anything gets hot |
| 12 | After every bench session | Remove JP1 shunt; TP4 = 5.000 V | — |

Record measured V_ON / V_OFF, edge times and the latch time in `docs/` (test data).

### Pre-ride check (once per ride day)
Green PWR on → press **TEST** ~1 s: yellow DUMP on and INA228 shows ~26 A → release. Every ~10 rides (and
after any repair): hold TEST 5 s → red LATCHED and current stops → power cycle. Anything else: don't ride.

## 12. Layout notes (for the later PCB)
- 29 A path (J1 → C1–C3 → J3; J4 → Q1 → Q2 → J2) on 2 oz copper ≥ 8 mm wide both sides, or soldered
  14 AWG bus wire along the traces; keep that loop small, with C2/C3 within 2 cm of Q1/Q2.
- J1–J4: M4 ring lugs through plated pads (no PCB terminal block is rated for 29 A at a hand-solder pitch).
- Q1, Q2, D1 in a row at the board edge onto one heatsink; Q1/Q2 on insulator pads.
- Star ground: the logic GND (U3, U2, R8, R14, C12) joins power GND at one point near J2; R7/R8 and C8
  right at U3, SENSE trace short and away from SW_D.
- D2 directly drain-to-source of the Q1/Q2 stack; U4 + C11 within 1 cm of each other, short gate loop.
- Mark JP1 "BENCH ONLY" and SW1 "TEST" on the silkscreen.
