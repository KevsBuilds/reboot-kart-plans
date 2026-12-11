# ELEC-dump-circuit — regen dump (brake chopper) spec

> **DROPPED Dec 10, 2026:** replaced by 2x VESC 75100 (100 V parts) + ESP32 regen taper. Kept for reference.

**SAFETY-CRITICAL. Design only: not built, not bench-tested. Rev B2 safety values approved by Kevin Dec 8. Rev B (Dec 8, 2026) = rev A (Dec 7, approved:
current-sense timer, charger rule, thermal-model timer) + the fixes from the Gemini review (§13). Rev B2 (Dec 8) = second review + Kevin-approved cost cuts (§13b).**
KiCad 10 schematic `ELEC-dump-circuit.kicad_sch` (ERC 0 errors / 0 warnings), `BOM.csv`, no PCB layout.
All through-hole except the off-board load resistors and heatsink hardware.

`gen_schematic.py` wrote the schematic and BOM from one parts/nets table (every pin = wire stub + net
label; the exported netlist was checked pin-by-pin against that table: 199 on-board pins, 0 mismatches).
It is a one-shot: once the schematic is edited in KiCad, the `.kicad_sch` is the source of truth; do not
re-run the script over it. Math: `calc/timer_tune.py` (timer, leakage, overload), `calc/chatter.py` (turn-on dip).

## 1. What it does
If the pack is disconnected (disconnect switch, fuse, BMS cut-off, loose XT60) while the motors
regen-brake, regen current has nowhere to go but the motor boards' bulk caps: the bus climbs in
milliseconds (e.g. 20 A into 2 mF = 10 V/ms) past the 63 V caps and the board MOSFETs.
This circuit sits across the **board-side bus** (after fuse → disconnect → shunt) and burns the
energy in a resistor whenever the bus is too high.

```
 +BUS ──┬──────┬────────────┬──── TB1-3 ── RL1..RL4 4 × 5R6 100W ──┐  (1.4 ohm, off-board,
        │  D12 TVS 56 V     │                                       │   in a cage on a plate)
        │      │       D1 freewheel (K)    ┌────────────────────────┘
        │     GND           │ (A) ─── TB1-4 = SW_D ──┬── D2 TVS 68 V ── GND
        │                                            │
   R2 47R fusible                            Q1 IRFP4110 "DUMP SW" ← R18 fusible ← U4 MCP1407 ← DUMP_CMD
   D3 1N4007                                         │ MID   (D13 16 V G-S)                ↑
   U1 TL783 → +12V (11.8 V)                  Q2 IRFP4110 "DUMP EN" ← U5 TLC555 latch (normally ON)
   U2 LM4040 → VREF 5.000 V                          │       (D14 16 V G-S)       ↑ FLOW via Q5, heat model (§6)
   U3A: SENSE (Kelvin, J6) vs VREF                  GND                          ↑ SET at UVLO release (Q7)
   U3B: UVLO (Vcc < 9.5 V → Q1, Q2 OFF)
```
Q1/Q2/D1 share one heatsink that **floats** on nylon standoffs (§5).

| Block | Parts | Job |
|---|---|---|
| Power path | TB1 (J1–J4), RL1–RL4, Q1, Q2, D1, D2, D12, C1–C3, R1 | 1.4 ohm load switched low-side; Q2 in series = independent kill |
| Supply | R2, D3, U1, R3/R4, C4–C6, D4, D5 | 11.8 V from the bus (works with the ESP32 dead); D5 green = powered |
| Reference | R6, U2, C7 | 5.000 V ±0.1 % |
| OV comparator | U3A, R7/R8/R9, R34, J6, C8, R12, SW1/R11 (TEST), JP1/R10 (BENCH) | ON 43.47 V, OFF 41.60 V, sensed at the motor-board caps |
| UVLO | U3B, R13–R17, Q3, Q4 | Vcc < 9.5 V: Q1 and Q2 forced OFF |
| Gate drive | U4, R18 (fusible), R19, D13, C10, C11; R25, R26, D14 | ~0.2 µs edges on Q1; G-S clamps on both FETs |
| Flow detect + latch | Q5, R20–R23, R31, D10, D11, C12, D6, U5, R24, C13, Q7, R33, D7, C14 | RL heat model: Q2 OFF and latched at 3.4 s of full dump or > ~190 W continuous |
| Indicators / status | D8 yellow DUMP, D9 red LATCHED, J7 + R35/R36 dash LATCHED LED, Q6 | trips are visible on the dash |
| Test points | TP1–TP13 = bare tinned-wire loops (no Keystone parts) | BUS, GND ×2, SENSE, VREF, G_SW, G_EN, SW_D, FLOW, TIMER, +12V, DUMP_CMD, UV |

## 2. Context and placeholders
| Item | Value | Status |
|---|---|---|
| Pack | 12S LiFePO4, 40.8 V resting max (arming limit), **43.8 V absolute max** (3.65 V/cell) | given |
| Path | pack → 30 A fuse → disconnect → INA228 shunt → **board-side bus** → 2 motor boards | given |
| Motor board bulk caps | re-capped to **63 V** (capacitance: `C_BUS_BOARDS_UF = TBD`, assumed ~2 mF / 15 mΩ total below) | placeholder |
| Motor board MOSFET Vds rating | **`V_FET_BOARD = TBD Dec 13`** (read the part marking; must exceed ~49 V, §4) | placeholder |
| Peak regen current, 0.18 g from 8 mph | ~18 A estimate (0.92 kW mechanical × 0.85 / 43.5 V); INA228 measures it Feb 7 | estimate |
| Kart + heaviest rider | 145 kg (320 lb) | from braking sim |
| Frame | bonded to battery negative (GND) | given |

## 3. Thresholds
Comparator U3A: `+` = SENSE (bus divider), `−` = VREF. Output (open collector, pulled up to **VREF**
by R12) is DUMP_CMD: high = dump ON. Hysteresis R9 from DUMP_CMD to SENSE.
R7's top end is **BUS_K**: a Kelvin wire (J6) from the motor-board bulk-cap + terminal (§3a).

- **OFF (falling), DUMP_CMD high = 5.000 V = VREF:** at the threshold SENSE = VREF, so R9 has 0 V across it:
  `V_OFF = VREF × (1 + R7/R8) = 5.000 × (1 + 73.2k/10.0k) = 41.60 V`
- **ON (rising), DUMP_CMD low ≈ 0:** R9 is in parallel with R8:
  `V_ON = VREF × (1 + R7/(R8 || R9)) = 5.000 × (1 + 73.2k/9.5146k) = 43.47 V`
- **Hysteresis 1.87 V** (rev A: 1.0 V; widened for §3a). V_OFF stays 0.6 V above the charger stop (41.0 V)
  and 0.8 V above the 40.8 V arming limit, so a connected, healthy pack is never dumped below its resting voltage.
- Pulling DUMP_CMD up to VREF (not Vcc) makes **both thresholds independent of Vcc** (the TL783 is only ±4 %).
- Comparator low level: 0.1 V shifts V_ON by 37 mV (0.09 %); included in the budget.
- C8 1 nF: SENSE time constant 8.4 µs (rejects Q1's switching spikes). Total delay bus-crosses-43.47 → Q1 on
  ≈ 9 µs filter + ~1 µs LM2903 + 0.1 µs MCP1407 + 0.2 µs edge ≈ **10–12 µs**; at 18 A into 2 mF (9 V/ms) the
  bus overshoots ~0.1 V → **peak ~43.6 V**.

**Accuracy budget, 0–50 °C (worst case = straight sum):**
| Source | Error on threshold |
|---|---|
| LM4040AIZ-5.0 initial | ±0.10 % |
| LM4040 tempco 100 ppm/°C max × 25 K | ±0.25 % |
| LM2903 offset, ≤ 15 mV over temp / 5 V | ±0.30 % |
| R7/R8 ratio, 0.1 % each × (1 − 0.120) | ±0.18 % |
| R7/R8 TCR 25 ppm/°C, opposite, × 25 K | ±0.11 % |
| R9 0.1 % (enters V_ON only through R8 ∥ R9) | ±0.005 % |
| R34 100 Ω in series with R7 (only if the J6 wire is broken) | +0.14 % |
| Comparator low level 0.05–0.2 V | ±0.06 % (V_ON only) |
| **Total worst case (J6 intact)** | **±1.00 % (V_ON), ±0.94 % (V_OFF)**: ±0.43 V / ±0.39 V |
| Root-sum-square (realistic) | ±0.45 % |

Meets ±1 % with no trimming, but only just in worst case. The two biggest terms are the reference tempco
and comparator offset; a tighter part (LT1009/LT1004 class reference, or a lower-offset comparator)
would buy margin if the bench shows it is needed.

### 3a. Turn-on dip and chatter (review item 5; `calc/chatter.py`)
When Q1 switches 31 A on, the dump's local bus dips (C1 ESR, wiring R and L) while the motor-board caps have
barely moved. If SENSE sees that dip filtered by 8.4 µs and it exceeds the hysteresis, U3A turns off early:
burst-chopping at the wiring's time constant instead of at the cap voltage. Model: 2 mF / 15 mΩ motor caps,
regen 18 A, wiring R split + / −, ~0.5 µH per metre, C1 ESR 60 mΩ (20 °C) and 170 mΩ (cold).

| Wiring R (both leads) | Parasitic dip, local sense (rev A) | vs 1.0 V | Parasitic dip, Kelvin + (rev B) | vs 1.87 V |
|---|---|---|---|---|
| 5 mΩ (30 cm 12 AWG pair) | 0.84–1.00 V | **marginal** | 0.20–0.22 V | +1.65 V margin |
| 10 mΩ | 1.34–1.62 V | **chatters** | 0.29–0.33 V | +1.54 V |
| 35 mΩ | 2.93–3.21 V | **chatters** | 0.69–0.81 V | +1.06 V |
| 50 mΩ | 3.63–3.78 V | **chatters** | 0.93–1.07 V | +0.80 V (1.07 V would chatter at rev A's 1.0 V) |

Fix (both needed at 50 mΩ): **Kelvin-sense the + side** at the motor-board caps (J6 → BUS_K → R7) and **1.87 V
hysteresis**. The − side can't be Kelvin-sensed simply (the logic GND is also Q2's source and the driver ground),
so keep the GND lead short and fat: half the wiring drop still counts. **R34 100 Ω** from local +BUS to BUS_K:
if the J6 wire breaks, the comparator falls back to local sensing (+0.06 V, and chatter can return) instead
of losing protection. A speed-up cap across R7 (the review's other suggestion) was **not** added: it couples
the fast local dip *into* SENSE and makes this worse.

### Clean on/off (never linear)
- Q1 is driven only by U4 **MCP1407-E/P** (6 A non-inverting, rail-to-rail 0 / 11.8 V; rev B: TC4422, §13b). DUMP_CMD is digital (0 or 5 V) with hysteresis.
- Edges: R18 22 ohm + IRFP4110 Qgd ~43 nC, Miller plateau ~5 V → turn-on (11.8−5)/(22 + 2.8 ohm R_OH max) = 0.27 A → ~160 ns,
  turn-off 5/(22 + 2.5 ohm R_OL max) = 0.20 A → ~210 ns (TC4422: 150/200 ns; R18 dominates either way). **< 1 µs**, and slow enough that di/dt ~150 A/µs keeps
  wiring spikes to ~15 V per 100 nH.
- UVLO (below) holds Q1's gate low whenever Vcc is too low to drive it fully on.
- R19 10k G-S on Q1 and R26 10k on Q2 hold both gates off if any driver is unpowered or missing.

### Chopping (normal operation)
With the pack off and regen current I_R < I_dump, the bus saw-tooths between 41.6 and 43.47 V:
`t_on = C·1.87V/(I_dump − I_R)`, `t_off = C·1.87V/I_R`, duty = I_R/I_dump.
Example C = 2 mF, I_R = 18 A, I_dump ≈ 30.4 A: t_on 302 µs, t_off 208 µs, **~2.0 kHz, duty 59 %**.
With the pack connected and above 41.6 V (see §10 item 1) it chops faster (sag through pack resistance);
switching loss is ~0.34 mJ per cycle: 0.7 W at 2 kHz, 6.8 W at 20 kHz, fine on the heatsink.

## 4. Load and power
| Quantity | Value |
|---|---|
| R_load | 4 × 5.6 ohm (HSC1005R6J) in parallel = **1.4 ohm** (rev A: 2 × 3 ohm, §13 item 6) |
| Current at 43.47 / 41.6 V | 31.0 / 29.7 A |
| Power at 43.5 V | **1.35 kW** total, 338 W per resistor (3.4 × the 100 W rating, 6.8 × the 50 W no-heatsink rating) |
| Energy, full stop from 10 mph, 145 kg | ½ m v² = **1.45 kJ** (upper bound; ~1.2 kJ after motor/board losses) |
| Energy, 8 mph (sport) | 0.93 kJ |
| Worst case before the latch trips (3.4 s at 100 %) | 4.6 kJ total, **1.15 kJ per resistor** (rev A: 2.2 kJ) |

Fuse: with the pack connected the bus is ≤ 41 V (charger rule), so a shorted Q1 draws ≤ 29.3 A through the 30 A fuse
until the latch opens Q2 (3.4 s). Only an overcharged pack (43.8 V) gives 31.3 A for 3.4 s: far inside any
30 A fuse's time curve. The fuse is not the protection here (§6).

**Regen the dump can absorb:** at most V²/R. Above 1.35 kW the bus keeps rising to `V = √(P·R)`:
| Regen electrical power | Bus settles at |
|---|---|
| 0.78 kW (0.18 g from 8 mph, approved cap) | dump chops, bus 41.6–43.6 V |
| 1.6 kW (0.30 g ceiling from 10 mph) | 47 V: under 63 V caps, under D12's 53.2 V; check vs `V_FET_BOARD` |
| 3 kW (a fault that steps the command to 0, ~77 A/motor) | 65 V: **over the 63 V caps**; D12 conducts but can't absorb kW for seconds; firmware ramps must keep preventing this |

**Resistor overload (rev B, §13 item 6):** TE's datasheet has two curves. The "Power Overload" graph "indicates
the amount that the rated power (at 20°C) of the standard HS Series resistor may be increased for overloads of
100mS to 60S". The "Pulse Energy HSC100 to HSC300" graph (HSC100 ≈ 350 J at 1–5.6 ohm) states **no pulse
length or conditions**. Its value matches the overload graph at its 100 ms end (25 × 100 W × 0.1 s = 250 J), so it is
almost certainly a ≤ 100 ms rating, but the sheet doesn't say so, and the review's rule was: not shown → upsize.
Rev B is 4 × HSC1005R6J: **1.15 kJ per resistor at the 3.4 s trip, 338 W vs 397 W allowed even on the strict
50 W basis** (§6 table), and every partial duty passes the strict basis too. It is still above 350 J if that graph
were read as "any length"; ask TE (they offer pulse advice on page 1) before the Feb build if possible.
The resistors are bolted to the plate with thermal compound; surface temperature can exceed 150 °C after
repeated dumps: cage it, keep wiring off it.

## 5. MOSFETs, SOA, heatsink
Q1 and Q2: **IRFP4110PBFXKMA1** (the plain IRFP4110PBF is last-time-buy/obsolete on DigiKey):
100 V, 180 A (Tc), Rds(on) 4.5 mΩ max at 25 °C, Tj max 175 °C, RθJC 0.4 °C/W, TO-247AC, Vgs ±20 V.
100 V vs 43.8 V bus: 2.3 × margin; drain spikes clamped by D2 (1.5KE68A, ≤ ~75 V at the few amps a
spike carries) and D1 (freewheel, clamps the load inductance to bus + 0.7 V).

| Check | Q1 (switch) | Q2 (enable) |
|---|---|---|
| Conduction at 31 A | 31² × 4.5 mΩ × 1.6 (hot) = **6.9 W** | 6.9 W |
| Switching (chopping) | 0.7 W at 2 kHz … 6.8 W at 20 kHz | 0 (static) |
| Operating point when on | Vds ≈ 0.14–0.22 V at 31 A: on the Rds(on) line of the SOA, far below the DC limit | same |
| Transition | ~0.2 µs through ~(22 V, 16 A): inside the 10 µs single-pulse line | latch turn-off through R25 1.0k: Miller 5.5 V/1k = 5.5 mA → ~10 µs, ≈ 0.5 × 43.5 V × 31 A × 10 µs ≈ **7 mJ** once: inside the 10 µs/100 µs pulse lines |
| **3.4 s at 31 A** | Fully enhanced, never linear: a conduction-loss case (14 W into both), not an SOA case. Junction rise in 3 s ≈ 14 W × (0.4 + ~0.5 pad) ≈ **13 °C** | same |
| Continuous (latch failed too) | 7–14 W: < 50 °C rise on a ≤ 2.5 °C/W heatsink | 7 W |

Confirm the figures against the datasheet's SOA and transient-thermal plots when the part arrives.

**Heatsink isolation (review item 1, confirmed).** Q1 tab = SW_D, Q2 tab = MID, and the frame is bonded to battery −.
In rev A the heatsink's mounting wasn't specified; if it touched the frame, **one** cut-through pad on Q1
would short SW_D to GND: 29–31 A through RL that bypasses both Q1 and Q2, so the latch can't stop it and the
30 A fuse never blows (resistor fire in minutes). One cut-through on Q2 would silently bypass the enable FET.
Rev B:
- The Q1/Q2/D1 heatsink **floats** on 4 × M3 nylon standoffs: it touches only the pads (and D1's isolated FullPak).
  A dangerous short now needs two independent failures (a pad **and** the standoff isolation).
- Pads: **Bergquist Sil-Pad K-10, SPK10-0.006-00-104** (TO-247 shape): polyimide film carrier,
  **6000 VAC breakdown** (ASTM D149), sold for its resistance to cut-through by burrs, vs rev A's
  SP400-0.007 (silicone/glass, 4500 VAC). Thinner but much tougher; deburr the holes anyway, nylon shoulder
  washers, torque to the screw's spec, not more.
- Build check (§11 step 0): **each tab to heatsink > 10 MΩ, heatsink to frame > 10 MΩ** (DMM, 40 MΩ range or higher).

### 5a. Gate voltages in every state (review item 4)
Q1: G = G_SW, S = MID. Q2: G = G_EN, S = GND. Driver swing 0 / 11.8 V (≤ ~17 V if U1 fails and D4 clamps).

| State | Vgs Q1 | Vgs Q2 | Before rev B | Rev B |
|---|---|---|---|---|
| Q2 ON, Q1 off / on | 0 / +11.8 V | +11.8 V | OK | OK |
| UV (Vcc < 10.5 V) | 0 | 0 (Q4) | OK | OK |
| Q2 OFF (latched), Q1 healthy, driver low | 0 to −2.5 V (Q1 leakage × R1) | 0 | OK | OK |
| Q2 OFF, Q1 healthy, driver high (stuck comparator / TEST) | ~+4 V (Q1 = source follower, MID ≈ 8 V) | 0 | OK | OK |
| Q2 OFF, **Q1 shorted D-S**, driver low | **−40 V** (MID = bus via RL) | 0 | **over ±20 V** | D13 forward: −0.7 V; bus → D13 → R18 → U4 ≈ 1.8 A → **R18 (fusible) opens** in well under 1 s; end state Vgs ≈ 0 via R19, Q2 OFF, red LED |
| Q2 OFF, Q1 shorted D-S, driver high | −28 V | 0 | **over** | as above |
| Q1 shorted G-D-S | gate = drain | 0 | bus into U4 via R18 (0.25 W film) | R18 fuses cleanly; D4 limits +12V meanwhile |
| U1 shorted, D4 clamping (~17 V) until R2 fuses | ≤ 17 V | ≤ 17 V | < 20 V, little margin | D13/D14 clamp at 16 V (15.2–16.8) |
| Bench step 7 rev A: Q1 jumpered D-S, latch trips at 30 V | **−30 V on a healthy Q1** | 0 | **over** | step rewritten: U4 pulled from its socket first, G_SW tied to MID by R19/D13 → Vgs 0 (§11) |

In the shorted-Q1 row U4 sinks the ~1.8 A while low (MCP1407 6 A peak, R_OL ≤ 2.5 Ω: 5–8 W) only until R18 opens
(70 W in a 0.5 W fusible part: well under 1 s); if U4 dies too, the end state is the same (Q2 latched, red LEDs).
D13/D14 = 1N4745A (16 V, I_R ≤ 5 µA at 12.2 V, so they don't load the 11.8–12.3 V drive). R18 = 22 Ω 0.5 W fusible
(NFR25H): gate-drive pulses are ~1 µJ, far below its pulse limit.

## 6. Thermal-model latch (dump enable)
### What it measures, and why not the comparator output
The request was "comparator output ON > 3 s". **That signal can't see a shorted Q1:** a short pulls the
bus down through 1.4 ohm, the bus falls below V_OFF, and the comparator goes **OFF**, while ~29 A keeps flowing
from the pack. So the timer watches **current in the load** instead:

- Q5 senses SW_D (Q1 drain) through R20 15k / R21 10k. SW_D > ~1.6 V = no current → Q5 on → FLOW low.
  SW_D ≈ 0.2 V = current flowing (Q1 on *or shorted*, Q2 on) → Q5 off → **FLOW high**.
- This catches every case that heats RL for a long time: Q1 shorted, U3A stuck high, U4 stuck high,
  TEST held, BENCH jumper left on, pack too full (> 41.6 V) for seconds.
- What it cannot catch: dump commanded but no current (Q1/Q2/RL open). That is loss of protection, not
  overheating; the TEST button (§11) is how you find it.

### Math (asymmetric RC = resistor heat model; approved Dec 7, rescaled Dec 8)
C12 (22 µF PET film, 5 %) stands in for the resistors' temperature: it **heats fast** while current flows and
**cools slowly** when it stops. TLC555 THR trips at 2/3 Vcc = 7.87 V.
- **Heat (FLOW high):** +12V → R22 10k → FLOW → D10 → R23 127k → C12; toward Vcc − 0.45 V = 11.35 V,
  τ_c = 137k × 22 µF = **3.01 s** (rev A 3.05 s).
- **Cool (FLOW low):** C12 → R31 1.78 M → D11 → FLOW (0.05 V); toward 0.5 V, τ_d = **39 s** (rev A 76 s).
- **R22 is in the charge path (review 2, item 3):** R_C = R23 + R22 = 137k is what `calc/timer_tune.py` uses, so 3.43 s
  and 191 W already include it. Without R22 the model would give 3.18 s / 179 W; the review's 3.62 s / ~193 W
  would need R_C ≈ 145k, i.e. R22 counted twice. No change.
- **Power-up pre-charge (review 2, item 2, confirmed in part):** with rev B's R20 100k, Q5 stayed off until SW_D (≈ bus
  at power-up) passed 0.65 × 11 = 7.15 V, so FLOW sat high on whatever +12V existed. With the bus parked just below
  that (Vcc ~2.2 V through the TL783 in dropout), C12 charges to ~1.75 V: the next 0.18 g stop then peaks at
  **60.3 %** worst case (rule 60 %). It can't self-trip (C12 ≤ Vcc − 0.45 V, and the 555 isn't running). Rev B2:
  **R20 → 15k** (½ W, 0.13 W at 43.8 V): Q5 turns on at SW_D ≈ 1.6 V, before the TL783 can put out ~1 V, so FLOW
  is held low through the whole ramp and C12 stays ≤ 0.55 V (worst stop 50.5 %). Current-flow detection is
  unaffected (SW_D ≤ 0.45 V at 31 A hot). Why not discharge C12 during UV instead: that would erase the thermal
  memory on every brown-out and hand a shorted Q1 a fresh 3.4 s each time.
- **Fast end:** 100 % dump trips in **3.4 s** (3.3–3.6 s over C ±5 %).
- **Slow end:** continuous dumping above **~190 W average (14 % duty = TE's 4 × 50 W "Without Heatsink" rating)**
  trips. τ_d halved vs rev A because there are now four resistors (rev A: 100 W = 2 × 50 W).

**Why rescaled (review item 2, confirmed).** Rev A's TIMER node was 16 MΩ (R31 + R32) with three 1N4148s
(D6 +12V → TIMER, D10, D11) and a 4.7 µF cap. 1N4148 leakage is 25 nA max at 25 °C, 50 µA at 150 °C
(≈ ×2 per 11 K: 114 nA at 50 °C, 386 nA at 70 °C). A 50 MΩ perfboard/flux leak from a 12 V pin (U5 pin 6 sits
between pin 5 = 7.9 V and pin 7 ≈ 10 V) lifts the resting level to 41 % of trip. Rev B: R_D ÷ 9 (C12 × 4.7),
low-leakage **1N3595** for D6/D10/D11 (1 nA at 125 V 25 °C, 500 nA at 125 °C → ~16 nA at 70 °C),
single R31. C12 insulation resistance modelled from KEMET R60 (≥ 5000 s at 25 °C, ~×0.1 at 70 °C).

| Worst case (50 MΩ perfboard leak) | Rev A: rest level / 100 % trip shift / slow end / worst stop | Rev B |
|---|---|---|
| 25 °C, leak to +12V | 41 % / **−26.5 %** / −17 % / **76 %** | 11 % / −3.5 % / −1.9 % / 53 % |
| 25 °C, leak to GND | 5 % / +2.2 % / **+34 %** / 51 % | 6 % / +0.4 % / +3.8 % / 50 % |
| 50 °C, leak to +12V | 40 % / **−27.1 %** / −15 % / **75 %** | 11 % / −3.2 % / +0.2 % / 53 % |
| 70 °C, leak to +12V | 37 % / **−29.2 %** / −13 % / **75 %** | 10.5 % / −2.6 % / +5.5 % / 53 % |
| 70 °C, leak to GND | 4 % / −4.8 % / **+32 %** / 52 % | 6 % / +1.1 % / +11 % (212 W) / 49 % |
| Self-trip? | no (but one ordinary stop then reaches 75 % > 60 %) | no |

Worst stop = 0.18 g stop below, C12 −5 %. Rev B keeps the fast end within ±3.5 % in every case; only the slow
end moves past 10 % (+11 %, 70 °C with a 50 MΩ leak to GND, i.e. it trips at 212 W instead of 191 W) and stays
inside TE's 100 W basis. Build rules that keep the real leak far above 50 MΩ: §10a.

Design, tables and tolerance runs: `calc/timer_tune.py` (re-run after any change to R23, R31, C12, RL).

**Worst single stop, pack DISCONNECTED** (10 mph, 145 kg = 200 lb rider + kart, all braking power to the dump,
+5 % rotating inertia, approved jerk 1.5 g/s; 1.52 kJ). Requirement ≤ 60 % of trip:
| Decel | Nominal | C −5 % | C +5 % | Worst (C −5 %, 70 °C, 50 MΩ to +12V) |
|---|---|---|---|---|
| 0.30 g (ceiling) | 46 % | 48 % | 44 % | 51 % |
| 0.18 g (approved cap) | 48 % | 50 % | 47 % | **53 % (≤ 60 %, pass)** |
% = timer voltage / 7.87 V trip level. (Rev A worst case: 59 % with 50 nA only; 75 % with the perfboard leak.)

**Trip time vs TE overload curve** ([TE/Tyco 1773035 "Power Overload" graph](https://www.farnell.com/datasheets/463742.pdf);
per resistor, 338 W at 100 %):
| Avg duty | W per resistor | Trip | Allowed, TE basis (× 100 W) | Allowed, strict (× 50 W) |
|---|---|---|---|---|
| 100 % | 338 | 3.4 s | 793 W OK | 397 W OK |
| 90 % | 304 | 3.8 s | 691 W OK | 346 W OK |
| 80 % | 270 | 4.4 s | 596 W OK | 298 W OK |
| 70 % | 237 | 5.0 s | 498 W OK | 249 W OK |
| 60 % | 203 | 6.0 s | 461 W OK | 230 W OK |
| 50 % | 169 | 7.4 s | 405 W OK | 203 W OK |
| 40 % | 135 | 9.6 s | 317 W OK | 158 W OK |
| 30 % | 101 | 13.8 s | 244 W OK | 122 W OK |
| 20 % | 68 | 25.4 s | 199 W OK | 100 W OK |
| 15 % | 51 | 53 s | 167 W OK | 83 W OK |
| ≤ 14 % | ≤ 47 | never | continuous OK | continuous OK |
Rev A failed the strict column at every duty above 15 %; rev B passes both.

**Repeated full 0.18 g stops from 10 mph, pack disconnected:** every 12 s or slower (≤ 127 W avg) never trips;
every 8 s (190 W) trips at stop 6. Normal riding has the pack connected, so the dump only sees spikes.

### Latch
TLC555 (CMOS, rail-to-rail OUT) used as a set/reset flip-flop. TI: TRIG below 1/3 Vcc sets OUT high whatever
THR does; RESET (pin 4, tied to +12V) is unused.
- **SET (Q2 ON):** while UV is high, Q7 holds TRIG low through R33 100 Ω (C13 empty). At **UVLO release**
  (Vcc rising through 10.53 V) Q7 lets go and C13 charges through R24 100k: TRIG stays below 1/3 Vcc for
  100 ms × ln 1.5 = **40 ms at full supply** → OUT high. This works for any ramp (§7).
- **RESET (Q2 OFF, latched):** TIMER > 2/3 Vcc → OUT low. TRIG stays high, so it stays low until the supply is
  cycled. DIS (pin 7) sinks at the same time → D9 red LATCHED on the board **and** the dash LED on J7.
- **Reset = power cycle (or a brown-out below 9.5 V, which is the same thing):** D6/D7 empty C12/C13 into the
  collapsing +12V rail. If C12 is still charged (power cycled within seconds of a trip), Q2 comes on for the
  40 ms SET pulse and then re-latches: wait until the green LED has been off for 10 s.
- Q2 OFF interrupts the current even if Q1 is shorted; R1 10k holds MID at 0 V while Q2 is off and Q1 is healthy.

### Why a fuse can't do this job
1. **Same current, healthy or failed.** The resistor sets the current: ~31 A during a legitimate dump and
   ~29 A with a shorted Q1. A fuse only knows current and I²t; it cannot tell "dumping for 1 s" from
   "dumping forever".
2. **The pack fuse never sees it as a fault.** ~29 A is below the 30 A fuse rating, so a shorted Q1 drains the
   pack through RL indefinitely: 1.2 kW into 400 W of resistors, fire in minutes.
3. **A smaller fuse in the dump path** (e.g. 10–15 A slow-blow) would either blow during normal 2–3 s
   stops or, sized to survive them, still pass a continuous fault for tens of seconds. And when it blows it
   silently removes the overvoltage protection, without any indication, and is not resettable.
4. **With the pack disconnected** (the case this circuit exists for) there is no fuse in the circuit at all;
   the source is the motors.
5. The failure is **thermal and time-based** (resistor energy), so the protection has to be a timer on
   current flow. That is what Q2 + U5 do, and it reports itself (LATCHED LEDs/output) and resets on power cycle.

## 7. Supply, power-up, power-down, brown-out
- R2 47 ohm **fusible** → D3 1N4007 (reverse protection) → U1 **TL783** (125 V input, so it survives a bus
  runaway to 63 V+) → +12V = 1.27 × (1 + 680/82) = **11.8 V** (±4 %).
  R3 82 ohm draws 15.5 mA = TL783 minimum load. Load ~22 mA idle, ~45 mA max (all LEDs incl. dash + 20 kHz gate drive).
- **TL783 headroom (review item 3; re-checked review 2, item 4).** TI SLVS036N has **no dropout figure in the
  Electrical Characteristics table**; its specs are given at "Vl – VO = 25 V", and the widest-range guaranteed line is
  "Reference voltage (OUT to ADJ) ... Vl – VO = 10 V to 125 V ... 1.2 / 1.27 / 1.3 V". Dropout appears only as a typical
  curve, **Figure 10 "Dropout Voltage" (ΔVO = 100 mV)**: ~4 V at IO = 15 mA, ~5.3 V at 100 mA, ~7 V at 250 mA,
  ~10 V at 500 mA, ~12.5 V at 700 mA; footnote 3: "output current is limited to less than 700 mA at input-to-output
  voltage differentials of less than 25 V". The review's 10–15 V is the 500–700 mA curve; we draw ≤ 45 mA (~4.5 V typ).
  - Typical regulation from bus ≈ 11.8 + 4.5 + 0.8 (D3) + 2.1 (R2) = **19.2 V**; UVLO releases at bus ≈ 18 V.
  - **Guaranteed (Vl − VO ≥ 10 V): bus ≥ 11.8 + 10 + 0.8 + 2.1 = 24.7 V → bench minimum supply 25 V** (use 28–30 V).
    Ride range 30–43.8 V gives Vl − VO = 15.3–29 V: inside the guaranteed range.
    The JP1 threshold steps (§11 steps 3–5) dip to ~24.5 V; the thresholds use VREF, not Vcc, so that is fine.
  U1 dissipation ≤ 1.3 W at 43.8 V: clip-on heatsink (tab = +12V; must touch nothing else).
- D4 1.5KE16A clamps +12V ≤ ~17 V (TLC555 abs max 18 V). If U1 fails short (43 V on +12V), D4 + R2
  conduct ~0.6 A, **R2 fuses open → Vcc = 0 → both gates pulled off (R19, R26) → dump dead, green LED
  off.** Safe-off, but unprotected: the pre-ride check catches it.
- Idle drain ~0.9 W from the pack while the disconnect is closed; open the disconnect when parked.

**UVLO** (U3B): `−` = Vcc/2 (R13/R14), `+` = VREF via R15 100k, hysteresis R16 2.0 M from UV (pulled up to
Vcc). UV high = undervoltage → Q3 pulls DUMP_CMD low (Q1 off), Q4 pulls G_EN low (Q2 off), Q7 holds TRIG low.
`Vcc_fall = 5 × 2.0M/2.1M / 0.5 = 9.52 V`, `Vcc_rise = 5 × 2.0M / (0.5 × 2.1M − 0.1M) = 10.53 V`
(1.0 V hysteresis; nominal 11.8 V, min ~11.3 V). Below ~5.4 V the LM4040 drops out and VREF ≈ Vcc, which still
reads as undervoltage (`+` > Vcc/2), so the failure direction is OFF.

**Power-up on slow ramps (review item 3, confirmed).** Rev A set the latch with a 40 ms TRIG pulse timed from
the moment +12V appears. On a slow ramp (0.5 s pre-charge; 5 s bench ramp ≈ 5 V/s on Vcc) C13 tracks Vcc with
only ~0.5 V lag, so TRIG crosses 1/3 Vcc at Vcc ≈ 0.75 V, before the TLC555 even runs (≥ 2 V): the latch
powered up in an undefined state, and **RESET (Q2 OFF, red LED) was possible**. Rev B triggers the SET from
the UVLO release edge (Q7), so the 40 ms pulse always happens at Vcc ≥ 10.5 V, for any ramp rate.
Side effect checked: during UV, OUT is high into Q4 through R25. Rev A's 470 Ω gave up to 10.53/470 =
**22 mA > the TLC555's 15 mA source abs max**; rev B R25 = 1.0k → ≤ 10.5 mA (TI characterizes V_OH at 10 mA).
Q4 sinks it easily (2N7000, 200 mA).

| Condition | Q1 (switch) | Q2 (enable) | LEDs |
|---|---|---|---|
| Bus 0 → ~18 V (Vcc < 10.5 V) | OFF: UV forces DUMP_CMD low; R19 holds gate below Vcc ≤ 2 V | OFF (Q4 / R26); latch held SET by Q7 | green rising, others off |
| Vcc > 10.5 V, bus < 43.47 V | OFF (comparator low) | **ON** (SET pulse at UVLO release) | green |
| Bus ≥ 43.47 V (or pack too full at connect) | chops / ON | ON | green + yellow |
| Brown-out: Vcc falls < 9.5 V for any reason | **OFF** within ~1 µs | **OFF** | — |
| Vcc 2–5 V | gate drive ≤ Vcc, DUMP_CMD held low by U3A + Q3 | OFF | — |
| Vcc < 2 V | no drive possible (gate ≤ 2 V, below IRFP4110 Vth min 2 V) | same | dark |
| Power-down | Q1 off at 9.5 V; C12/C13 dump through D6/D7 | off | |

**Never half-on:** Q1's gate is only ever 0 V or the full U4 swing (≥ 10.5 V, guaranteed by UVLO).
Q2's gate comes from the TLC555 (rail-to-rail) and is forced low under UV.

## 8. Status, indicators, test points
- **D8 yellow DUMP:** lit while current flows in RL (FLOW, not the command), so it proves the whole path
  (comparator → driver → Q1 → Q2 → RL) works.
- **D9 red LATCHED + dash LED (J7):** Q2 latched off; dump disabled until power cycle. **J7 (review item 9):** a red
  5 mm LED on the dash in the rider's eyeline, 2 wires (~1.5 m twisted 22 AWG, JST-XH). Its own series resistor
  **R35 1.8k sits on the board**, so a dash wire shorted to the frame is current-limited (6.6 mA, or the LED just
  lights = false "latched", the safe direction). **R36 470 Ω** sits between the cathode wire and U5 pin 7 (DIS),
  so ESD or a fault on the 1.5 m harness can't reach the 555 directly; dash current (11.8 − 2)/(1.8k + 470) ≈ 4.3 mA. Separate branch from D9: a broken dash wire doesn't kill the
  board LED, and vice versa. U5 DIS sinks ~11 mA for both (abs max 150 mA). Trips are never silent; the pre-ride
  TEST-hold (§11) proves the dash LED too.
- **D5 green PWR:** dump circuit powered. Must be on before every ride.
- No ESP32 status outputs (optos U6/U7/J5 removed, §13b); D8/D9 drive straight into Q6 / U5 DIS.
  Later, if a GPIO frees up: an opto in series with D9 is the place for DUMP_LATCHED.
- Test points = **bare tinned-wire loops** soldered to the net (label with tape): TP1 BUS, TP2/TP12 GND, TP3 SENSE, TP4 VREF, TP5 G_SW, TP6 G_EN, TP7 SW_D, TP8 FLOW,
  TP9 TIMER (137k / 1.78 M source: a 10 M probe speeds the cooling ~15 %; time the latch with TP8 → TP6 instead),
  TP10 +12V, TP11 DUMP_CMD, TP13 UV.

## 9. Failure modes
| Failure | Effect | Detected / handled by | End state |
|---|---|---|---|
| U3A comparator stuck **high** | Q1 on continuously | FLOW high → latch in ~3.4 s | Q2 latched OFF, red LEDs; no OV protection until fixed |
| U3A stuck **low** / R7 open / U4 dead | no dump | **not** by hardware; TEST button (no yellow LED), ESP32 `pk=` > 43.5 V flag | silent loss: pre-ride TEST required |
| R8 open | SENSE = bus → dump on | latch ~3.4 s | latched, red |
| J6 Kelvin wire broken / unplugged | SENSE falls back to local +BUS via R34 (+0.06 V) | chatter may return (§3a); protection kept | degraded; check J6 at service |
| Q1 shorted D-S | ~29 A from pack (comparator goes OFF!) | FLOW → latch ~3.4 s; this is why the timer watches current | Q2 OFF, red; then D13 conducts and **R18 fuses** (§5a): U4 protected |
| Q1 shorted G-D-S | as above, bus on G_SW | R18 fusible opens; D4 clamps +12V meanwhile | safe-off |
| Q1 pad cut-through (tab = SW_D) | heatsink at SW_D potential | heatsink floats: nothing happens; second fault needed. Isolation check at service (§11 step 0) | latent |
| Q2 pad cut-through (tab = MID) | heatsink at MID | floats: nothing; with Q1 pad also failed, Q1 is bypassed (Q2 still interrupts) | latent |
| Heatsink touching the frame (standoff broken) | heatsink at GND | harmless alone; with a pad failure = rev A's single-fault hazard | §11 step 0 at service |
| Q1 open / RL open | no dump | TEST button (no yellow LED, no current on INA228) | silent loss until TEST |
| One of RL1–RL4 open | dump 1.87 ohm, 23 A: bus settles higher at high regen | INA228 current at TEST (~29 A → ~22 A at 40 V) | degraded. N−1 absorbs ≤ 1.01 kW at 43.5 V (1.18 kW at 47 V): fine at the 0.78 kW approved cap, but the 0.30 g ceiling (1.6 kW) would push the bus to ~55 V, above D12's 53.2 V min breakdown |
| Q2 shorted | latch can't interrupt | only matters with a second fault (Q1 short): then no hardware stop. TEST-hold must show red LEDs **and current stops** | pre-ride TEST |
| Q2 open | no dump | TEST button | silent loss until TEST |
| Timer/555 fails, Q2 stays ON | no heat-model protection | TEST hold 5 s must latch | pre-ride TEST |
| D10 or R23 open | C12 never heats: never latches | TEST hold 5 s | pre-ride TEST |
| D11 / R31 open | C12 never cools: latches after a few stops in total | visible (nuisance latch) | safe |
| Leakage on the TIMER node (flux, moisture) | rev B: fast end moves ≤ 3.5 % at 50 MΩ (§6) | bench step 8b | clean + coat the TIMER node |
| 555 fails with OUT low | Q2 OFF: no dump | red LEDs (DIS low) / TEST | visible |
| Q7 fails open | SET only from the old power-on behaviour: may power up latched | red LEDs at power-up (visible, safe-off) | visible |
| Q7 fails short | TRIG held low: latch can never RESET | TEST hold 5 s doesn't latch | pre-ride TEST |
| C12 open | THR follows CHG: latches on the first full-duty pulse | visible (nuisance latch) | safe |
| C12 shorted / leaky | never latches | TEST hold | pre-ride TEST |
| Dash LED or its wire open | no dash indication | pre-ride TEST hold (dash LED must light) | visible at TEST |
| Supply brown-out (U1 foldback, bus sag) | Vcc < 9.5 V | UVLO: Q1, Q2 OFF; latch re-SET at release (C12 memory kept) | safe-off; returns when Vcc > 10.5 V |
| U1 fails short (bus on +12V) | 43 V on logic | D4 clamps, R2 fuses; D13/D14 keep Vgs ≤ 16.8 V meanwhile | safe-off, dark green LED |
| LM4040 open | VREF ≈ Vcc: V_ON ≈ 100 V, and U3B reads undervoltage | Q1/Q2 forced off; TEST gives no yellow LED | silent until TEST; TP4 ≠ 5.00 V |
| LM4040 short | VREF 0 → dump always on | latch ~3.4 s | latched, red |
| D1 open | load-inductance spike on Q1 drain | D2 clamps, Q1 avalanche-rated | degraded |
| Bus runaway (regen > 1.35 kW, pack off) | bus > 43.5 despite dump | D12 clamps short spikes only; firmware ramps + `pk=` flag | see §4 table |
| D12 fails short (overload) | bus shorted: pack fuse blows / motor-side bus collapses | visible (dead kart) | safe-off |
| BENCH jumper left on | dump on at 26 V: pack is dumped | latch ~3.4 s, red LEDs at power-up | visible, must remove |
| Reverse-polarity bus | D3 protects logic; Q1/Q2 body diodes + D1 + D12 conduct → 30 A fuse blows | fuse | — |

Single faults that remove protection without any indication (comparator/driver stuck low, Q1/Q2/RL open,
reference open, timer cap shorted, Q7 short) are all caught by the pre-ride TEST (§11). Reference *drift* is not:
check TP4 = 5.000 V ±5 mV at each service.

## 10. Decisions and open items
**Decided by Kevin, Dec 7:**
- **Timer on load current (SW_D low), not the comparator output: approved** (§6).
- **Charger rule unchanged.** The charger is stopped at ~41.0 V (read while charging; rests ~40.5 V) and
  arming is blocked above 40.8 V. 43.8 V only happens if the charger is left on; then the dump fires when the
  disconnect closes and latches after ~3.4 s (fails safe). Checklist item 1 (measure the pack before closing
  the disconnect) covers it.
- Regen into a connected, nearly full pack can still cross 43.47 V while braking; the dump then shares the
  regen (intended). The Feb 7 INA228 `pk=` log shows how often.

**Rev B (Dec 8), from the Gemini review (§13). Safety values approved by Kevin Dec 8:** V_OFF 42.50 → 41.60 V
(R7 73.2k, R9 196k), RL 2 × 3R → 4 × 5R6, timer C12/R23/R31 (fast end 3.5 → 3.4 s, slow end 100 → ~190 W),
R25 470 → 1.0k, latch SET source (Q7), G-S zeners, fusible R18.

**Rev B2 (Dec 8), approved by Kevin:** U4 TC4422 → MCP1407-E/P; no Keystone test points (wire loops); no optos;
FET heatsink, resistor plate, cage, wire and lugs from salvage/shop stock at $0 (minimum specs in BOM.csv).
Safety value approved by Kevin Dec 8: **R20 100k → 15k** (Q5 threshold, §6).

**Before ordering (by Dec 18):**
1. **HSC100 overload: re-checked Dec 8 (§4).** Source: TE/Tyco "Aluminium Housed Power Resistors Type HS Series",
   Literature No. 1773035 (issued 11-05), [https://www.farnell.com/datasheets/463742.pdf](https://www.farnell.com/datasheets/463742.pdf).
   - HSC100 = "100" W "Dissipation @ 25°C with Heatsink", "50" W "Without Heatsink"; standard heatsink 99,500 mm² × 3 mm
     **per resistor**; "up rating is not recommended"; heat-sink compound "recommended".
   - "Power Overload" graph: "...may be increased for overloads of 100mS to 60S": ~25 × at 1 s, ~13 × at 2 s,
     ~9 × at 3 s, ~6.5 × at 4 s, ~5 × at 5 s, ~3 × at 10 s, ~1.6 × at 60 s.
   - "Pulse Energy HSC100 to HSC300" graph: energy vs resistance only; HSC100 ≈ 350 J at 1–5.6 ohm; **no pulse
     length, shape or mounting stated anywhere on the sheet.** Not shown OK for 2.2 kJ → rev B 4 × HSC1005R6J.
   - Ask TE for the pulse-energy conditions (optional; rev B already passes the strict overload basis).
   - **Heatsink plate (decided Dec 7):** separate ~300 × 200 × 3 mm aluminum plate, thermal compound under each
     resistor; 4 × HSC100 (≈ 65 × 48 mm footprint each) fit. The slow end of the timer is tuned to 4 × 50 W.
   - HSC1005R6J DigiKey stock/PN: **verify in cart** (rev A note: also HSC1006R8J, 1.7 ohm, 20-week lead; not used).
2. **LM4040 TO-92 pinout: checked Dec 7, matches.** TI SNOS633N Table 4-1, "Figure 4-2 LP Package 3-Pin TO-92
   Bottom View": Cathode = pin **2**, Anode = pin **3**, pin **1** = "Must float or connect to anode".
   Ours: U2 `ELEC-dump-circuit:LM4040LP-5_P1A` pin 2 = VREF, pin 3 = GND, pin 1 = GND (done Dec 7).
   TI's figure is a **bottom view**: wire it by pin number, not by eye.
3. Every "verify in cart" DigiKey PN in BOM.csv; prices are Dec 7/8 search snapshots or estimates.
   New parts to confirm: 1N3595 (onsemi, DigiKey product 975877), R60DR52205040J (22 µF, 27.5 mm pitch: check the
   footprint body), SPK10-0.006-00-104, YK9010423000G, HSC1005R6J, MFP-25BRD52-73K2 / -196K, MCP1407-E/P, Mill-Max 110-43-308-41-001000.

**Dec 13:** read the motor boards' MOSFET part numbers → `V_FET_BOARD`. With the pack disconnected and
regen at the 0.30 g ceiling the bus can reach **~47 V** (§4), so those FETs must be rated above that.
Board bus capacitance and ESR are still placeholders (§2); `calc/chatter.py` re-runs with real values.

## 10a. Build plan and budget
- **v1 = point-to-point by Jan 9** (not a PCB): Q1, Q2, D1 on the FET heatsink, which **floats on 4 nylon standoffs**
  (Q1/Q2 on Sil-Pad K-10 + nylon shoulder washers); RL1–RL4 on a separate ~300 × 200 × 3 mm aluminum plate
  (offcut from Jeff, not the battery tray) with thermal compound; logic on perfboard.
- **Power path (review item 8):** J1–J4 = one covered barrier block **TB1 (Amphenol Anytek YK9010423000G, 4-pos,
  65 A / 600 V, 16 mm pitch, captive plate, cover)**: no exposed lugs near the GND-bonded frame. 12 AWG in
  12–10 AWG forks/ferrules (or 10 AWG bare) under the plates. **C1–C3 and D12 straight across TB1-1/TB1-2; D1 across
  TB1-3/TB1-4**, leads ≤ 2 cm. Bus leads (TB1-1/2) as short as possible, twisted, straight to the motor-board caps;
  the **GND lead is the one that matters** for §3a (it can't be Kelvin-sensed). Star ground: logic GND (U3, U2, R8,
  R14, C12, U4 pin 4/5) joins power GND at TB1-2 only.
- **Kelvin sense:** J6 = 20 AWG from the motor-board bulk-cap **+** terminal, run alongside the + lead, into R7/R34
  at the perfboard; R34 sits right at R7.
- **Perfboard notes:** U2 LM4040 TO-92 is pin 1 = tie to GND, 2 = cathode (VREF), 3 = anode (GND); TI's drawing
  is a **bottom view**, so check by pin number with a DMM (diode test: anode → cathode ~0.7 V forward) before
  power-up. U4 in a **machined-pin DIP-8 socket** (bench step 7; stamped sockets loosen under vibration). **TIMER node (C12, R23, R31, D6, U5 pin 6, TP9):** U5 pin 6 sits
  between pin 5 (7.9 V) and pin 7 (~10 V): bend pin 6 out of the socket/board and **air-wire it** straight to C12;
  surround the remaining TIMER pads with a **GND guard trace** (bare wire to GND around the group) so any leak goes to
  GND (the benign direction, +1 % at 50 MΩ); wash off flux with IPA, dry, then **conformal-coat** the area.
  Mount C12 flat and glue it down.
- PCB optional, can ride along with the Feb 15 PCBWay order (then: guard ring on both layers around the TIMER net,
  no 12 V traces within 2 mm).
- **Resistor plate mounting:** the plate can exceed 100–150 °C after repeated dumps. Mount it on **metal spacers**
  (steel/Al standoffs, metal screws) with a **≥ 10 mm air gap** to any plywood or corrugated plastic; nothing
  flammable touches the plate or the cage.
- **U4 MCP1407 paired pins (perfboard):** tie **1 + 8 (VDD), 4 + 5 (GND), 6 + 7 (OUT)** together at the socket with short
  solder bridges/wire; MCP1406/07 Table 3-1 note: "Duplicate pins must be connected for proper operation". C11 across
  1/8 → 4/5, OUT pair → R18.
- **Built and bench-tested (§11) before anything goes faster than walking pace.**
- **Salvaged / shop stock ($0 in BOM.csv, but must meet):** FET heatsink = finned Al extrusion ≥ 100 × 60 × 25 mm,
  base ≥ 3 mm, ≤ 2.5 °C/W, mounting face flat (no light under a steel rule across the three TO-247 spots), deburred.
  Resistor plate = Al ≥ 300 × 200 mm (60,000 mm²) × ≥ 3 mm, flat ≤ 0.1 mm under each resistor (steel rule + feeler
  gauge), thermal compound. Cage = steel/Al perforated or expanded mesh, openings ≤ 6 mm, ≥ 10 mm air gap to the
  resistors, no plastic. Wire = 12 AWG silicone ≥ 150 °C (≥ 200 °C within 5 cm of RL); forks/lugs ratchet-crimped and
  pull-tested.
- Cost ≈ **$130 (option A, BOM.csv)**; rev B was $163 (−$33: driver −$2.90, test points −$3.51, optos/J5 −$0.78,
  heatsink/plate/cage −$27, socket +$1.00, R36 +$0.10). Option B load (§10b): ≈ **$112**.
  Ask the teacher about class budget for safety hardware.
  C4 over $400: cut outlet and telemetry first, then TF-Luna; the dump circuit stays.

## 10b. Option B load (prepared, NOT applied; decide after Dec 13)
Kevin's cost option: 3 × 100 W at 4.7–5 Ω. **Only TE HS-series has published overload data** in this class (the same
lit. 1773035 overload curve), so option B = **3 × TE HSC1004R7J (4.7 Ω, 1.567 Ω total)**. Arcol/Ohmite HS100 4R7 is
cheaper but its sheet says "MAXIMUM OVERLOAD: Please consult the factory"; Ohmite TEH100 (1.5 × for 5 s) and Vishay RPH100
(4 × for 5 s) are far too weak for 3 s at ~8 ×. Pulse-energy graph: same unanswered question as §4.
| | Option A (applied) | Option B |
|---|---|---|
| Load | 4 × HSC1005R6J = 1.40 Ω | 3 × HSC1004R7J = 1.567 Ω (3 × 5 Ω = 1.667 Ω is worse on every line) |
| Current / power at 43.5 V | 31.1 A / 1.35 kW (338 W each) | 27.8 A / 1.21 kW (403 W each) |
| Bus at 1.6 kW regen (0.30 g, 10 mph, pack off) | 47.3 V (48.5 V at R +5 %) | **50.1 V (51.3 V at R +5 %)**: needs `V_FET_BOARD` ≥ 60 V; D12 (53.2 V min) margin only 1.9 V |
| Timer | R23 127k, R31 1.78 M: 3.4 s, ~191 W | **R23 115k, R31 2.15 M**: 3.1 s, ~134 W (3 × 50 W) |
| Overload, strict 50 W basis at 100 % | 338 vs 397 W OK | 403 vs 434 W OK (every duty OK) |
| Worst disconnected stop (0.18 g, C −5 %, 70 °C, 50 MΩ leak) | 53 % | **61–62 % (rule ≤ 60 %: fails by ~2 %)**; nominal 56 % |
| Repeated 0.18 g stops | trips only at every 8 s | trips at every 15 s (stop 8) and faster |
| Leakage shift, 100 % trip | ≤ 3.5 % | ≤ 4.1 % |
| BOM total | **$129.77** | **≈ $111.79** (−1 × $17.98) |
Option B trades: no timer setting passes both the strict overload basis and the 60 % stop rule (tuned to 3.4 s for
the stop rule it fails the strict basis at 60–100 % duty). Choose after Dec 13: if the motor-board FETs are ≥ 60 V and
Kevin accepts ~61 % worst-case stops (or the strict basis is dropped for the TE basis), option B saves $18.
To apply: RL1–RL3 = HSC1004R7J, delete RL4, R23 = 115k, R31 = 2.15 M, re-run both calc scripts and update §4/§6.

## 11. Bench test (Eventek 30 V max)
**Gear:** Eventek, 2-channel scope (10× probes, ground springs), DMM, a **bench load** of 10–15 ohm ≥ 50 W
in place of RL (≤ 3 A at 30 V, so the Eventek's current limit isn't hit), the real RL1–RL4 for step 10 only,
a 4700 µF+ 63 V capacitor (or the motor boards' bulk caps) for step 5. Safety glasses; nothing touches RL.
**Bench minimum supply: 25 V** for anything that checks +12V (TL783 guaranteed range, §7); 28–30 V preferred.
On the bench, connect J6 to TB1-1 (or leave it open: R34 covers it).

**JP1 BENCH** puts R10 91k in parallel with R7 → V_ON 26.32 V / V_OFF 25.28 V (same reference, same
comparator, only the divider ratio changes). **Remove JP1's shunt after testing.**

| # | Setup | Do | Pass |
|---|---|---|---|
| 0 | **Isolation, unpowered, after assembly and after any heatsink work** | DMM: Q1 tab → heatsink, Q2 tab → heatsink, heatsink → frame, TB1-1/TB1-4 → frame | **all > 10 MΩ** (OL on a 40 MΩ range). Anything less: strip, find the burr, new pad |
| 1 | First power-up: JP1 open, bench load, Eventek CC 0.5 A | Ramp 0 → 30 V slowly | TP10 = 11.8 V ±4 % from 25 V up (typically from ~19 V); TP4 = **5.000 V ±5 mV**; green LED; TP11 low; **TP6 high (Q2 on) right after TP13 drops (Vcc > 10.5 V, bus ≈ 18 V)**; no red LED |
| 1b | **Slow and fast ramps** | Repeat 5 × each: 0 → 30 V over ~5 s, and switched on at 30 V | every time: TP6 high, red LEDs off (latch powers up SET) |
| 2 | Scope CH1 TP5 (G_SW), CH2 TP10 (+12V), trigger single | Ramp Eventek 0 → 30 → 0 V over ~10 s, **hold SW1 the whole time** | G_SW stays **< 0.5 V** until Vcc > 10.5 V, then one clean edge to ~11.8 V; on the way down one clean falling edge at Vcc ≈ 9.5 V. No partial levels. The latch trips during this test: power-cycle afterwards |
| 3 | JP1 **on**, bench load, CC 3 A; CH1 TP1 (bus), CH2 TP5 | Ramp 24 → 27 V slowly | G_SW rises at **26.32 V ±1.5 %** (25.9–26.7; R10 is a 1 % part), falls at **25.28 V ±1.5 %** when ramped down; hysteresis 1.04 V. Edge 10–90 % **< 1 µs** (expect ~0.2 µs) |
| 4 | same, bus 27 V | Measure DUMP rise/fall delay (TP3 crossing VREF → TP5) | < 15 µs; yellow LED on while above V_ON |
| 5 | JP1 on, cap bank on the bus, Eventek CC 1 A through a 10 ohm series resistor, bench load | Set 29 V. Dump chops: CH1 TP1 AC-coupled, CH2 TP5 | Saw-tooth 25.28 ↔ 26.32 V, clean square gate, **one gate pulse per saw-tooth (no bursts)**, no ringing at the edges > 5 V on TP7 |
| 6 | **Latch, simulated stuck comparator (fast end):** JP1 open, bench load, 30 V | Hold SW1 (TEST). CH1 TP8 (FLOW), CH2 TP6 (G_EN) | Yellow on; G_EN falls **3.3–3.6 s** after FLOW rises; board red + **dash LED** on, yellow off; releasing SW1 changes nothing; only power cycle (green off ≥ 10 s) clears it |
| 7 | **Latch, simulated shorted Q1 (rewritten, review item 4):** power off, **pull U4 from its socket** (G_SW now tied to MID by R19/D13, so Q1's Vgs stays 0 whatever MID does), then jumper Q1 drain–source (TP7 to MID at Q1's source pin), bench load | Power on at 30 V. CH1 TP5 − Q1 source (differential, or two probes), CH2 TP6 | Current flows (yellow), TP11 low: G_EN falls at ~3.4 s, current stops (TP7 = bus). **Q1 Vgs stays within ±1 V throughout.** Power off, remove jumper, refit U4 |
| 8 | **Normal stops don't latch:** JP1 on, cap bank + Eventek as step 5 | Hold the bus in chopping for 2 s, release, wait 30 s, repeat 5 × | No latch |
| 8b | **Slow end:** bench load, JP1 open, TEST pulsed by hand ~3 s every 10 s (30 % duty) | Time to latch | latches during the 2nd press, ~11 s from the first (model 11.2 s); 1 s every 10 s (10 %) never latches. After a trip, power off ≥ 10 s clears it |
| 9 | **Brown-out:** JP1 on, 27 V (dumping), CH1 TP5, CH2 TP10 | Drop Eventek to 10 V quickly, then back | G_SW goes fully low as Vcc < 9.5 V, no linear level; Q1 stays cool; Q2 back ON after recovery (red off) |
| 10 | **Full current with the real RL**, on the kart: pack connected, JP1 open, INA228 logging | Press TEST 1 s | ~29 A (40.5 V / 1.4 ohm) for 1 s, yellow on; RL warm. Hold 5 s: red (board + dash), current stops; power cycle clears |
| 11 | **Real thresholds without 43.5 V** (optional, careful): pack in series with the floating Eventek (its − to pack +), Eventek CC 0.5 A, 10 ohm 25 W in series | Raise Eventek 0 → 5 V | Dump turns on at **43.47 V ±1 %** (43.04–43.90) and off at 41.60 V ±1 %. Confirm first that the Eventek output is floating (not earthed). Stop if anything gets hot |
| 12 | After every bench session | Remove JP1 shunt; TP4 = 5.000 V; step 0 if the heatsink was touched | — |

Record measured V_ON / V_OFF, edge times and the latch time in `docs/` (test data).

### Pre-ride check (once per ride day)
Green PWR on, dash LED off → press **TEST** ~1 s: yellow DUMP on and INA228 shows ~29 A → release. Every ~10 rides
(and after any repair): hold TEST 5 s → **dash LED red** and current stops → power cycle. Anything else: don't ride.

## 12. Layout notes (for the later PCB)
- 31 A path (TB1 → C1–C3 → RL; J4 → Q1 → Q2 → J2) on 2 oz copper ≥ 8 mm wide both sides, or soldered
  14 AWG bus wire along the traces; keep that loop small, with C1–C3 and D12 at TB1-1/TB1-2 and D1 at TB1-3/TB1-4.
- Terminals: TB1 barrier block (§10a), not bare lugs.
- Q1, Q2, D1 in a row at the board edge onto one **floating** heatsink; Q1/Q2 on K-10 pads.
- Star ground: the logic GND (U3, U2, R8, R14, C12) joins power GND at one point near J2; R7/R8/R34 and C8
  right at U3, SENSE and BUS_K traces short and away from SW_D.
- TIMER net: GND guard ring on both layers, no 12 V copper within 2 mm, conformal coat.
- D2 directly drain-to-source of the Q1/Q2 stack; U4 + C11 within 1 cm of each other, short gate loop; D13 at Q1's
  G-S pins, D14 at Q2's.
- Mark JP1 "BENCH ONLY", SW1 "TEST", J7 "DASH LATCHED" on the silkscreen.

## 13. Review log: Gemini review, Dec 8 (rev A 35ab404 → rev B)
Every claim was checked against our schematic first; refdes in the review matched ours.
| # | Claim | Confirmed? | Change | Before → after |
|---|---|---|---|---|
| 1 | FET heatsink isolation | Yes (one pad cut-through = uninterruptible 29 A with a grounded sink) | floating sink on nylon standoffs, Sil-Pad K-10, step 0 isolation check | 1 fault → 2 faults to bypass Q1+Q2; pad 4500 → 6000 VAC |
| 2 | Timer leakage | Yes | C12 4.7 → 22 µF, R23 649k → 127k, R31+R32 16.1 M → R31 1.78 M, D6/D10/D11 1N4148 → 1N3595, guard/air-wire/coat | 100 % trip shift at 50 MΩ −29 % → ≤ 3.5 %; worst stop 75 % → 53 % |
| 3 | Power-up SET on slow ramps; TL783; R25 current | Yes, yes (headroom OK), yes (22 mA > 15 mA) | Q7 + R33: SET at UVLO release; R25 470 → 1.0k | undefined at power-up → always SET; 22.4 → 10.5 mA; regulation needs bus ≥ 19.2 V (bench 25 V OK) |
| 4 | Vgs over ±20 V; fusible R18; bench jumper | Yes (only with Q1 shorted / jumpered; healthy states ≤ 11.8 V) | D13/D14 1N4745A, R18 → 22 Ω fusible, step 7 pulls U4 first | Q1 Vgs −40 V → −0.7 V; bench step −30 V → 0 V |
| 5 | Chatter at turn-on | Yes (even at 5 mΩ wiring, local sense) | Kelvin sense J6 + R34 fallback; hysteresis 1.0 → 1.87 V (V_OFF 42.50 → 41.60, V_ON 43.50 → 43.47) | worst dip/hysteresis 3.8 V/1.0 V → 1.07 V/1.87 V |
| 6 | HSC100 pulse energy | Unresolved by the datasheet (no pulse length) → treated as real | 4 × HSC1005R6J (1.4 Ω), timer re-tuned | 2.2 → 1.15 kJ per resistor; strict-basis margin 0.62 × → 1.17 × |
| 7 | Bus TVS | Yes (D2 reaches the bus only through RL) | D12 1.5KE56A across the bus; D2 kept | no bus clamp → 53.2 V min breakdown, 47.8 V standoff |
| 8 | Insulated ≥ 40 A terminals, layout | Partly (v1 had bare M4 lugs, no placement rules) | TB1 YK9010423000G (65 A, cover); cap/diode/Kelvin/GND rules | bare lugs → covered 65 A block |
| 9 | Remote LATCHED LED | Yes (board-only LED isn't seen while riding) | J7 + R35 (on-board series R), separate branch | board only → dash + board |

**Gemini round 3 (Dec 8):** approved to order, option A.

Round 3 triage (Dec 9; the review had no attachments, so board-specific checks were "not verifiable"):
- **Rejected:** raising V_OFF/V_ON to 42.8/44.5 V. The "43.8 V max charge" in the prompt was wrong: the charger stops at ~41.0 V, the pack rests ~40.5 V (§10); 43.8 V is only the charger-left-on case.
- **Already covered:** Q1/Q2 short and driver/latch faults (§9, Q2 in series as independent kill); one-resistor-open (§9, now with N−1 numbers); C12 pitch and TB1 footprint (BOM, §10 item 3).
- **Open:** 1N3595 reported obsolete / 0 stock / ~70-week lead (BOM line 17 says only "listing seen Dec 7"). Check DigiKey before ordering; any substitute must keep ≤ 1 nA leakage (BAS116/BAV199 at ~5 nA probably do not, §6). TE datasheet Rev E/F reportedly states a 200 ms pulse length: unconfirmed, does not change the overload-multiplier basis.

## 13b. Review log: second Gemini review (summary only, files not attached), Dec 8 (rev B 877b828 → rev B2)
| # | Claim / request | Confirmed? | Change | Before → after |
|---|---|---|---|---|
| 1 | D6 and all timer-node diodes are 1N3595 | Yes, already (D6/D10/D11 1N3595; D7 1N4148 is on TRIG, not the timer) | none | — |
| 2 | Q5 can pre-charge C12 at low bus | Partly (bus parked < 7.15 V → C12 1.75 V; no self-trip) | R20 100k → 15k ½ W | Q5 threshold 7.15 → 1.6 V SW_D; worst next stop 60.3 → 50.5 % |
| 3 | R22 shifts trip to 3.62 s / 193 W | No: R22 already in R_C = 137k | documented (§6) | 3.43 s / 191 W (unchanged) |
| 4 | TL783 dropout 10–15 V | No at our 45 mA (Fig. 10 typ ~4.5 V; 10–12.5 V is 500–700 mA); no dropout spec in the table | bench minimum supply 25 V (guaranteed Vl − VO ≥ 10 V) | "~20 V" → 25 V min, 28–30 V preferred |
| 5 | Machined-pin socket; ESD R on the dash LED | Yes (cheap hardening) | Mill-Max 110-43-308-41-001000; R36 470 Ω J7-2 → U5 DIS | dash 5.4 → 4.3 mA |
| 6 | TC4422 → MCP1407-E/P | Pinout identical (1/8 VDD, 2 IN, 3 NC, 4/5 GND, 6/7 OUT); VIH 2.4 / VIL 0.8 V both; R_OH/R_OL 2.8/2.5 Ω max | U4 swapped | edges ~150/200 → ~160/210 ns; $4.60 → $1.70 |
| 7 | Drop Keystone TPs and optos | approved | TP1–13 = wire loops; U6, U7, J5, R28, R30 deleted | −$4.29 |
| 8 | Salvaged heatsink/cage/wire at $0 with specs | approved | BOM MECH rows at $0 + minimum specs (§10a) | mech $41.30 → $15.30 |
| 9 | Option B 3 × 100 W, 4.7–5 Ω | prepared, not applied | §10b, `calc/timer_tune.py` "optB" | total $129.77 (A) vs ≈ $111.79 (B); bus 47.3 → 50.1 V at 1.6 kW |

**Sign-off (Dec 8):** Gemini reviewed rev B2 (`9b6259a`) and signed off: "approved to order". Two build notes added
from that review (§10a: resistor-plate spacers/air gap, MCP1407 paired pins). The rev B / B2 safety values in §10 were **approved by Kevin Dec 8** (in chat, after the sign-off).
