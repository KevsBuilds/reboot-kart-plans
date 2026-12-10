# Gemini round 4 prompt (final pre-order check)
Attach with it: SPEC.md, BOM.csv, schematic PDF export, calc/ (chatter.py output if handy).

```
You are reviewing a regen-dump (brake chopper) circuit for a 12S LiFePO4 (40.8 V resting max, 43.8 V absolute max) hoverboard-motor go-kart, rev B2. Files attached: SPEC.md, schematic PDF, BOM.csv. Use refdes from the schematic and cite datasheet page/figure for every claim. Say "not verifiable" rather than guess.

Facts you must NOT contradict (they are in SPEC.md): the charger stops at ~41.0 V, the pack rests at ~40.5 V, arming is blocked above 40.8 V; 43.8 V only occurs if the charger is left on. Dump V_OFF 41.60 V, V_ON 43.47 V (approved). With the pack disconnected, regen at the 0.30 g ceiling can push the bus to ~47 V. Q2 is in series with Q1 as an independent kill; failure modes are in SPEC section 9 and are already covered by a pre-ride TEST: do not re-report those unless you find a case section 9 misses.

Previous rounds fixed: heatsink isolation, timer leakage, power-up SET, Vgs clamps, chatter and Kelvin sense, bus TVS, TB1, remote LED, N-1 resistor margin.

Check:
1. Q1/Q2 SOA for <= 3.4 s on the 2.5 C/W FET heatsink (MPNs are in BOM.csv): show I, Vds, P, Zthjc(3.4 s), Tj.
2. HSC1005R6J x4 on one ~300 x 200 x 3 mm Al plate (60,000 mm2 shared, not 99,500 mm2 each): is TE's overload-multiplier basis (50 W base, ~7.5x at 3.4 s) still valid? If a newer TE datasheet revision states a pulse length for the Pulse Energy graph, quote it with page number.
3. 1N3595 (D6/D10/D11) is reported obsolete: confirm, and propose an in-stock replacement with leakage <= 1 nA at the timer node's voltage and temperature (timer leakage analysis is SPEC section 6). BAS116/BAV199 (~5 nA) are only acceptable if you show the trip shift stays within SPEC's budget.
4. Any BOM.csv MPN vs schematic symbol vs footprint mismatch, or part that is NRND/obsolete (C12 R60DR52205040J, MCP1407-E/P, YK9010423000G, HSC1005R6J, MFP-25BRD52 resistors).
5. Any remaining reason you would refuse to order this version.

Format: table of # / finding / severity (blocker, fix, nit) / proposed change with before -> after values.
```
