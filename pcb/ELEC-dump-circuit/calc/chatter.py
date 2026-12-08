#!/usr/bin/env python3
"""Dump turn-on bus dip vs comparator hysteresis (Dec 8, 2026; Gemini review item 5).

Model: motor-board caps (C_M, ESR_M) with regen current I_R in --- wiring (R_w, L_w, split equally
between + and - leads) --- dump-local caps (C1 220 uF + C2/C3 2 uF film) --- RL (1.4 ohm, 2 uH)
switched on at t = 0 from 43.5 V. The SENSE divider sees the bus through its 8.4 us RC filter.

"Parasitic dip" = how far the filtered SENSE (in bus volts) falls beyond the real fall of the
motor-board capacitor voltage. If it exceeds the hysteresis, the comparator turns off before the
bus has really dropped: burst-chopping. Two sense points:
  local  : R7 top at the dump's own +BUS terminal (rev A)
  kelvin : R7 top on a separate wire to the motor-board cap + terminal (rev B); the GND
           reference stays the dump's local GND, so the - lead drop still counts.
Run: python3 calc/chatter.py
"""
import math

def run(r_w, sense, esr_c1=0.06, c_m=2e-3, esr_m=0.015, i_r=18.0, t_end=400e-6):
    dt = 5e-9
    l_w = max(r_w / 5.2e-3 * 0.5e-6, 0.1e-6)     # ~0.5 uH per metre of 12 AWG pair, 5.2 mohm/m
    rl, l_rl = 1.4, 2e-6
    c1, c2, esr_c2 = 220e-6, 2e-6, 0.005
    tau_f = 8.4e-6
    v_m = v_c1 = v_c2 = 43.5        # capacitor (ideal) voltages
    i_w = i_r                       # steady state: regen flows to the dump side? no: pack off, dump off
    i_w = 0.0                       # dump off before t=0, regen charges C_M only
    i_l = 0.0
    filt = None; dip_max = 0.0; vm0 = v_m
    t = 0.0
    while t < t_end:
        # local node voltage (+ minus -), solving the node with the two local caps and their ESRs
        # node: (v_c1 - v)/esr_c1 + (v_c2 - v)/esr_c2 + i_w - i_l = 0
        g = 1 / esr_c1 + 1 / esr_c2
        v_loc = (v_c1 / esr_c1 + v_c2 / esr_c2 + i_w - i_l) / g
        # motor-side terminal voltage (cap + ESR), current into C_M = i_r - i_w
        v_mt = v_m + (i_r - i_w) * esr_m
        # local GND sits above motor GND by i_w * r_w/2; local + sits below motor + by i_w * r_w/2
        if sense == "local":
            v_s = v_loc
        else:                       # kelvin +: motor + terminal referred to the local GND
            v_s = v_mt - i_w * r_w / 2 - l_w / 2 * 0     # inductive part of the - lead ignored (slow)
        filt = v_s if filt is None else filt + (v_s - filt) * dt / tau_f
        real_fall = vm0 - v_m
        dip_max = max(dip_max, (43.5 - filt) - real_fall)
        # integrate
        di_w = (v_mt - v_loc - i_w * r_w) / l_w
        di_l = (v_loc - i_l * rl) / l_rl
        v_m += (i_r - i_w) / c_m * dt
        v_c1 += (v_loc - v_c1) / esr_c1 / c1 * dt
        v_c2 += (v_loc - v_c2) / esr_c2 / c2 * dt
        i_w += di_w * dt; i_l += di_l * dt
        t += dt
    return dip_max

if __name__ == "__main__":
    print("Parasitic SENSE dip at dump turn-on (bus volts), I_load 31 A, regen 18 A, C_M 2 mF / 15 mohm")
    print(" wiring R (+ and - leads) | C1 ESR | local sense | kelvin + sense | vs hyst rev A 1.00 V / rev B 1.87 V")
    for r_w in (0.005, 0.010, 0.035, 0.050):
        for esr in (0.06, 0.17):
            a = run(r_w, "local", esr); b = run(r_w, "kelvin", esr)
            fa = "CHATTER" if a >= 1.0 else "ok"
            fb = "CHATTER" if b >= 1.87 else "ok"
            print(f"  {r_w*1e3:4.0f} mohm              | {esr*1e3:3.0f} m  | {a:5.2f} V     | {b:5.2f} V        |"
                  f" A local: {fa:7s}  B kelvin: {fb} (margin {1.87-b:+.2f} V)")
