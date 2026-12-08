#!/usr/bin/env python3
"""Dump-circuit latch timer: asymmetric RC thermal model (Dec 7, 2026). Prints the tuning, the
worst-stop margins and the trip-time table vs TE's HS-series overload curve (lit. 1773035).
FLOW high -> D10 -> R_C charges C12 toward VH; FLOW low -> R_D -> D11 discharges toward VL.
U5 (TLC555) trips at 2/3 Vcc."""
import math
VCC = 11.8            # TL783 nominal
VD = 0.45             # 1N4148 at 1-20 uA
VH = VCC - VD         # charge target (FLOW high = Vcc via R22 10k, negligible)
VL = 0.05 + VD        # discharge floor (Q5 sat + diode)
VTH = 2 / 3 * VCC
C = 4.7e-6
R_DUMP = 1.5
P_DUMP = 43.5**2 / R_DUMP         # 1261 W total
P_NOHS = 2 * 50.0                 # TE "Without Heatsink" 2 x 50 W

# --- tune: 100 % duty trips at 3.0 s; continuous duty at P_NOHS sits exactly at threshold
tc = 3.0 / math.log((VH - VL) / (VH - VTH))         # start from VL
d_c = P_NOHS / P_DUMP
td = tc * (1 - d_c) * (VTH - VL) / (d_c * (VH - VTH))
RC_ideal, RD_ideal = tc / C, td / C
RC, RD = 649e3, 2 * 8.06e6     # chosen E96 values (R_D = two in series); see SPEC §6
tc, td = RC * C, RD * C

def step(v, d, dt):
    return v + (d * (VH - v) / tc - (1 - d) * (v - VL) / td) * dt

def trip_time(d, v0=VL, tmax=600):
    v, t, dt = v0, 0.0, 1e-3
    while t < tmax:
        v = step(v, d, dt); t += dt
        if v >= VTH: return t
    return None

# TE overload curve, read from the graph (multiple of rated power vs seconds)
PTS = [(0.1,25),(1,25),(2,13),(3,9),(4,6.5),(5,5),(6,4.6),(7,4.2),(8,3.8),(9,3.4),(10,3.0),(11,2.8),
       (12,2.7),(13,2.6),(14,2.4),(20,2.2),(25,2.0),(30,1.9),(40,1.8),(60,1.6)]
def mult(t):
    for (a,x),(b,y) in zip(PTS, PTS[1:]):
        if a <= t <= b: return x + (y - x) * (t - a) / (b - a)
    return 1.0   # beyond 60 s: rated power only

def stop(decel_g, v0_mph=10, mass_kg=145.0, eff=1.0, rot=1.05, jerk=1.5, v_start=VL):
    """Single stop, pack disconnected. All braking power to the bus (eff 1.0, +5 % rotating inertia:
    conservative). Jerk-limited decel ramp (1.5 g/s, approved). Duty = P_regen / P_dump (cap 1)."""
    g = 9.81; v = v0_mph * 0.44704; a = 0.0; t = 0.0; dt = 1e-3; x = v_start; peak = x; e = 0.0
    while v > 0:
        a = min(decel_g * g, a + jerk * g * dt)
        p = mass_kg * rot * a * v * eff
        d = min(1.0, p / P_DUMP); e += p * dt
        x = step(x, d, dt); peak = max(peak, x)
        v -= a * dt; t += dt
    for _ in range(3000):           # tail: keep cooling 3 s, peak already passed
        x = step(x, 0, dt)
    return peak, t, e

if __name__ == "__main__":
    print(f"ideal R_C {RC_ideal/1e3:.0f}k R_D {RD_ideal/1e6:.2f}M | chosen R_C 649k, R_D 2 x 8.06M = {RD/1e6:.2f}M")
    print(f"tau_c {tc:.2f} s, tau_d {td:.1f} s, VH {VH:.2f} V, VL {VL:.2f} V, VTH {VTH:.2f} V")
    print(f"continuous duty at threshold: {d_c*100:.1f} % = {d_c*P_DUMP:.0f} W")
    print("\nWORST SINGLE STOPS (pack disconnected, 10 mph, 145 kg / 320 lb, all braking power to the dump)")
    for gg in (0.30, 0.18):
        for v0, lbl in ((VL, "from rest"), (VL + 50e-9 * RD, "D6 leak 50 nA")):
            pk, t, e = stop(gg, v_start=v0)
            print(f"  {gg:.2f} g {lbl:14s}: stop {t:.2f} s, energy {e/1e3:.2f} kJ, timer peak {pk:.2f} V = "
                  f"{pk/VTH*100:.0f} % of trip ({(pk-VL)/(VTH-VL)*100:.0f} % of the rise)")
    print("\nREPEATED 0.18 g stops from 10 mph, every N s (x20):")
    for per in (8, 12, 15, 20, 30):
        x = VL; tripped = None
        for k in range(20):
            pk, t, e = stop(0.18, v_start=x)
            # re-run to get end state: simulate stop then rest
            g = 9.81; v = 4.4704; a = 0; dt = 1e-3; tt = 0
            while v > 0:
                a = min(0.18*g, a + 1.5*g*dt); p = 145*1.05*a*v; x = step(x, min(1, p/P_DUMP), dt)
                if x >= VTH and tripped is None: tripped = k + 1
                v -= a*dt; tt += dt
            for _ in range(int((per - tt)/dt)): x = step(x, 0, dt)
        print(f"  every {per:2d} s ({1.2e3*0+e/per:.0f} W avg): {'TRIPS at stop %d' % tripped if tripped else 'no trip'}")
    print("\nTRIP TIME vs TE overload curve (per resistor, 631 W at 100 % duty)")
    print(" duty | P/resistor | trip s | allowed @100 W basis (std heatsink) | allowed @50 W basis (no heatsink)")
    for d in (1, .9, .8, .7, .6, .5, .4, .3, .2, .15, .1, .079, .07):
        t = trip_time(d); p = d * P_DUMP / 2
        if t is None:
            print(f" {d*100:4.1f}% | {p:5.0f} W | never  | continuous: {'OK' if p <= 100 else 'OVER'} / {'OK' if p <= 50 else 'OVER'}")
            continue
        a100, a50 = mult(t) * 100, mult(t) * 50
        print(f" {d*100:4.1f}% | {p:5.0f} W | {t:6.1f} | {a100:5.0f} W {'OK  ' if p <= a100 else 'OVER'} | {a50:5.0f} W {'OK' if p <= a50 else 'OVER'}")
