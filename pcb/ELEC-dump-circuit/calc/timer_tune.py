#!/usr/bin/env python3
"""Dump-circuit latch timer: asymmetric RC thermal model, rev B (Dec 8, 2026).

FLOW high -> R22 + D10 + R23 charges C12 toward VH; FLOW low -> R31 + D11 discharges toward VL.
U5 (TLC555) trips at 2/3 Vcc. Rev B adds the leakage model asked for in the Gemini review:
steering/reset diode leakage (D6, D10, D11), C12 insulation resistance and a 50 Mohm perfboard leak,
at 25/50/70 C, and compares rev A (4.7 uF / 16.1 M / 1N4148 / 2 x 3R) with rev B
(22 uF / 1.78 M / 1N3595 / 4 x 5R6). Run: python3 calc/timer_tune.py
"""
import math

VCC = 11.8                      # TL783 nominal
VTH = 2 / 3 * VCC               # TLC555 THR level
VD = 0.45                       # steering diode at 1-50 uA
VH = VCC - VD                   # charge target (FLOW high)
VL = 0.05 + VD                  # discharge floor (Q5 sat + diode)
R22 = 10e3                      # FLOW pull-up, in series with the charge path
G = 9.81

# Diode reverse leakage, datasheet max, extrapolated between the two spec points (exponential in T):
#  1N4148 (Vishay 81857): 25 nA @ 20 V 25 C, 50 uA @ 20 V 150 C        -> x2 every 11.4 K
#  1N3595 (Central / onsemi): 1 nA @ 125 V 25 C, 500 nA @ 125 V 125 C  -> x2 every 11.2 K
DIODES = {"1N4148": (25e-9, 2000 ** (1 / 125)), "1N3595": (1e-9, 500 ** (1 / 100))}
def i_diode(kind, t):
    i25, k = DIODES[kind]
    return i25 * k ** (t - 25)

# C12 insulation resistance: KEMET R60 (PET) >= 5000 s for C > 0.33 uF at 25 C; PET IR falls ~10x
# from 25 to 70 C, modelled as 10^(-(T-25)/45).
def r_ins(c, t):
    return 5000 / c * 10 ** (-(t - 25) / 45)

R_BOARD = 50e6                  # perfboard / flux leak (review: assume 50 Mohm)

REV = {
    # C12, R_C (= R23 + R22), R_D, steering diodes, load resistance, number of load resistors
    "A": dict(C=4.7e-6, RC=649e3 + R22, RD=2 * 8.06e6, diode="1N4148", RL=1.5, n=2),
    "B": dict(C=22e-6, RC=127e3 + R22, RD=1.78e6, diode="1N3595", RL=1.4, n=4),
    # Option B load (NOT applied; decide after Dec 13): 3 x TE HSC1004R7J = 1.567 ohm, slow end 3 x 50 W.
    # R23 115k / R31 2.15M passes the strict 50 W overload basis; worst stop then ~60.5 % (rule 60 %).
    "optB": dict(C=22e-6, RC=115e3 + R22, RD=2.15e6, diode="1N3595", RL=4.7 / 3, n=3),
}

class Timer:
    def __init__(self, rev, temp=25, board=None, cfac=1.0):
        p = REV[rev]
        self.c = p["C"] * cfac; self.rc = p["RC"]; self.rd = p["RD"]
        self.p_dump = 43.5 ** 2 / p["RL"]
        self.il = i_diode(p["diode"], temp)
        self.rins = r_ins(p["C"], temp)
        self.board = board      # None, "+12V" (worst for self-trip) or "GND" (worst for slow trip)

    def dv(self, v, d):
        i = d * (VH - v) / self.rc - (1 - d) * (v - VL) / self.rd
        i += self.il                        # D6 reverse, +12V -> TIMER, always
        i += d * self.il                    # D11 reverse while FLOW high (into TIMER via R_D)
        i -= (1 - d) * self.il              # D10 reverse while FLOW low (out of TIMER via R_C)
        i -= v / self.rins                  # C12 insulation resistance
        if self.board == "+12V": i += (VCC - v) / R_BOARD
        if self.board == "GND":  i -= v / R_BOARD
        return i / self.c

    def rest(self):
        """Resting level with no current flowing (d = 0)."""
        lo, hi = 0.0, VCC
        for _ in range(60):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if self.dv(m, 0) > 0 else (lo, m)
        return lo

    def trip_time(self, d, v0=None, tmax=900):
        v = self.rest() if v0 is None else v0; t = 0.0; dt = 2e-3
        while t < tmax:
            v += self.dv(v, d) * dt; t += dt
            if v >= VTH: return t
        return None

    def threshold_watts(self):
        """Continuous dump power that settles exactly at the trip level."""
        lo, hi = 0.0, 1.0
        for _ in range(50):
            m = (lo + hi) / 2
            lo, hi = (lo, m) if self.dv(VTH, m) > 0 else (m, hi)
        return lo * self.p_dump

    def stop(self, decel_g, v0_mph=10, mass=145.0, rot=1.05, jerk=1.5, v_start=None):
        """Single stop, pack disconnected, all braking power to the dump (eff 1.0, +5 % rotating
        inertia), jerk-limited 1.5 g/s. Returns peak timer level as a fraction of VTH."""
        v = v0_mph * 0.44704; a = 0.0; dt = 1e-3
        x = self.rest() if v_start is None else v_start; peak = x
        while v > 0:
            a = min(decel_g * G, a + jerk * G * dt)
            d = min(1.0, mass * rot * a * v / self.p_dump)
            x += self.dv(x, d) * dt; peak = max(peak, x); v -= a * dt
        return peak / VTH

# TE overload curve (lit. 1773035, "Power Overload"), multiple of rated power vs seconds, read from graph
PTS = [(0.1, 25), (1, 25), (2, 13), (3, 9), (4, 6.5), (5, 5), (6, 4.6), (7, 4.2), (8, 3.8), (9, 3.4), (10, 3.0),
       (11, 2.8), (12, 2.7), (13, 2.6), (14, 2.4), (20, 2.2), (25, 2.0), (30, 1.9), (40, 1.8), (60, 1.6)]
def mult(t):
    for (a, x), (b, y) in zip(PTS, PTS[1:]):
        if a <= t <= b: return x + (y - x) * (t - a) / (b - a)
    return 1.0

def leak_table(rev):
    base = Timer(rev)
    t100 = base.trip_time(1.0); w0 = base.threshold_watts()
    print(f"\nREV {rev}: C12 {REV[rev]['C']*1e6:.1f} uF, R_C {REV[rev]['RC']/1e3:.0f}k, R_D {REV[rev]['RD']/1e6:.2f}M, "
          f"{REV[rev]['diode']}; no leakage: 100 % trip {t100:.2f} s, slow end {w0:.0f} W")
    print("  T  | board leak   | diode I | rest % trip | 100 % trip (shift) | slow end W (shift) | worst stop 0.18 g C-5 % | self-trip?")
    for temp in (25, 50, 70):
        for board in ("+12V", "GND"):
            t = Timer(rev, temp, board)
            r = t.rest(); tt = t.trip_time(1.0); w = t.threshold_watts()
            ws = Timer(rev, temp, board, cfac=0.95).stop(0.18)
            st = "YES" if r >= VTH else "no"
            print(f"  {temp:2d} | 50M to {board:4s} | {t.il*1e9:6.1f}n | {r/VTH*100:5.1f} %     | {tt:5.2f} s ({(tt/t100-1)*100:+5.1f} %) |"
                  f" {w:5.0f} W ({(w/w0-1)*100:+6.1f} %)  | {ws*100:4.0f} %                   | {st}")

def stops_table(rev):
    print(f"\nREV {rev}: WORST SINGLE STOPS (pack disconnected, 10 mph, 145 kg, all braking power to the dump)")
    for gg in (0.30, 0.18):
        nom = Timer(rev).stop(gg)
        cm = Timer(rev, cfac=0.95).stop(gg)
        cp = Timer(rev, cfac=1.05).stop(gg)
        hot = Timer(rev, 70, "+12V", cfac=0.95).stop(gg)
        print(f"  {gg:.2f} g: nominal {nom*100:3.0f} %, C-5 % {cm*100:3.0f} %, C+5 % {cp*100:3.0f} %, "
              f"worst (C-5 %, 70 C, 50M to +12V) {hot*100:3.0f} %  (rule <= 60 %)")

def overload_table(rev):
    t = Timer(rev); n = REV[rev]["n"]
    print(f"\nREV {rev}: TRIP TIME vs TE overload curve (per resistor, {t.p_dump/n:.0f} W at 100 %)")
    print("  duty | W/resistor | trip s | allowed x100 W (TE basis) | allowed x50 W (strict)")
    for d in (1, .9, .8, .7, .6, .5, .4, .3, .2, .18, .16, .15, .14, .1):
        tt = t.trip_time(d); p = d * t.p_dump / n
        if tt is None:
            print(f"  {d*100:4.0f} | {p:5.0f} W    | never  | continuous {'OK' if p <= 100 else 'OVER'}             | {'OK' if p <= 50 else 'OVER'}")
            continue
        a, b = mult(tt) * 100, mult(tt) * 50
        print(f"  {d*100:4.0f} | {p:5.0f} W    | {tt:6.1f} | {a:5.0f} W {'OK' if p <= a else 'OVER'}                | {b:5.0f} W {'OK' if p <= b else 'OVER'}")

def repeated(rev):
    print(f"\nREV {rev}: REPEATED 0.18 g stops from 10 mph, pack disconnected, every N s (x20):")
    for per in (8, 12, 15, 20, 30):
        t = Timer(rev); x = t.rest(); tripped = None; e = 0.0
        for k in range(20):
            v = 4.4704; a = 0.0; dt = 1e-3; tt = 0.0
            while v > 0:
                a = min(0.18 * G, a + 1.5 * G * dt); p = 145 * 1.05 * a * v; e += p * dt
                x += t.dv(x, min(1, p / t.p_dump)) * dt
                if x >= VTH and tripped is None: tripped = k + 1
                v -= a * dt; tt += dt
            for _ in range(int((per - tt) / dt)): x += t.dv(x, 0) * dt
        print(f"  every {per:2d} s ({e/20/per:.0f} W avg): {'TRIPS at stop %d' % tripped if tripped else 'no trip'}")

if __name__ == "__main__":
    print(f"VTH {VTH:.2f} V, VH {VH:.2f} V, VL {VL:.2f} V; R_BOARD {R_BOARD/1e6:.0f} Mohm")
    for rev in ("A", "B"):
        leak_table(rev)
    for rev in ("A", "B"):
        stops_table(rev)
    overload_table("B")
    repeated("B")
    print("\n==== OPTION B (not applied): 3 x HSC1004R7J, R23 115k, R31 2.15M ====")
    leak_table("optB"); stops_table("optB"); overload_table("optB"); repeated("optB")
    # Power-up pre-charge (Gemini review 2, item 2): rev B with R20 100k let FLOW float high until
    # SW_D > 7.15 V; a bus parked just below that (Vcc ~2.2 V) charges C12 to ~1.75 V.
    for v0, lbl in ((1.75, "R20 100k, bus parked at 7 V"), (0.55, "R20 15k (rev B2)")):
        w = Timer("B", 70, "+12V", cfac=0.95)
        print(f"first stop after pre-charge to {v0:.2f} V ({lbl}): 0.18 g worst {w.stop(0.18, v_start=v0)*100:.1f} %")
