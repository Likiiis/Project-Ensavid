#!/usr/bin/env python3
"""Hover thrust budget of the tailsitter: thrust-to-weight over the pack for candidate motors (docs/hardware.md).

From one manufacturer bench point (100 % throttle on the target pack: thrust T0, pack current I0, voltage V0) the
prop speed follows the back EMF, n ~ V - I Rm (Rm: the motor's winding resistance), and the prop sets T ~ n^2 and
I ~ n^2 (P ~ n^3). Both motors draw from one pack through R (pack + wiring): V = Vrest - 2 R I. With Rm = 0 this is
T ~ V^2, I ~ V^2 and the loaded voltage solves the quadratic V = Vrest - 2 R I0 (V/V0)^2. On top:
INSTALL_FACTOR for what the bench does not see (slipstream over the wing and nacelle, another ESC, air density, a hot
motor, prop spread), and the autopilot limits (Q_M_SPIN_MAX with Q_M_THST_EXPO, hover throttle clamp 0.6875).

    python3 tools/thrust.py                     # all candidates, pianka and aero masses
    python3 tools/thrust.py --motor xing2-2809 --mass 1.6 --mohm 60 --install 0.85
"""
import argparse
import math

# name: (description, cells, T0 kg, I0 A, V0 V, Rm ohm, motor mass g, source)
MOTORS = {
    "a2212": ("A2212 1400KV, 8x4 (installed now)", 3, 0.700, 15.0, 11.1, 0.08, 50,
              "typical catalog value, Rm estimated; the pianka did not lift with both at 100 % for 40 s"),
    "at2312": ("T-Motor AT2312 Long Shaft KV1150, APC 8x6", 4, 1.222, 22.44, 14.53, 0.075, 60,
               "T-Motor bench table, 100 % row; Rm 75 mOhm"),
    "xing2-2809": ("iFlight XING2 2809 1250KV, HQ 8x4x3", 4, 1.405, 25.0, 14.9, 0.065, 61,
                   "iFlight 6S table, interpolated to 62 % duty (14.9 V on the motor), current = power / 14.9 V; "
                   "Rm 65 mOhm"),
    "v2808": ("T-Motor Velox V2808 1300KV, Gemfan 8040-3", 4, 1.554, 32.7, 14.9, 0.055, 61,
              "T-Motor 6S table, 60 % row (14.9 V on the motor), current = 487 W / 14.9 V; Rm not published, "
              "55 mOhm like other 2807/2808 1300KV"),
    "x2216": ("SunnySky X2216 KV1100, APC 8x6", 4, 1.200, 28.0, 14.8, 0.054, 69,
              "SunnySky table, 14.8 V block; Rm 54 mOhm"),
    "at2317-1250": ("T-Motor AT2317 Long Shaft KV1250, APC 8x6", 4, 1.451, 30.61, 14.49, 0.052, 79,
                    "T-Motor bench table, 100 % row on 4S; Rm 52 mOhm; 78 C after 3 min at 100 %"),
    "at2317-3s": ("T-Motor AT2317 Long Shaft KV1400, APC 8x6", 3, 1.172, 28.34, 10.76, 0.035, 80,
                  "T-Motor bench table, 100 % row on 3S; Rm 35 mOhm; 93 C after 3 min at 100 %"),
    "at2317-4s": ("T-Motor AT2317 Long Shaft KV1400, APC 8x6", 4, 1.703, 44.70, 14.68, 0.035, 80,
                  "T-Motor bench table, 100 % row on 4S: 44.7 A, over the 35 A ESC and the FC current sensor"),
    "at2317-4s-75": ("T-Motor AT2317 Long Shaft KV1400, APC 8x6, capped at 75 % (Q_M_SPIN_MAX 0.75)", 4, 1.309, 27.02,
                     14.91, 0.0, 80, "T-Motor bench table, 75 % row on 4S (pack current); with the cap the hover "
                     "requirement is 1.45 of the capped thrust, not 1.58"),
    "as2317": ("T-Motor AS2317 Long Shaft KV1400, APC 8x6", 3, 1.153, 30.55, 11.31, 0.0352, 81,
               "T-Motor bench table, 100 % row on 3S; Rm 35.2 mOhm, peak 48 A (180 s)"),
}
# all-up mass without the two motors, with a 3S 2200 mAh pack: pianka weighed 1.25 kg with two ~50 g A2212, aero from
# the CAD model (1.45 kg with two ~60 g motors). A 4S 2200 mAh pack (Ovonic 120C: ~240 g) adds ~55 g over 3S.
# Weigh them and pass --mass.
FRAME_3S = {"pianka": 1.15, "aero": 1.33}
PACK_4S_EXTRA = 0.055


def masses_for(motor):
    """All-up mass per airframe with this motor pair and its pack."""
    _, cells, *_, grams, _ = MOTORS[motor]
    return {name: kg + 2 * grams / 1000.0 + (PACK_4S_EXTRA if cells == 4 else 0.0) for name, kg in FRAME_3S.items()}
CELLS_REST = (("full", 4.20), ("half", 3.85), ("end", 3.60))   # resting LiPo cell voltage
INSTALL_FACTOR = 0.90          # installed / bench thrust until measured (docs/hardware.md)
# pack + wiring: a fresh 4S 1800-2200 mAh pack of 60C and up measures ~3-5 mOhm per cell (12-20 mOhm), XT60, leads and
# the FC current shunt add ~5 mOhm; 40 mOhm is a worn or cheap pack. Measure it: motortest prints it.
PACK_OHM = 0.025
SPIN_MAX, THST_EXPO = 0.95, 0.65
HOVER_MAX = 0.6875             # AP_MOTORS_THST_HOVER_MAX
MOTORS_N = 2


def loaded_voltage(v_rest, i0, v0, ohm, n=MOTORS_N):
    """Pack voltage with n motors at full throttle: a V^2 + V - Vrest = 0, a = n R I0 / V0^2."""
    a = n * ohm * i0 / (v0 * v0)
    if a <= 0:
        return v_rest
    return (-1.0 + math.sqrt(1.0 + 4.0 * a * v_rest)) / (2.0 * a)


def spin_max_fraction(spin_max=SPIN_MAX, expo=THST_EXPO):
    """Share of full thrust the autopilot can command (thrust curve of AP_MotorsMulticopter)."""
    return (1.0 - expo) * spin_max + expo * spin_max * spin_max


def required_tw(spin_max=SPIN_MAX, expo=THST_EXPO):
    """Full-throttle thrust-to-weight that keeps the hover inside the hover throttle clamp."""
    return 1.0 / (HOVER_MAX * spin_max_fraction(spin_max, expo))


def operating_point(v_rest, i0, v0, ohm, rm, n=MOTORS_N):
    """(loaded V, speed ratio n/n0, current per motor) at full throttle with n motors on the pack."""
    if rm <= 0:
        v = loaded_voltage(v_rest, i0, v0, ohm, n)
        return v, v / v0, i0 * (v / v0) ** 2
    ratio = 1.0
    for _ in range(500):
        amps = i0 * ratio * ratio
        v = v_rest - n * ohm * amps
        ratio = 0.5 * ratio + 0.5 * (v - amps * rm) / (v0 - i0 * rm)
    amps = i0 * ratio * ratio
    return v_rest - n * ohm * amps, ratio, amps


def point(motor, cell_v, ohm=PACK_OHM, install=INSTALL_FACTOR):
    """(loaded V, installed thrust kg per motor, current A per motor) at full throttle, both motors."""
    _, cells, t0, i0, v0, rm, _, _ = MOTORS[motor]
    v, ratio, amps = operating_point(cells * cell_v, i0, v0, ohm, rm)
    return v, t0 * ratio * ratio * install, amps


def table(motors, masses, ohm=PACK_OHM, install=INSTALL_FACTOR):
    need = required_tw()
    lines = ["installed thrust = bench x %.2f, pack + wiring %.0f mOhm, both motors at 100 %%; "
             "hover needs >= %.2f (clamp %.4f, Q_M_SPIN_MAX %.2f)" % (install, ohm * 1000, need, HOVER_MAX, SPIN_MAX)]
    for m in motors:
        desc, cells, *_rest, source = MOTORS[m]
        frames = masses if masses else masses_for(m)
        lines.append("")
        lines.append("%s, %dS (%s)" % (desc, cells, source))
        lines.append("  pack   V/cell  loaded V  thrust/motor  A/motor  " + "  ".join("%s %.2f kg" % kv for kv in frames.items()))
        for name, cv in CELLS_REST:
            v, t, i = point(m, cv, ohm, install)
            tws = ["%5.2f%s" % (2 * t / kg, " " if 2 * t / kg >= need else "!") for kg in frames.values()]
            lines.append("  %-5s  %.2f    %5.2f     %5.0f g      %4.1f     %s" % (name, cv, v, t * 1000, i,
                                                                                "        ".join(tws)))
    lines.append("")
    lines.append("! below the hover requirement")
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--motor", choices=sorted(MOTORS), action="append", help="default: all")
    ap.add_argument("--mass", type=float, action="append", help="all-up mass kg (repeatable); default pianka and aero")
    ap.add_argument("--mohm", type=float, default=PACK_OHM * 1000, help="pack + wiring resistance (motortest prints it)")
    ap.add_argument("--install", type=float, default=INSTALL_FACTOR, help="installed / bench thrust")
    args = ap.parse_args()
    masses = None
    if args.mass:
        masses = {("mass%d" % n if len(args.mass) > 1 else "mass"): m for n, m in enumerate(args.mass, 1)}
    print("\n".join(table(args.motor or list(MOTORS), masses, args.mohm / 1000.0, args.install)))


if __name__ == "__main__":
    main()
