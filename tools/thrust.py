#!/usr/bin/env python3
"""Hover thrust budget of the tailsitter: thrust-to-weight over the pack for candidate motors (docs/hardware.md).

From one manufacturer bench point (100 % throttle on the target pack: thrust T0, pack current I0, voltage V0) the
thrust and current scale with the motor voltage squared (prop: T ~ n^2, P ~ n^3, motor: n ~ V). Both motors draw from
one pack through R (pack + wiring), so the loaded voltage solves V = Vrest - 2 R I0 (V/V0)^2, a quadratic. On top:
INSTALL_FACTOR for what the bench does not see (slipstream over the wing and nacelle, another ESC, air density, a hot
motor, prop spread), and the autopilot limits (Q_M_SPIN_MAX with Q_M_THST_EXPO, hover throttle clamp 0.6875).

    python3 tools/thrust.py                     # all candidates, pianka and aero masses
    python3 tools/thrust.py --motor xing2-2809 --mass 1.6 --mohm 60 --install 0.85
"""
import argparse
import math

# name: (description, cells, T0 kg, I0 A, V0 V, motor mass g, source)
MOTORS = {
    "a2212": ("A2212 1400KV, 8x4 (installed now)", 3, 0.700, 15.0, 11.1, 50,
              "typical catalog value; the pianka did not lift with both at 100 % for 40 s"),
    "at2312": ("T-Motor AT2312 Long Shaft KV1150, APC 8x6", 4, 1.222, 22.44, 14.53, 60,
               "T-Motor bench table, 100 % row"),
    "xing2-2809": ("iFlight XING2 2809 1250KV, HQ 8x4x3", 4, 1.405, 25.0, 14.9, 61,
                   "iFlight 6S table, interpolated to 62 % duty (14.9 V on the motor), current = power / 14.9 V"),
    "v2808": ("T-Motor Velox V2808 1300KV, Gemfan 8040-3", 4, 1.554, 32.7, 14.9, 61,
              "T-Motor 6S table, 60 % row (14.9 V on the motor), current = 487 W / 14.9 V"),
    "x2216": ("SunnySky X2216 KV1100, APC 8x6", 4, 1.200, 28.0, 14.8, 69,
              "SunnySky table, 14.8 V block"),
}
# all-up mass with a 4S pack (3S for the A2212): pianka weighed 1.25 kg with A2212 and 3S, +20 g motors, +70 g pack;
# aero from the CAD model (1.45 kg with the heavier motors) + 70 g pack. Weigh them and pass --mass.
MASSES = {"pianka": 1.34, "aero": 1.52}
MASSES_3S = {"pianka": 1.25, "aero": 1.45}
CELLS_REST = (("full", 4.20), ("half", 3.85), ("end", 3.60))   # resting LiPo cell voltage
INSTALL_FACTOR = 0.90          # installed / bench thrust until measured (docs/hardware.md)
PACK_OHM = 0.040               # pack + wiring + connectors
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


def point(motor, cell_v, ohm=PACK_OHM, install=INSTALL_FACTOR):
    """(loaded V, installed thrust kg per motor, current A per motor) at full throttle, both motors."""
    _, cells, t0, i0, v0, _, _ = MOTORS[motor]
    v = loaded_voltage(cells * cell_v, i0, v0, ohm)
    scale = (v / v0) ** 2
    return v, t0 * scale * install, i0 * scale


def table(motors, masses, ohm=PACK_OHM, install=INSTALL_FACTOR):
    need = required_tw()
    lines = ["installed thrust = bench x %.2f, pack + wiring %.0f mOhm, both motors at 100 %%; "
             "hover needs >= %.2f (clamp %.4f, Q_M_SPIN_MAX %.2f)" % (install, ohm * 1000, need, HOVER_MAX, SPIN_MAX)]
    for m in motors:
        desc, cells, *_rest, source = MOTORS[m]
        frames = masses if masses else (MASSES if cells == 4 else MASSES_3S)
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
