"""Aerodynamic characteristics implied by the airframe model (sim/airframe.json).

    python -m ensavid.sim.aero [--airframe sim/airframe.json]

    python -m ensavid.sim.aero --alt 300 --temp-offset 15   # airfield 300 m above sea level on a hot day

Prints the trimmed lift/drag polar, stall speed, best glide, trim speed with the tail neutral, static
margin, a level-flight table (throttle, current, climb rate) and the equivalent stability derivatives,
all evaluated with the simulation's own force model (the sum of the surfaces). Then compares them with the airspeeds ArduPlane will use: AIRSPEED_MIN,
AIRSPEED_CRUISE, AIRSPEED_MAX, TRIM_THROTTLE and THR_MAX from the parameter files, firmware default
when the files do not set them. Re-run after replacing the estimates with measured values.

Speeds are equivalent airspeeds (EAS), what the pitot measures and what AIRSPEED_* mean: the stall
EAS does not change with the air density. Thin air (high field, hot day) only costs propeller thrust,
so it lowers the fastest level-flight EAS and the climb rate.
"""
import argparse
import math
import os
import sys

from .. import ROOT
from ..gcs import params as P
from .model import GRAVITY, RHO, Aircraft, Airframe, air_density, thrust_factor

# ArduPlane 4.7.1 defaults (ArduPlane/config.h) for what the parameter files leave unset
FIRMWARE_DEFAULTS = {"AIRSPEED_MIN": 9.0, "AIRSPEED_CRUISE": 12.0, "AIRSPEED_MAX": 22.0,
                     "TRIM_THROTTLE": 45.0, "THR_MAX": 100.0}
STALL_MARGIN = 1.2          # AIRSPEED_MIN at least this times the stall speed
OK, WARN = "OK", "WARN"
PROBE_SPEED = 10.0          # the coefficients do not depend on it (no slipstream, motors off)


class _Probe:
    """The simulation's own force model, evaluated in steady flight with the motors off."""

    def __init__(self, af):
        self.af = af
        self.ac = Aircraft(af)
        self.ac.rho = RHO
        self._trims = {}
        self.max_lift = None

    def coefficients(self, alpha, elevator=0.0, beta=0.0, rudder=0.0, rates=(0.0, 0.0, 0.0)):
        """(CL, CD, CY, Cl, Cm, Cn) about the CG; rates are p, q, r in rad/s at PROBE_SPEED."""
        ac, af, v = self.ac, self.af, PROBE_SPEED
        ac.motor_cmd = [0.0] * len(af.motors)
        ac.elevator, ac.rudder, ac.omega = elevator, rudder, rates
        v_air = (v * math.cos(alpha) * math.cos(beta), v * math.sin(beta), v * math.sin(alpha) * math.cos(beta))
        (fx, fy, fz), (mx, my, mz) = ac._forces(v_air)
        qs = 0.5 * RHO * v * v * af.area
        lift = fx * math.sin(alpha) - fz * math.cos(alpha)
        drag = -fx * math.cos(alpha) - fz * math.sin(alpha)
        return (lift / qs, drag / qs, fy / qs, mx / (qs * af.span), my / (qs * af.chord), mz / (qs * af.span))

    def trim(self, alpha):
        """(CL, CD, elevator) with the tail trimmed for no pitching moment, or None when it cannot be trimmed."""
        key = round(alpha, 6)
        if key not in self._trims:
            self._trims[key] = self._trim(alpha)
        return self._trims[key]

    def _trim(self, alpha):
        lim = self.af.tail["pitch_max_rad"]
        cm = lambda de: self.coefficients(alpha, elevator=de)[4]
        lo, hi = -lim, lim
        if cm(lo) > 0 or cm(hi) < 0:
            return None
        for _ in range(30):
            mid = (lo + hi) / 2
            if cm(mid) < 0:
                lo = mid
            else:
                hi = mid
        cl, cd = self.coefficients(alpha, elevator=lo)[:2]
        return cl, cd, lo


_PROBES = {}


def _probe(af):
    if id(af) not in _PROBES:
        _PROBES[id(af)] = _Probe(af)
    return _PROBES[id(af)]


def polar(af, start_deg=-6, stop_deg=20, step_deg=2):
    """[(alpha_deg, CL, CD, elevator_deg)] trimmed (no pitching moment); elevator None where it cannot trim."""
    out = []
    for deg in range(start_deg, stop_deg + 1, step_deg):
        t = _probe(af).trim(math.radians(deg))
        if t is None:
            cl, cd = _probe(af).coefficients(math.radians(deg))[:2]
            out.append((deg, cl, cd, None))
        else:
            out.append((deg, t[0], t[1], math.degrees(t[2])))
    return out


def _max_lift(af):
    probe = _probe(af)
    if probe.max_lift is None:
        best = (0.0, 0.0)
        for x in range(-100, 400, 4):
            t = probe.trim(x / 1000.0)
            if t is not None and t[0] > best[0]:
                best = (t[0], x / 1000.0)
        probe.max_lift = best
    return probe.max_lift                           # (trimmed CLmax, alpha at CLmax)


def level_flight(af, airspeed, thr_max=1.0, density_ratio=1.0):
    """Steady level flight at this EAS: dict, or None when the wing cannot lift the weight.

    density_ratio = air density / sea-level standard density (thrust falls with it). Trimmed with the
    tail; the slipstream on the wing and tail is left out (small at cruise thrust)."""
    weight = af.mass * GRAVITY
    q = 0.5 * RHO * airspeed * airspeed
    cl_req = weight / (q * af.area)
    clmax, alpha_max = _max_lift(af)
    if cl_req > clmax:
        return None
    lo, hi = -0.1, alpha_max                        # trimmed lift grows with alpha up to CLmax
    for _ in range(25):
        mid = (lo + hi) / 2
        t = _probe(af).trim(mid)
        if t is None or t[0] < cl_req:
            lo = mid
        else:
            hi = mid
    cl, cd, elevator = _probe(af).trim(hi)
    drag = q * af.area * cd
    static = sum(m["thrust_max_n"] for m in af.motors)
    tas = airspeed / math.sqrt(density_ratio)
    full = static * density_ratio * thrust_factor(af, tas) * thr_max ** 2      # thrust ~ throttle^2 in the model
    throttle = math.sqrt(drag / full) * thr_max if 0 < drag <= full else None
    current = sum(m["current_max_a"] for m in af.motors) * density_ratio * (throttle ** 3 if throttle is not None else thr_max ** 3)
    return {"alpha_deg": math.degrees(hi), "cl": cl, "cd": cd, "elevator_deg": math.degrees(elevator),
            "drag_n": drag, "thrust_full_n": full,
            "throttle": throttle, "climb_full_ms": (full - drag) * tas / weight, "current_a": current}


def characteristics(af, thr_max=1.0, density_ratio=1.0):
    weight = af.mass * GRAVITY
    probe = _probe(af)
    clmax, alpha_max = _max_lift(af)
    v_stall = math.sqrt(2 * weight / (RHO * af.area * clmax))

    def speed_for(cl):
        return math.sqrt(2 * weight / (RHO * af.area * cl))

    trimmed = [(x / 1000.0, probe.trim(x / 1000.0)) for x in range(0, int(alpha_max * 1000), 4)]
    trimmed = [(a, t) for a, t in trimmed if t is not None and t[0] > 0.05]
    _, (cl_ld, cd_ld, _) = max(trimmed, key=lambda at: at[1][0] / at[1][1])
    _, (cl_ms, cd_ms, _) = max(trimmed, key=lambda at: at[1][0] ** 1.5 / at[1][1])
    # tail neutral: the angle where the pitching moment is zero without elevator
    lo, hi = -0.2, 0.4
    for _ in range(40):
        mid = (lo + hi) / 2
        if probe.coefficients(mid)[4] > 0:
            lo = mid
        else:
            hi = mid
    alpha_trim = lo
    cl0, _, _, _, cm0, _ = probe.coefficients(alpha_trim)
    cl1, _, _, _, cm1, _ = probe.coefficients(alpha_trim + 0.02)
    v_max = v_stall
    for step in (1.0, 0.1):
        while True:
            lf = level_flight(af, v_max + step, thr_max, density_ratio)
            if lf is None or not lf["throttle"]:
                break
            v_max += step
    static = sum(m["thrust_max_n"] for m in af.motors) * density_ratio
    return {
        "mass_kg": af.mass, "wing_loading_g_dm2": af.mass * 1000 / (af.area * 100),
        "aspect_ratio": af.span ** 2 / af.area,
        "cl_max": clmax, "alpha_stall_deg": math.degrees(alpha_max), "v_stall": v_stall,
        "ld_max": cl_ld / cd_ld, "v_best_glide": speed_for(cl_ld),
        "sink_min": speed_for(cl_ms) * cd_ms / cl_ms, "v_min_sink": speed_for(cl_ms),
        "alpha_trim_deg": math.degrees(alpha_trim), "v_trim": speed_for(cl0) if cl0 > 0 else float("inf"),
        "static_margin": -(cm1 - cm0) / (cl1 - cl0),
        "thrust_static_n": static, "thrust_to_weight": static / weight, "v_max_level": v_max,
    }


def derivatives(af, airspeed=16.0):
    """Stability derivatives of the built-up model, by finite differences around trimmed level flight.

    Same names and conventions as classic whole-aircraft models (and AVL): per radian, rates
    non-dimensional (p b/2V, q c/2V, r b/2V)."""
    probe, d = _probe(af), 0.01
    lf = level_flight(af, airspeed)
    a0 = math.radians(lf["alpha_deg"]) if lf else 0.05
    e0 = math.radians(lf["elevator_deg"]) if lf else 0.0
    base = probe.coefficients(a0, elevator=e0)
    def diff(index, **kw):
        return (probe.coefficients(a0, elevator=e0, **kw)[index] - base[index]) / d
    v = PROBE_SPEED
    p_rate, q_rate = d * 2 * v / af.span, d * 2 * v / af.chord
    CL, CD, CY, Cl, Cm, Cn = range(6)
    return {
        "cl_alpha": (probe.coefficients(a0 + d, elevator=e0)[CL] - base[CL]) / d,
        "cm_alpha": (probe.coefficients(a0 + d, elevator=e0)[Cm] - base[Cm]) / d,
        "cm_q": (probe.coefficients(a0, elevator=e0, rates=(0, q_rate, 0))[Cm] - base[Cm]) / d,
        "cm_de": (probe.coefficients(a0, elevator=e0 + d)[Cm] - base[Cm]) / d,
        "cy_beta": diff(CY, beta=d), "cl_beta": diff(Cl, beta=d), "cn_beta": diff(Cn, beta=d),
        "cn_dr": diff(Cn, rudder=d), "cy_dr": diff(CY, rudder=d), "cl_dr": diff(Cl, rudder=d),
        "cl_p": diff(Cl, rates=(p_rate, 0, 0)), "cn_p": diff(Cn, rates=(p_rate, 0, 0)),
        "cl_r": diff(Cl, rates=(0, 0, p_rate)), "cn_r": diff(Cn, rates=(0, 0, p_rate)),
    }


def check_params(af, params, density_ratio=1.0):
    """[(level, text)]: ArduPlane airspeed settings against what the model can do."""
    p = dict(FIRMWARE_DEFAULTS)
    p.update({k: v for k, v in params.items() if k in FIRMWARE_DEFAULTS})
    thr_max = p["THR_MAX"] / 100.0
    ch = characteristics(af, thr_max, density_ratio)
    out = []
    v_min, v_cruise, v_max = p["AIRSPEED_MIN"], p["AIRSPEED_CRUISE"], p["AIRSPEED_MAX"]
    ratio = v_min / ch["v_stall"]
    out.append((OK if ratio >= STALL_MARGIN else WARN,
                "AIRSPEED_MIN %.1f m/s = %.2f x stall (%.1f m/s); want >= %.1f" % (v_min, ratio, ch["v_stall"], STALL_MARGIN)))
    out.append((OK if v_max <= ch["v_max_level"] else WARN,
                "AIRSPEED_MAX %.1f m/s, fastest level flight at THR_MAX %.1f m/s%s"
                % (v_max, ch["v_max_level"], "" if v_max <= ch["v_max_level"] else ": unreachable, the TECS would run out of throttle")))
    out.append((OK if v_max >= 1.5 * v_min else WARN,
                "AIRSPEED_MAX %.1f m/s vs 1.5 x AIRSPEED_MIN = %.1f m/s (ArduPlane wants at least that for altitude control)"
                % (v_max, 1.5 * v_min)))
    cruise = level_flight(af, v_cruise, thr_max, density_ratio)
    if cruise is None or cruise["throttle"] is None:
        out.append((WARN, "AIRSPEED_CRUISE %.1f m/s cannot be held in level flight" % v_cruise))
    else:
        thr = 100 * cruise["throttle"]
        out.append((OK if abs(thr - p["TRIM_THROTTLE"]) <= 15 else WARN,
                    "AIRSPEED_CRUISE %.1f m/s needs %.0f %% throttle in the model, TRIM_THROTTLE is %.0f %%"
                    % (v_cruise, thr, p["TRIM_THROTTLE"])))
    return out


def report(af, params, out=sys.stdout, density_ratio=1.0, air=""):
    def say(text=""):
        print(text, file=out)

    ch = characteristics(af, params.get("THR_MAX", FIRMWARE_DEFAULTS["THR_MAX"]) / 100.0, density_ratio)
    say("airframe: %.2f kg, wing %.2f m2, span %.2f m, aspect ratio %.1f, wing loading %.0f g/dm2"
        % (ch["mass_kg"], af.area, af.span, ch["aspect_ratio"], ch["wing_loading_g_dm2"]))
    say("air: %s density %.3f kg/m3 (%.0f %% of sea-level standard); speeds below are EAS"
        % (air, RHO * density_ratio, 100 * density_ratio))
    say()
    say("polar, trimmed:   alpha deg    CL     CD    L/D   elevator deg")
    for deg, cl, cd, elev in polar(af):
        say("                  %5d   %5.2f  %5.3f  %5.1f   %s" % (deg, cl, cd, cl / cd,
                                                              "%+5.1f" % elev if elev is not None else "  cannot trim"))
    say()
    say("CLmax %.2f at %.1f deg -> stall %.1f m/s (level, 1 g)" % (ch["cl_max"], ch["alpha_stall_deg"], ch["v_stall"]))
    say("best glide L/D %.1f at %.1f m/s, min sink %.2f m/s at %.1f m/s"
        % (ch["ld_max"], ch["v_best_glide"], ch["sink_min"], ch["v_min_sink"]))
    say("trim with the tail neutral: %.1f deg, %.1f m/s; static margin ~%.0f %% of the chord"
        % (ch["alpha_trim_deg"], ch["v_trim"], 100 * ch["static_margin"]))
    say("static thrust %.1f N (thrust/weight %.2f), fastest level flight %.1f m/s"
        % (ch["thrust_static_n"], ch["thrust_to_weight"], ch["v_max_level"]))
    say()
    say("level flight:  m/s   alpha deg   L/D   drag N   throttle   current A   climb at full m/s")
    v = math.ceil(ch["v_stall"])
    while v <= ch["v_max_level"] + 4:
        lf = level_flight(af, v, density_ratio=density_ratio)
        if lf is not None:
            thr = "%5.0f %%" % (100 * lf["throttle"]) if lf["throttle"] is not None else "  >100%"
            say("              %3d     %5.1f     %4.1f   %5.2f    %s     %5.1f       %+5.2f"
                % (v, lf["alpha_deg"], lf["cl"] / lf["cd"], lf["drag_n"], thr, lf["current_a"], lf["climb_full_ms"]))
        v += 2
    say()
    say("equivalent stability derivatives at 16 m/s (per rad; rates p b/2V, q c/2V, r b/2V):")
    der = derivatives(af)
    names = ["cl_alpha", "cm_alpha", "cm_q", "cm_de", "cy_beta", "cl_beta", "cn_beta", "cy_dr", "cl_dr", "cn_dr",
             "cl_p", "cn_p", "cl_r", "cn_r"]
    for i in range(0, len(names), 5):
        say("  " + "   ".join("%-8s %+6.3f" % (n, der[n]) for n in names[i:i + 5]))
    say()
    say("ArduPlane airspeeds (parameter files, firmware default where unset):")
    for level, text in check_params(af, params, density_ratio):
        say("  [%-4s] %s" % (level, text))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Aerodynamic characteristics of the Ensavid airframe model")
    ap.add_argument("--airframe", default=os.path.join(ROOT, "sim", "airframe.json"))
    ap.add_argument("--profile", default="pilot", choices=sorted(P.PROFILES), help="parameter profile to check")
    ap.add_argument("--alt", type=float, default=0.0, help="altitude above sea level, m (default 0)")
    ap.add_argument("--temp-offset", type=float, default=0.0, help="temperature above the standard atmosphere, deg C")
    args = ap.parse_args(argv)
    af = Airframe.load(args.airframe)
    temp = 15.0 - 0.0065 * args.alt + args.temp_offset
    report(af, P.expected(args.profile), density_ratio=air_density(args.alt, args.temp_offset) / RHO,
           air="%.0f m above sea level, %.0f C:" % (args.alt, temp))
    return 0


if __name__ == "__main__":
    sys.exit(main())
