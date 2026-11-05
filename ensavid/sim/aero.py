"""Aerodynamic characteristics implied by the airframe model (sim/airframe.json).

    python -m ensavid.sim.aero [--airframe sim/airframe.json]

    python -m ensavid.sim.aero --alt 300 --temp-offset 15   # airfield 300 m above sea level on a hot day

Prints the lift/drag polar, stall speed, best glide, trim speed with the tail neutral, static margin
and a level-flight table (throttle, current, climb rate), all computed with the same formulas the
simulation flies with. Then compares them with the airspeeds ArduPlane will use: AIRSPEED_MIN,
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
from .model import GRAVITY, RHO, Airframe, air_density, thrust_factor, wing_coefficients

# ArduPlane 4.7.1 defaults (ArduPlane/config.h) for what the parameter files leave unset
FIRMWARE_DEFAULTS = {"AIRSPEED_MIN": 9.0, "AIRSPEED_CRUISE": 12.0, "AIRSPEED_MAX": 22.0,
                     "TRIM_THROTTLE": 45.0, "THR_MAX": 100.0}
STALL_MARGIN = 1.2          # AIRSPEED_MIN at least this times the stall speed
OK, WARN = "OK", "WARN"


def polar(af, start_deg=-6, stop_deg=20, step_deg=2):
    """[(alpha_deg, CL, CD)] over a range of angles of attack."""
    out = []
    for deg in range(start_deg, stop_deg + 1, step_deg):
        cl, cd = wing_coefficients(af, math.radians(deg))
        out.append((deg, cl, cd))
    return out


def _max_lift(af):
    best = max((wing_coefficients(af, x / 1000.0)[0], x / 1000.0) for x in range(-300, 600))
    return best                                     # (CLmax, alpha at CLmax)


def level_flight(af, airspeed, thr_max=1.0, density_ratio=1.0):
    """Steady level flight at this EAS: dict, or None when the wing cannot lift the weight.

    density_ratio = air density / sea-level standard density (thrust falls with it)."""
    weight = af.mass * GRAVITY
    q = 0.5 * RHO * airspeed * airspeed
    cl_req = weight / (q * af.area)
    clmax, alpha_max = _max_lift(af)
    if cl_req > clmax:
        return None
    lo, hi = -0.3, alpha_max                        # lift grows with alpha up to CLmax
    for _ in range(60):
        mid = (lo + hi) / 2
        if wing_coefficients(af, mid)[0] < cl_req:
            lo = mid
        else:
            hi = mid
    cl, cd = wing_coefficients(af, lo)
    drag = q * af.area * cd
    static = sum(m["thrust_max_n"] for m in af.motors)
    tas = airspeed / math.sqrt(density_ratio)
    full = static * density_ratio * thrust_factor(af, tas) * thr_max ** 2      # thrust ~ throttle^2 in the model
    throttle = math.sqrt(drag / full) * thr_max if 0 < drag <= full else None
    current = sum(m["current_max_a"] for m in af.motors) * density_ratio * (throttle ** 3 if throttle is not None else thr_max ** 3)
    return {"alpha_deg": math.degrees(lo), "cl": cl, "cd": cd, "drag_n": drag, "thrust_full_n": full,
            "throttle": throttle, "climb_full_ms": (full - drag) * tas / weight, "current_a": current}


def characteristics(af, thr_max=1.0, density_ratio=1.0):
    weight = af.mass * GRAVITY
    a = af.aero
    clmax, alpha_max = _max_lift(af)
    v_stall = math.sqrt(2 * weight / (RHO * af.area * clmax))

    def speed_for(cl):
        return math.sqrt(2 * weight / (RHO * af.area * cl))

    alphas = [x / 1000.0 for x in range(0, int(alpha_max * 1000))]
    ld_alpha = max(alphas, key=lambda x: wing_coefficients(af, x)[0] / wing_coefficients(af, x)[1])
    sink_alpha = max(alphas, key=lambda x: wing_coefficients(af, x)[0] ** 1.5 / wing_coefficients(af, x)[1])
    cl_ld, cd_ld = wing_coefficients(af, ld_alpha)
    cl_ms, cd_ms = wing_coefficients(af, sink_alpha)
    alpha_trim = -a["cm0"] / a["cm_alpha"]
    v_max = v_stall
    while level_flight(af, v_max + 0.1, thr_max, density_ratio) is not None and \
            level_flight(af, v_max + 0.1, thr_max, density_ratio)["throttle"]:
        v_max += 0.1
    static = sum(m["thrust_max_n"] for m in af.motors) * density_ratio
    return {
        "mass_kg": af.mass, "wing_loading_g_dm2": af.mass * 1000 / (af.area * 100),
        "aspect_ratio": af.span ** 2 / af.area,
        "cl_max": clmax, "alpha_stall_deg": math.degrees(alpha_max), "v_stall": v_stall,
        "ld_max": cl_ld / cd_ld, "v_best_glide": speed_for(cl_ld),
        "sink_min": speed_for(cl_ms) * cd_ms / cl_ms, "v_min_sink": speed_for(cl_ms),
        "alpha_trim_deg": math.degrees(alpha_trim), "v_trim": speed_for(wing_coefficients(af, alpha_trim)[0]),
        "static_margin": -a["cm_alpha"] / a["cl_alpha"],
        "thrust_static_n": static, "thrust_to_weight": static / weight, "v_max_level": v_max,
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
    say("polar (wing + airframe):   alpha deg    CL     CD    L/D")
    for deg, cl, cd in polar(af):
        say("                           %5d   %5.2f  %5.3f  %5.1f" % (deg, cl, cd, cl / cd))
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
