"""Aerodynamic report: characteristics of the model and the airspeed checks."""
import io
import math
import os

from ensavid import ROOT
from ensavid.sim import aero as A
from ensavid.sim.model import GRAVITY, Airframe, thrust_factor

AF = Airframe.load(os.path.join(ROOT, "sim", "airframe.json"))


def test_level_flight_balances_lift_and_thrust():
    weight = AF.mass * GRAVITY
    v = 1.3 * A.characteristics(AF)["v_stall"]
    lf = A.level_flight(AF, v)
    lift = 0.5 * 1.225 * v ** 2 * AF.area * lf["cl"]
    assert math.isclose(lift, weight, rel_tol=1e-3)
    thrust = sum(m["thrust_max_n"] for m in AF.motors) * thrust_factor(AF, v) * lf["throttle"] ** 2
    assert math.isclose(thrust, lf["drag_n"], rel_tol=1e-6)


def test_below_stall_there_is_no_level_flight():
    ch = A.characteristics(AF)
    assert A.level_flight(AF, ch["v_stall"] - 0.3) is None
    assert A.level_flight(AF, ch["v_stall"] + 0.3) is not None


def test_characteristics_are_ordered():
    ch = A.characteristics(AF)
    assert ch["v_min_sink"] < ch["v_best_glide"] < ch["v_max_level"]
    assert ch["v_stall"] < ch["v_min_sink"]
    assert ch["static_margin"] > 0                      # cm_alpha < 0: statically stable in pitch


def _level(findings, start):
    return next(level for level, text in findings if text.startswith(start))


def test_airspeed_checks():
    ch = A.characteristics(AF)
    bad = A.check_params(AF, {"AIRSPEED_MIN": round(ch["v_stall"], 1), "AIRSPEED_MAX": 40})
    assert _level(bad, "AIRSPEED_MIN") == A.WARN
    assert any(level == A.WARN and "unreachable" in text for level, text in bad)
    cruise = round(1.35 * ch["v_stall"])
    throttle = 100 * A.level_flight(AF, cruise)["throttle"]
    good = A.check_params(AF, {"AIRSPEED_MIN": round(ch["v_stall"] * 1.25, 1), "AIRSPEED_MAX": math.floor(ch["v_max_level"]),
                               "AIRSPEED_CRUISE": cruise, "TRIM_THROTTLE": round(throttle)})
    assert _level(good, "AIRSPEED_MIN") == A.OK
    assert _level(good, "AIRSPEED_MAX %.1f m/s, fastest" % math.floor(ch["v_max_level"])) == A.OK
    assert _level(good, "AIRSPEED_CRUISE") == A.OK


def test_report_runs_on_the_repository_airframe():
    out = io.StringIO()
    A.report(AF, {}, out=out)
    assert "stall" in out.getvalue() and "AIRSPEED_MIN" in out.getvalue()


def test_thin_air_costs_thrust_not_stall_speed():
    from ensavid.sim.model import RHO, air_density
    hot = air_density(200.0, temp_offset_c=17.0) / RHO
    std, thin = A.characteristics(AF), A.characteristics(AF, density_ratio=hot)
    assert math.isclose(std["v_stall"], thin["v_stall"])          # EAS: the pitot sees the same stall
    assert thin["v_max_level"] < std["v_max_level"]
    assert thin["thrust_static_n"] < std["thrust_static_n"]
