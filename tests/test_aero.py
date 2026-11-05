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
    lf = A.level_flight(AF, 12.0)
    lift = 0.5 * 1.225 * 12.0 ** 2 * AF.area * lf["cl"]
    assert math.isclose(lift, weight, rel_tol=1e-3)
    thrust = sum(m["thrust_max_n"] for m in AF.motors) * thrust_factor(AF, 12.0) * lf["throttle"] ** 2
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


def test_airspeed_checks_flag_unreachable_max():
    findings = A.check_params(AF, {"AIRSPEED_MAX": 40})
    assert any(level == A.WARN and "AIRSPEED_MAX 40.0" in text and "unreachable" in text for level, text in findings)
    ch = A.characteristics(AF)
    good = {"AIRSPEED_MIN": round(ch["v_stall"] * 1.3, 1), "AIRSPEED_MAX": math.floor(ch["v_max_level"]),
            "AIRSPEED_CRUISE": 12.0, "TRIM_THROTTLE": 55}
    assert [t for level, t in A.check_params(AF, good) if level == A.WARN] == []


def test_report_runs_on_the_repository_airframe():
    out = io.StringIO()
    A.report(AF, {}, out=out)
    assert "stall" in out.getvalue() and "AIRSPEED_MIN" in out.getvalue()
