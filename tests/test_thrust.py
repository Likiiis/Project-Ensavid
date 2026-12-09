import importlib.util
import os

import pytest

from ensavid import ROOT

spec = importlib.util.spec_from_file_location("thrust", os.path.join(ROOT, "tools", "thrust.py"))
TH = importlib.util.module_from_spec(spec)
spec.loader.exec_module(TH)


def test_loaded_voltage_solves_the_pack_drop():
    # AT2312 half pack (docs/hardware.md worked example): 15.4 V at rest, 40 mOhm, two motors
    v = TH.loaded_voltage(15.4, 22.44, 14.53, 0.040)
    assert v == pytest.approx(13.78, abs=0.01)
    assert 15.4 - 2 * 22.44 * (v / 14.53) ** 2 * 0.040 == pytest.approx(v, abs=1e-9)
    assert TH.loaded_voltage(15.4, 22.44, 14.53, 0.0) == 15.4


def test_hover_requirement_from_the_autopilot_limits():
    assert TH.spin_max_fraction() == pytest.approx(0.919, abs=0.001)
    assert TH.required_tw() == pytest.approx(1.58, abs=0.01)
    assert TH.required_tw(spin_max=1.0) == pytest.approx(1 / 0.6875)


def test_operating_point_without_winding_resistance_is_the_quadratic():
    v, ratio, amps = TH.operating_point(15.4, 22.44, 14.53, 0.040, 0.0)
    assert v == pytest.approx(TH.loaded_voltage(15.4, 22.44, 14.53, 0.040))
    assert ratio == pytest.approx(v / 14.53) and amps == pytest.approx(22.44 * (v / 14.53) ** 2)


def test_winding_resistance_keeps_the_reference_point_and_softens_the_drop():
    # at the bench voltage with no pack resistance the model returns the bench point itself
    v, ratio, amps = TH.operating_point(14.53, 22.44, 14.53, 0.0, 0.075)
    assert ratio == pytest.approx(1.0, abs=1e-6) and amps == pytest.approx(22.44, abs=1e-4)
    # below it the speed falls less than the voltage: the I*Rm drop shrinks with the current
    v, ratio, _ = TH.operating_point(15.4, 22.44, 14.53, 0.040, 0.075)
    assert ratio > v / 14.53


def test_installed_thrust_applies_the_factor():
    _, bench, _ = TH.point("at2312", 3.85, ohm=0.040, install=1.0)
    _, installed, _ = TH.point("at2312", 3.85, ohm=0.040)
    assert bench == pytest.approx(1.110, abs=0.003)
    assert installed == pytest.approx(bench * TH.INSTALL_FACTOR)


def test_table_lists_every_motor():
    text = "\n".join(TH.table(list(TH.MOTORS), None))
    for desc, *_ in TH.MOTORS.values():
        assert desc in text
