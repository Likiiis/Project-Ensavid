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


def test_installed_thrust_applies_the_factor():
    _, bench, _ = TH.point("at2312", 3.85, install=1.0)
    _, installed, _ = TH.point("at2312", 3.85)
    assert bench == pytest.approx(1.099, abs=0.002)
    assert installed == pytest.approx(bench * TH.INSTALL_FACTOR)


def test_table_lists_every_motor():
    text = "\n".join(TH.table(list(TH.MOTORS), None))
    for desc, *_ in TH.MOTORS.values():
        assert desc in text
