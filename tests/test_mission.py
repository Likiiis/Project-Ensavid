import os

import pytest

from ensavid import ROOT
from ensavid.gcs import mission as M

BOX = os.path.join(ROOT, "sim", "missions", "box.waypoints")


def test_example_mission_loads():
    items = M.load_wpl(BOX)
    assert [i.command for i in items] == [16, 22, 16, 16, 16, 20]
    assert items[1].alt == 50 and items[1].p1 == 15


def test_save_load_roundtrip(tmp_path):
    items = M.load_wpl(BOX)
    out = tmp_path / "m.waypoints"
    M.save_wpl(items, str(out))
    assert M.load_wpl(str(out)) == items


def test_same_mission_ignores_home_and_float32_rounding():
    a = M.load_wpl(BOX)
    b = [a[0]._replace(lat=0, lon=0, alt=0)] + [i._replace(lat=i.lat + 4e-8) for i in a[1:]]
    assert M.same_mission(a, b)
    c = list(a)
    c[3] = c[3]._replace(alt=c[3].alt + 5)
    assert not M.same_mission(a, c)


def test_bad_files_rejected(tmp_path):
    f = tmp_path / "bad.waypoints"
    f.write_text("hello\n")
    with pytest.raises(M.MissionError):
        M.load_wpl(str(f))
    f.write_text("QGC WPL 110\n1\t0\t3\t16\t0\t0\t0\t0\t1\t2\t3\t1\n")
    with pytest.raises(M.MissionError):
        M.load_wpl(str(f))


def test_rtl_frame_normalisation_is_not_a_difference():
    a = M.load_wpl(BOX)
    b = list(a)
    b[-1] = b[-1]._replace(frame=0)          # what ArduPilot returns for NAV_RETURN_TO_LAUNCH
    assert M.same_mission(a, b)
