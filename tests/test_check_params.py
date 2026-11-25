import importlib.util
import os

from ensavid import ROOT

spec = importlib.util.spec_from_file_location("check_params", os.path.join(ROOT, "tools", "check_params.py"))
CP = importlib.util.module_from_spec(spec)
spec.loader.exec_module(CP)


def test_patch_parameters_are_known_with_their_group_prefix_and_range():
    found = CP.load_patch_params()
    assert found["ROLL_DT_GAIN"]["range"] == (0.0, 100.0)
    assert found["Q_TAILSIT_DTYAW"]["range"] == (-1.0, 1.0)
    assert found["Q_TAILSIT_DTYAW"]["patch"].startswith("0003-")
    assert "DTYAW" not in found                          # never without its group prefix


def test_patches_for_other_files_add_nothing(tmp_path):
    (tmp_path / "0001-x.patch").write_text(
        "+++ b/libraries/AP_Foo/AP_Foo.cpp\n"
        "+    // @Range: 0 5\n"
        '+    AP_GROUPINFO("BAR", 3, AP_Foo, bar, 0),\n')
    assert CP.load_patch_params(str(tmp_path)) == {}


def test_beyond_range_only_for_named_parameters(tmp_path):
    import importlib.util, os
    from ensavid import ROOT
    spec = importlib.util.spec_from_file_location("check_params", os.path.join(ROOT, "tools", "check_params.py"))
    cp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cp)
    meta = {"SERVO5_MIN": dict(renamed=False, range=(800.0, 2200.0), values={}, bitmask=False),
            "SERVO5_MAX": dict(renamed=False, range=(800.0, 2200.0), values={}, bitmask=False)}
    f = tmp_path / "x.param"
    f.write_text("# check_params: beyond-range SERVO5_MIN\nSERVO5_MIN,500\nSERVO5_MAX,2500\n")
    errors, warnings, notes = [], [], []
    cp.check_file(str(f), meta, errors, warnings, notes)
    assert len(errors) == 1 and "SERVO5_MAX" in errors[0]
    assert len(notes) == 1 and "SERVO5_MIN" in notes[0]
