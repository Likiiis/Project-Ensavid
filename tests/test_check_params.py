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
