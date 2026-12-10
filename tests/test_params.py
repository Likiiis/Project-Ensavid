import pytest

from ensavid.gcs import params as P


def test_profiles_set_same_keys():
    keys = {name: set(P.load(path)) for name, path in P.PROFILES.items()}
    assert keys["pilot"] == keys["laptop"]


def test_expected_merges_profile_over_baseline():
    pilot, laptop = P.expected("pilot"), P.expected("laptop")
    assert pilot["SERIAL1_PROTOCOL"] == 23 and laptop["SERIAL1_PROTOCOL"] == 2
    assert laptop["SERIAL1_BAUD"] == 460
    assert pilot["FLTMODE_CH"] == laptop["FLTMODE_CH"] == 6


def test_detect_profile():
    assert P.detect_profile({"SERIAL1_PROTOCOL": 23.0}) == "pilot"
    assert P.detect_profile({"SERIAL1_PROTOCOL": 2.0}) == "laptop"
    assert P.detect_profile({"SERIAL1_PROTOCOL": 5.0}) is None
    assert P.detect_profile({}) is None


def test_diff_tolerance_and_missing():
    exp = {"A": 31.7, "B": 1.0, "C": 0.0}
    actual = {"A": 31.70000076, "B": 2.0}       # float32 round-trip must not count as a difference
    assert P.diff(exp, actual) == [("B", 1.0, 2.0), ("C", 0.0, None)]


def test_load_accepts_comments_and_both_separators(tmp_path):
    f = tmp_path / "x.param"
    f.write_text("# comment\nFOO,1\nBAR 2.5\n\n")
    assert P.load(str(f)) == {"FOO": 1.0, "BAR": 2.5}


def test_overrides_expire_before_the_long_failsafe():
    # the long failsafe clears RC overrides; an expiry after it would move CH6 and drop out of RTL
    for profile in P.PROFILES:
        p = P.expected(profile)
        assert p["RC_OVERRIDE_TIME"] + 0.5 <= p["FS_LONG_TIMEOUT"], profile


def test_expected_loads_the_tailsitter_layer_between_baseline_and_profile():
    assert any(p.endswith("tailsitter.param") for p in P.LAYERS)
    p = P.expected("pilot")
    assert p["Q_ENABLE"] == 1 and p["Q_TAILSIT_ENABLE"] == 1
    assert p["RUDDER_ONLY"] == 0                     # the layer overrides the baseline
    assert p["SERIAL1_PROTOCOL"] == 23               # the profile still comes last
    plain = P.expected("pilot", layers=False)
    assert "Q_ENABLE" not in plain and plain["RUDDER_ONLY"] == 1
    assert P.describe("pilot") == "baseline + tailsitter + pilot profile"


def test_sitl_carries_the_layers_only_with_vtol(monkeypatch):
    monkeypatch.delenv("VTOL", raising=False)
    assert not P.sim_layers()
    monkeypatch.setenv("VTOL", "1")
    assert P.sim_layers()


def test_mav2_parameters_are_not_missing_with_the_receiver_on_serial1():
    pilot, laptop = P.expected("pilot"), P.expected("laptop")
    on_board = {k: v for k, v in pilot.items() if not k.startswith("MAV2_")}   # what a pilot-profile FC reports
    assert P.diff(pilot, on_board) == []
    missing = [d[0] for d in P.diff(laptop, {k: v for k, v in laptop.items() if not k.startswith("MAV2_")})]
    assert "MAV2_RAW_SENS" in missing                                           # laptop profile needs them


def test_bench_layer_can_be_undone_by_a_plain_push():
    # every bench parameter has a normal value in the files a plain push writes
    bench = P.load(P.os.path.join(P.ROOT, "params", "bench", "no-gnss.param"))
    normal = P.expected("pilot")
    assert set(bench) <= set(normal)
    assert normal["GPS1_TYPE"] == 1 and normal["EK3_SRC1_YAW"] == 1 and bench["GPS1_TYPE"] == 0
    # and the bench directory is not picked up as a layer
    assert not any("bench" in p for p in P.LAYERS)


def test_tail_servo_limit():
    from ensavid.gcs import params as P
    ok = {"SERVO5_FUNCTION": 19, "SERVO5_MIN": 1351, "SERVO5_MAX": 1649, "SERVO5_TRIM": 1500}
    assert P.tail_servo_violations(ok) == []
    assert P.tail_servo_violations(dict(ok, SERVO5_MAX=1700))                 # 200 us > 185
    assert P.tail_servo_violations(dict(ok, SERVO5_TRIM=1830, SERVO5_MIN=1681, SERVO5_MAX=1979)) == []
    assert P.tail_servo_violations(dict(ok, SERVO5_FUNCTION=73, SERVO5_MIN=1000, SERVO5_MAX=2000)) == []  # a motor


def test_repo_files_keep_the_tail_limit():
    from ensavid.gcs import params as P
    for profile in P.PROFILES:
        for airframe in P.AIRFRAMES:
            assert P.tail_servo_violations(P.expected(profile, airframe=airframe)) == []


def test_airframes_are_told_apart():
    from ensavid.gcs import params as P
    assert {"pianka", "aero"} <= set(P.AIRFRAMES)
    for name in P.AIRFRAMES:
        assert P.detect_airframes(P.expected("pilot", airframe=name)) == [name]
    assert P.detect_airframes(P.expected("pilot")) == []        # no airframe file loaded: firmware defaults
    assert "airframe pianka" in P.describe("pilot", airframe="pianka")


def test_set_in_file_rewrites_only_the_named_lines(tmp_path):
    f = tmp_path / "a.param"
    f.write_text("# trim\nSERVO5_TRIM,1575\nSERVO5_MIN,1426\nSERVO5_MAX,1724\n# SERVO5_TRIM,1\n")
    P.set_in_file(str(f), [("SERVO5_TRIM", 1580), ("SERVO5_MIN", 1431), ("SERVO5_MAX", 1729)])
    assert f.read_text() == "# trim\nSERVO5_TRIM,1580\nSERVO5_MIN,1431\nSERVO5_MAX,1729\n# SERVO5_TRIM,1\n"


def test_set_in_file_refuses_unknown_names(tmp_path):
    f = tmp_path / "a.param"
    f.write_text("SERVO5_TRIM,1575\n")
    with pytest.raises(ValueError):
        P.set_in_file(str(f), [("SERVO6_TRIM", 1600)])
    assert f.read_text() == "SERVO5_TRIM,1575\n"
