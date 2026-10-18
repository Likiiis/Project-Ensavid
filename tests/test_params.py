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
