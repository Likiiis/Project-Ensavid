"""Parameter files of this repository: baseline + one control profile."""
import os

from .. import ROOT

PROFILES = {
    "pilot": os.path.join(ROOT, "params", "profiles", "pilot-crsf.param"),
    "laptop": os.path.join(ROOT, "params", "profiles", "laptop-mavlink.param"),
}
BASELINE = os.path.join(ROOT, "params", "baseline.param")
# SERIAL1_PROTOCOL identifies the active profile on the vehicle (23 = RCIN/CRSF, 2 = MAVLink2).
PROFILE_BY_SERIAL1 = {23: "pilot", 2: "laptop"}


def load(path):
    """Read a 'NAME,VALUE' / 'NAME VALUE' file, '#' comments allowed. Returns {name: float} in file order."""
    params = {}
    with open(path) as f:
        for n, raw in enumerate(f, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            if len(parts) != 2:
                raise ValueError("%s:%d: expected NAME,VALUE" % (path, n))
            params[parts[0]] = float(parts[1])
    return params


def expected(profile):
    """Parameters the vehicle should have for the given profile ('pilot' or 'laptop')."""
    if profile not in PROFILES:
        raise ValueError("unknown profile %r (choose: %s)" % (profile, ", ".join(PROFILES)))
    merged = load(BASELINE)
    merged.update(load(PROFILES[profile]))
    return merged


def detect_profile(actual):
    """Profile the vehicle is configured for, from SERIAL1_PROTOCOL, or None."""
    value = actual.get("SERIAL1_PROTOCOL")
    return None if value is None else PROFILE_BY_SERIAL1.get(int(round(value)))


def diff(expected_params, actual, rel_tol=1e-4, abs_tol=1e-3):
    """Return [(name, expected, actual_or_None)] for every expected parameter that differs or is missing."""
    out = []
    for name, want in expected_params.items():
        have = actual.get(name)
        if have is None or abs(have - want) > max(abs_tol, rel_tol * abs(want)):
            out.append((name, want, have))
    return out
