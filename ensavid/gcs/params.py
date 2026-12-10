"""Parameter files of this repository: baseline, layers (params/*.param, e.g. the tailsitter), one control profile."""
import glob
import os

from .. import ROOT

PROFILES = {
    "pilot": os.path.join(ROOT, "params", "profiles", "pilot-crsf.param"),
    "laptop": os.path.join(ROOT, "params", "profiles", "laptop-mavlink.param"),
}
BASELINE = os.path.join(ROOT, "params", "baseline.param")
# loaded between the baseline and the profile, in name order (same as sim/run_sitl.sh VTOL=1 and tools/check_params.py)
LAYERS = sorted(p for p in glob.glob(os.path.join(ROOT, "params", "*.param")) if p != BASELINE)
# one per physical airframe (FC mounting, servo trims, pitot bus, logging), after the layers and before the profile
AIRFRAMES = {os.path.splitext(os.path.basename(p))[0]: p
             for p in sorted(glob.glob(os.path.join(ROOT, "params", "airframes", "*.param")))}
# SERIAL1_PROTOCOL identifies the active profile on the vehicle (23 = RCIN/CRSF, 2 = MAVLink2).
PROFILE_BY_SERIAL1 = {23: "pilot", 2: "laptop"}
THROTTLE_LEFT, THROTTLE_RIGHT = 73, 74     # SERVOn_FUNCTION of the left / right motor outputs
TAIL_SERVO_FUNCTIONS = (19, 21)            # Elevator, Rudder: the tail gimbal servos
TAIL_SERVO_LIMIT_US = 185                  # 25 deg of a 270 deg / 2000 us servo, the firmware's hard limit (patch 0005)


def tail_servo_violations(params):
    """Tail servo outputs whose SERVOn_MIN/MAX reach further than TAIL_SERVO_LIMIT_US from SERVOn_TRIM."""
    bad = []
    for n in range(1, 17):
        if int(params.get("SERVO%d_FUNCTION" % n, 0)) not in TAIL_SERVO_FUNCTIONS:
            continue
        trim = params.get("SERVO%d_TRIM" % n, 1500.0)
        low, high = params.get("SERVO%d_MIN" % n, 1100.0), params.get("SERVO%d_MAX" % n, 1900.0)
        if trim - low > TAIL_SERVO_LIMIT_US or high - trim > TAIL_SERVO_LIMIT_US:
            bad.append("SERVO%d %g..%g around trim %g is wider than +-%d us (25 deg)"
                       % (n, low, high, trim, TAIL_SERVO_LIMIT_US))
    return bad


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


def expected(profile, layers=True, airframe=None):
    """Parameters the vehicle should have for the given profile ('pilot' or 'laptop') and airframe.

    layers=False leaves out params/*.param (the old conventional airframe the SITL tests still fly). airframe=None
    leaves out params/airframes/ (SITL: sim/sitl.param plays that part)."""
    if profile not in PROFILES:
        raise ValueError("unknown profile %r (choose: %s)" % (profile, ", ".join(PROFILES)))
    if airframe is not None and airframe not in AIRFRAMES:
        raise ValueError("unknown airframe %r (choose: %s)" % (airframe, ", ".join(AIRFRAMES)))
    merged = load(BASELINE)
    for path in LAYERS if layers else []:
        merged.update(load(path))
    if airframe is not None:
        merged.update(load(AIRFRAMES[airframe]))
    merged.update(load(PROFILES[profile]))
    return merged


def set_in_file(path, values):
    """Rewrite NAME,VALUE lines of a parameter file in place (comments and order kept). Every name must be there."""
    with open(path) as f:
        lines = f.readlines()
    todo = dict(values)
    for i, raw in enumerate(lines):
        parts = raw.strip().replace(",", " ").split()
        if len(parts) == 2 and not raw.lstrip().startswith("#") and parts[0] in todo:
            lines[i] = "%s,%g\n" % (parts[0], todo.pop(parts[0]))
    if todo:
        raise ValueError("%s has no line for %s" % (path, ", ".join(sorted(todo))))
    with open(path, "w") as f:
        f.writelines(lines)


def detect_airframes(actual, tolerance=1e-3):
    """Airframes whose every parameter the vehicle already has."""
    found = []
    for name, path in AIRFRAMES.items():
        wanted = load(path)
        if all(actual.get(k) is not None and abs(actual[k] - v) <= max(tolerance, 1e-4 * abs(v))
               for k, v in wanted.items()):
            found.append(name)
    return found


def sim_layers():
    """Whether a SITL run carries the layers: sim/run_sitl.sh loads them only with VTOL set."""
    return bool(os.environ.get("VTOL"))


def describe(profile, layers=True, airframe=None):
    names = ["baseline"] + ([os.path.splitext(os.path.basename(p))[0] for p in LAYERS] if layers else [])
    names += ["airframe %s" % airframe] if airframe else []
    return " + ".join(names + ["%s profile" % profile])


def detect_profile(actual):
    """Profile the vehicle is configured for, from SERIAL1_PROTOCOL, or None."""
    value = actual.get("SERIAL1_PROTOCOL")
    return None if value is None else PROFILE_BY_SERIAL1.get(int(round(value)))


def motor_outputs(params):
    """Output numbers of the left and right motors, from SERVOn_FUNCTION: ([left...], [right...])."""
    def outputs(function):
        return [n for n in range(1, 17) if int(params.get("SERVO%d_FUNCTION" % n, 0)) == function]
    return outputs(THROTTLE_LEFT), outputs(THROTTLE_RIGHT)


# SERIALn_PROTOCOL values that make a MAVLink channel (1 = MAVLink1, 2 = MAVLink2)
MAVLINK_PROTOCOLS = (1, 2)


def not_applicable(name, expected_params):
    """True for an expected parameter the vehicle cannot have with this configuration.

    MAV2_* belong to the second MAVLink channel, which is SERIAL1 only in the laptop profile; with the receiver on
    SERIAL1 (pilot profile, CRSF) ArduPilot has no such channel and no MAV2_* parameters."""
    if name.startswith("MAV2_"):
        return int(round(expected_params.get("SERIAL1_PROTOCOL", 2))) not in MAVLINK_PROTOCOLS
    return False


def diff(expected_params, actual, rel_tol=1e-4, abs_tol=1e-3):
    """Return [(name, expected, actual_or_None)] for every expected parameter that differs or is missing.

    A missing parameter that this configuration cannot have (not_applicable) is not a difference."""
    out = []
    for name, want in expected_params.items():
        have = actual.get(name)
        if have is None and not_applicable(name, expected_params):
            continue
        if have is None or abs(have - want) > max(abs_tol, rel_tol * abs(want)):
            out.append((name, want, have))
    return out
