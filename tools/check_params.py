#!/usr/bin/env python3
"""Validate ArduPilot .param files against the pinned firmware's parameter metadata.

Checks: unknown names, non-numeric values, duplicates, out-of-range values, parameters of
features that are compiled out of the MatekF405-Wing build, profiles that override the
baseline, and profiles that do not all set the same parameters (switching profiles must
overwrite every value the other profile set). Warns on deprecated/renamed names and on
values outside a listed enum. Parameters added by firmware/patches/ are known too (with the
range from their @Range line); the summary lists them, as they need the custom firmware.

Usage:
    python3 tools/check_params.py                  # baseline + layers (params/*.param) + all profiles
    python3 tools/check_params.py FILE [FILE ...]  # specific files
    python3 tools/check_params.py --metadata apm.pdef.xml
"""
import argparse
import os
import sys
import urllib.request
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
METADATA_URL = "https://autotest.ardupilot.org/Parameters/versioned/{vehicle}/stable-{version}/apm.pdef.xml"

# Features disabled in the MatekF405-Wing Plane build (firmware.ardupilot.org features.txt).
# The generic metadata still lists their parameters, so reject them explicitly.
UNSUPPORTED_PREFIXES = {
    "SCR_": "Lua scripting",
    "MNT": "gimbal/mount",
    "ICE_": "internal combustion engine",
    "EFI_": "EFI",
    "FLOW": "optical flow",
    "ADSB_": "ADS-B",
    "EK2_": "EKF2 (EKF3 only)",
    "PRX": "proximity",
    "WINCH_": "winch",
    "CHUTE_": "parachute",
    "BCN_": "beacon",
    "GRIP_": "gripper",
    "GEN_": "generator",
    "SPRAY_": "sprayer",
    "AVD_": "avoidance",
    "FOLL_": "follow",
}


def read_pin():
    pin = {}
    with open(os.path.join(ROOT, "ardupilot.version")) as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#"):
                k, _, v = line.partition("=")
                pin[k.strip()] = v.strip()
    return pin


def load_metadata(path, pin):
    if path is None:
        cache = os.path.join(ROOT, ".cache")
        os.makedirs(cache, exist_ok=True)
        path = os.path.join(cache, "pdef-%s-%s.xml" % (pin["VEHICLE"], pin["VERSION"]))
        if not os.path.exists(path):
            url = METADATA_URL.format(vehicle=pin["VEHICLE"], version=pin["VERSION"])
            print("downloading %s" % url, file=sys.stderr)
            urllib.request.urlretrieve(url, path)
    meta = {}
    for p in ET.parse(path).getroot().iter("param"):
        name = p.get("name").split(":")[-1]
        fields = {f.get("name"): (f.text or "") for f in p.findall("field")}
        rng = fields.get("Range", "").split()
        values = p.find("values")
        meta[name] = {
            "range": (float(rng[0]), float(rng[1])) if len(rng) == 2 else None,
            "values": {v.get("code") for v in values} if values is not None else set(),
            "bitmask": p.find("bitmask") is not None or "Bitmask" in fields,
            "renamed": "renamed" in (p.get("documentation") or "").lower(),
        }
    return meta


# parameter group of each patched source file: the prefix its AP_GROUPINFO names get
PATCH_GROUPS = {
    "ArduPlane/Parameters.cpp": "",
    "ArduPlane/tailsitter.cpp": "Q_TAILSIT_",
    "libraries/SRV_Channel/SRV_Channels.cpp": "SERVO",
}


def load_patch_params(patch_dir=None):
    """Parameters added by the firmware patches: {name: metadata like load_metadata, plus 'patch'}."""
    patch_dir = patch_dir or os.path.join(ROOT, "firmware", "patches")
    found = {}
    if not os.path.isdir(patch_dir):
        return found
    for fname in sorted(os.listdir(patch_dir)):
        if not fname.endswith(".patch"):
            continue
        prefix, rng = None, None
        with open(os.path.join(patch_dir, fname)) as f:
            for line in f:
                if line.startswith("+++ "):
                    path = line[4:].strip()
                    path = path[2:] if path.startswith("b/") else path
                    prefix = PATCH_GROUPS.get(path)
                    continue
                if not line.startswith("+") or prefix is None:
                    continue
                text = line[1:].strip()
                if text.startswith("// @Range:"):
                    parts = text.split(":", 1)[1].split()
                    rng = (float(parts[0]), float(parts[1])) if len(parts) == 2 else None
                elif text.startswith("AP_GROUPINFO(") or text.startswith("AP_GROUPINFO_FLAGS("):
                    name = prefix + text.split('"')[1]
                    found[name] = {"range": rng, "values": set(), "bitmask": False, "renamed": False, "patch": fname}
                    rng = None
    return found


def parse_file(path):
    """Return ([(lineno, name, value_str)], [error strings])."""
    entries, errors = [], []
    with open(path) as f:
        for n, raw in enumerate(f, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            if len(parts) != 2:
                errors.append("%s:%d: expected 'NAME,VALUE', got %r" % (path, n, line))
                continue
            entries.append((n, parts[0], parts[1]))
    return entries, errors


BEYOND_RANGE = "# check_params: beyond-range"


def beyond_range(path):
    """Names a file explicitly allows outside the documented range: '# check_params: beyond-range NAME ...'."""
    names = set()
    with open(path) as f:
        for line in f:
            if line.startswith(BEYOND_RANGE):
                names.update(line[len(BEYOND_RANGE):].split())
    return names


def check_file(path, meta, errors, warnings, notes=None):
    entries, errs = parse_file(path)
    errors.extend(errs)
    allowed = beyond_range(path)
    seen, out = {}, {}
    for n, name, raw in entries:
        where = "%s:%d: %s" % (os.path.relpath(path, ROOT), n, name)
        if name in seen:
            errors.append("%s: duplicate (first at line %d)" % (where, seen[name]))
        seen[name] = n
        try:
            value = float(raw)
        except ValueError:
            errors.append("%s: value %r is not a number" % (where, raw))
            continue
        out[name] = value
        for prefix, feature in UNSUPPORTED_PREFIXES.items():
            if name.startswith(prefix):
                errors.append("%s: %s is not in the MatekF405-Wing build" % (where, feature))
        m = meta.get(name)
        if m is None:
            errors.append("%s: unknown parameter for this firmware version" % where)
            continue
        if m["renamed"]:
            warnings.append("%s: documentation mentions a rename; check for a newer name" % where)
        if m["range"] and not (m["range"][0] <= value <= m["range"][1]):
            text = "%s: %s outside range %s..%s" % (where, raw, *m["range"])
            if name in allowed:
                if notes is not None:
                    notes.append(text + " (allowed by the file)")
            else:
                errors.append(text)
        # Short enum lists are often partial (e.g. pin numbers), so only warn on longer ones.
        if len(m["values"]) >= 3 and not m["bitmask"]:
            if raw not in m["values"] and ("%g" % value) not in m["values"]:
                warnings.append("%s: %s is not a listed value" % (where, raw))
    return out


TAIL_SERVO_FUNCTIONS = (19, 21)      # Elevator, Rudder: the tail gimbal servos
TAIL_SERVO_LIMIT_US = 185            # 25 deg of a 270 deg / 2000 us servo, the firmware's hard limit (patch 0005)


def tail_servo_errors(params, label):
    """SERVOn_MIN/MAX of the tail servos further than TAIL_SERVO_LIMIT_US from SERVOn_TRIM."""
    errors = []
    for n in range(1, 17):
        if int(params.get("SERVO%d_FUNCTION" % n, 0)) not in TAIL_SERVO_FUNCTIONS:
            continue
        trim = params.get("SERVO%d_TRIM" % n, 1500.0)
        low, high = params.get("SERVO%d_MIN" % n, 1100.0), params.get("SERVO%d_MAX" % n, 1900.0)
        if trim - low > TAIL_SERVO_LIMIT_US or high - trim > TAIL_SERVO_LIMIT_US:
            errors.append("%s: SERVO%d %g..%g around trim %g is wider than +-%d us (25 deg, hard limit)"
                          % (label, n, low, high, trim, TAIL_SERVO_LIMIT_US))
    return errors


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("files", nargs="*")
    ap.add_argument("--metadata", help="local apm.pdef.xml instead of downloading")
    args = ap.parse_args()

    pin = read_pin()
    meta = load_metadata(args.metadata, pin)
    patched = {n: m for n, m in load_patch_params().items() if n not in meta}
    meta.update(patched)
    base = os.path.join(ROOT, "params", "baseline.param")
    profiles_dir = os.path.join(ROOT, "params", "profiles")
    profiles = sorted(
        os.path.join(profiles_dir, f) for f in os.listdir(profiles_dir) if f.endswith(".param")
    ) if os.path.isdir(profiles_dir) else []
    # layers: params/*.param besides the baseline (e.g. tailsitter.param), loaded between baseline and profile
    layers = sorted(os.path.join(ROOT, "params", f) for f in os.listdir(os.path.join(ROOT, "params"))
                    if f.endswith(".param") and f != "baseline.param")
    airframes_dir = os.path.join(ROOT, "params", "airframes")
    airframes = sorted(
        os.path.join(airframes_dir, f) for f in os.listdir(airframes_dir) if f.endswith(".param")
    ) if os.path.isdir(airframes_dir) else []
    files = args.files or [base] + layers + airframes + profiles

    errors, warnings, parsed, notes = [], [], {}, []
    for path in files:
        parsed[path] = check_file(path, meta, errors, warnings, notes)

    # A layer may override the baseline on purpose (listed); a profile must not override either.
    if base in parsed:
        for path in parsed:
            if path in layers:
                over = sorted(set(parsed[path]) & set(parsed[base]))
                if over:
                    notes.append("%s overrides baseline.param: %s" % (os.path.relpath(path, ROOT), ", ".join(over)))
    lower = [p for p in parsed if p == base or p in layers]
    for path, params in parsed.items():
        if path in lower:
            continue
        for other in lower:
            for name in sorted(set(params) & set(parsed[other])):
                errors.append("%s: %s also set in %s" % (os.path.relpath(path, ROOT), name, os.path.relpath(other, ROOT)))

    # Every profile must set the same parameters, so loading one overwrites the other; the same for the airframes.
    # Airframes and profiles must not share parameters either.
    for group, label in (([p for p in parsed if p in airframes], "airframe"),
                         ([p for p in parsed if p not in lower and p not in airframes], "profile")):
        if len(group) > 1:
            keys = {p: set(parsed[p]) for p in group}
            union = set().union(*keys.values())
            for path in group:
                for name in sorted(union - keys[path]):
                    errors.append("%s: %s is set by another %s but not here" % (os.path.relpath(path, ROOT), name, label))
    for a in (p for p in parsed if p in airframes):
        for prof in (p for p in parsed if p not in lower and p not in airframes):
            for name in sorted(set(parsed[a]) & set(parsed[prof])):
                errors.append("%s: %s also set in %s" % (os.path.relpath(prof, ROOT), name, os.path.relpath(a, ROOT)))

    # The tail gimbal servos may never be set wider than the firmware's hard limit (patch 0005), in any combination
    # the tools load: baseline + layers alone, and with each profile or bench file on top.
    def values(path):
        if path in parsed:
            return parsed[path]
        return {name: float(raw) for _, name, raw in parse_file(path)[0]}
    stack = {}
    for path in [base] + layers:
        stack.update(values(path))
    # without an airframe file the servo range is the firmware default; with airframes only full stacks count
    combos = [] if airframes else [("baseline + layers", stack)]
    tops = [p for p in files if p != base and p not in layers and p not in airframes]
    for frame in airframes or [None]:
        framed = dict(stack, **values(frame)) if frame else stack
        frame_label = " + " + os.path.relpath(frame, ROOT) if frame else ""
        if frame:
            combos.append(("baseline + layers" + frame_label, framed))
        for path in tops:
            combos.append(("baseline + layers%s + %s" % (frame_label, os.path.relpath(path, ROOT)),
                           dict(framed, **values(path))))
    for label, merged in combos:
        errors.extend(tail_servo_errors(merged, label))

    for n in notes:
        print("note: " + n)
    custom = sorted({n for params in parsed.values() for n in params if n in patched})
    if custom:
        print("custom firmware only (firmware/patches): " + ", ".join(
            "%s (%s)" % (n, patched[n]["patch"]) for n in custom))
    for w in warnings:
        print("warning: " + w)
    for e in errors:
        print("error: " + e)
    total = sum(len(p) for p in parsed.values())
    print("%d file(s), %d parameter(s) checked against %s %s: %d error(s), %d warning(s)"
          % (len(parsed), total, pin["VEHICLE"], pin["VERSION"], len(errors), len(warnings)))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
