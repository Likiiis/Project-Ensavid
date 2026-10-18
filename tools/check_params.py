#!/usr/bin/env python3
"""Validate ArduPilot .param files against the pinned firmware's parameter metadata.

Checks: unknown names, non-numeric values, duplicates, out-of-range values, parameters of
features that are compiled out of the MatekF405-Wing build, profiles that override the
baseline, and profiles that do not all set the same parameters (switching profiles must
overwrite every value the other profile set). Warns on deprecated/renamed names and on
values outside a listed enum.

Usage:
    python3 tools/check_params.py                  # baseline + all profiles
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


def check_file(path, meta, errors, warnings):
    entries, errs = parse_file(path)
    errors.extend(errs)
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
            errors.append("%s: %s outside range %s..%s" % (where, raw, *m["range"]))
        # Short enum lists are often partial (e.g. pin numbers), so only warn on longer ones.
        if len(m["values"]) >= 3 and not m["bitmask"]:
            if raw not in m["values"] and ("%g" % value) not in m["values"]:
                warnings.append("%s: %s is not a listed value" % (where, raw))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("files", nargs="*")
    ap.add_argument("--metadata", help="local apm.pdef.xml instead of downloading")
    args = ap.parse_args()

    pin = read_pin()
    meta = load_metadata(args.metadata, pin)
    base = os.path.join(ROOT, "params", "baseline.param")
    profiles_dir = os.path.join(ROOT, "params", "profiles")
    profiles = sorted(
        os.path.join(profiles_dir, f) for f in os.listdir(profiles_dir) if f.endswith(".param")
    ) if os.path.isdir(profiles_dir) else []
    files = args.files or [base] + profiles

    errors, warnings, parsed = [], [], {}
    for path in files:
        parsed[path] = check_file(path, meta, errors, warnings)

    # A profile must not silently override the baseline.
    if base in parsed:
        for path, params in parsed.items():
            if path != base:
                for name in sorted(set(params) & set(parsed[base])):
                    errors.append("%s: %s also set in baseline.param" % (os.path.relpath(path, ROOT), name))

    # Every profile must set the same parameters, so loading one overwrites the other.
    others = [p for p in parsed if p != base]
    if len(others) > 1:
        keys = {p: set(parsed[p]) for p in others}
        union = set().union(*keys.values())
        for path in others:
            for name in sorted(union - keys[path]):
                errors.append("%s: %s is set by another profile but not here" % (os.path.relpath(path, ROOT), name))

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
