"""ensavid: command line ground tool for the Ensavid ArduPlane.

    ensavid --link usb preflight
    ensavid --link usb params diff --profile pilot
    ensavid --link usb params push --profile laptop
    ensavid --link elrs status --watch
    ensavid --link sitl --sim preflight          # SITL: expect the sim/sitl.param overrides too

Links: usb (/dev/ttyACM0), elrs (UDP 14550 from the Pocket backpack), sitl, sitl-elrs, or any
pymavlink connection string.
"""
import argparse
import os
import sys

from pymavlink import mavutil

from .. import ROOT
from . import params as P
from . import preflight as PF
from .link import LinkError, Vehicle


def _expected(profile, sim):
    exp = P.expected(profile)
    if sim:
        exp.update(P.load(os.path.join(ROOT, "sim", "sitl.param")))
    return exp


def cmd_params_diff(v, args):
    actual = v.fetch_params()
    profile = args.profile or P.detect_profile(actual)
    if profile is None:
        print("cannot detect the profile from SERIAL1_PROTOCOL; pass --profile")
        return 2
    differences = P.diff(_expected(profile, args.sim), actual)
    print("profile: %s, %d parameters on the vehicle" % (profile, len(actual)))
    for name, want, have in differences:
        print("  %-18s vehicle=%-10s repo=%g" % (name, "missing" if have is None else "%g" % have, want))
    print("no differences" if not differences else "%d difference(s)" % len(differences))
    return 1 if differences else 0


def cmd_params_push(v, args):
    v.pump(1.0)
    if v.armed:
        print("refusing to write parameters while armed")
        return 2
    actual = v.fetch_params()
    differences = [d for d in P.diff(_expected(args.profile, args.sim), actual) if d[2] is not None]
    missing = [d[0] for d in P.diff(_expected(args.profile, args.sim), actual) if d[2] is None]
    if missing:
        print("not on this firmware (skipped): %s" % ", ".join(missing))
    if not differences:
        print("vehicle already matches baseline + %s profile" % args.profile)
        return 0
    for name, want, have in differences:
        print("  %-18s %g -> %g" % (name, have, want))
    if not args.yes and input("write %d parameter(s)? [y/N] " % len(differences)).strip().lower() != "y":
        print("aborted")
        return 1
    failed = [name for name, want, _ in differences if not v.set_param(name, want)]
    if failed:
        print("FAILED to write: %s" % ", ".join(failed))
        return 1
    print("written. Reboot the flight controller: SERIAL*, MAV*, SERVO_BLH_* and similar need a reboot.")
    return 0


def collect_snapshot(v, seconds=5.0):
    v.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION)
    v.command(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)
    v.pump(seconds)
    return v.latest, v.statustext


def cmd_preflight(v, args):
    msgs, texts = collect_snapshot(v)
    actual = v.fetch_params()
    checks = PF.run_checks(msgs, texts, actual, v.link_name, sim=args.sim)
    for c in checks:
        print("[%-4s] %-11s %s" % (c.status, c.name, c.detail))
    result = PF.worst(checks)
    print("RESULT: %s" % result)
    return {PF.OK: 0, PF.WARN: 0, PF.FAIL: 1}[result]


def format_status(v):
    m = v.latest
    hud, gps, sys_status, rc = m.get("VFR_HUD"), m.get("GPS_RAW_INT"), m.get("SYS_STATUS"), m.get("RC_CHANNELS")
    parts = ["%s %s" % (v.mode, "ARMED" if v.armed else "disarmed")]
    if hud:
        parts.append("alt %.1f m  airspeed %.1f m/s  gs %.1f m/s  thr %d%%" % (hud.alt, hud.airspeed, hud.groundspeed, hud.throttle))
    if gps:
        parts.append("gps fix %d sats %d" % (gps.fix_type, gps.satellites_visible))
    if sys_status:
        parts.append("batt %.2f V %.1f A" % (sys_status.voltage_battery / 1000.0, max(0, sys_status.current_battery) / 100.0))
    if rc:
        parts.append("rssi %d" % rc.rssi)
    return " | ".join(parts)


def cmd_status(v, args):
    while True:
        v.pump(1.0)
        print(format_status(v), flush=True)
        if not args.watch:
            return 0


def build_parser():
    ap = argparse.ArgumentParser(prog="ensavid", description=__doc__.split("\n")[0])
    ap.add_argument("--link", default="usb", help="usb, elrs, sitl, sitl-elrs or a pymavlink string")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim", action="store_true", help="also expect the SITL-only overrides in sim/sitl.param")
    sub = ap.add_subparsers(dest="command", required=True)

    p = sub.add_parser("params", help="compare or write parameters against the repository")
    psub = p.add_subparsers(dest="action", required=True)
    d = psub.add_parser("diff")
    d.add_argument("--profile", choices=sorted(P.PROFILES))
    d.set_defaults(func=cmd_params_diff)
    w = psub.add_parser("push")
    w.add_argument("--profile", choices=sorted(P.PROFILES), required=True)
    w.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    w.set_defaults(func=cmd_params_push)

    f = sub.add_parser("preflight", help="automated pre-flight checks")
    f.set_defaults(func=cmd_preflight)

    s = sub.add_parser("status", help="print flight status")
    s.add_argument("--watch", action="store_true")
    s.set_defaults(func=cmd_status)
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        v = Vehicle(args.link, baud=args.baud)
    except LinkError as e:
        print("error: %s" % e)
        return 2
    try:
        return args.func(v, args)
    except KeyboardInterrupt:
        return 130
    finally:
        v.close()


if __name__ == "__main__":
    sys.exit(main())
