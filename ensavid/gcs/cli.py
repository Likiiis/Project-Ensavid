"""ensavid: command line ground tool for the Ensavid ArduPlane.

    ensavid --link usb preflight
    ensavid --link usb params diff --profile pilot
    ensavid --link usb params push --profile laptop
    ensavid --link usb params get RC2_REVERSED   # params set RC2_REVERSED 1 writes one
    ensavid --link elrs status --watch
    ensavid --link sitl --sim preflight          # SITL: expect the sim/sitl.param overrides too
    ensavid --link elrs mission upload sim/missions/box.waypoints
    ensavid --link elrs mode AUTO
    ensavid --link elrs goto -35.3600 149.1650 80
    ensavid --link usb motortest right 15        # bench, props off: one motor, checks the FC outputs
    ensavid --link usb servotest                 # bench: tail servos follow the sticks in MANUAL, live outputs
    ensavid --link usb --airframe pianka servotrim 5 1650   # tail servo neutral: TRIM and MIN/MAX, FC + airframe file
    ensavid --link usb gnss                      # GPS/compass module detected? fix, satellites
    ensavid --link usb modes                     # mode switch: PWM per position, FLTMODE slot, FC mode
    ensavid --link usb sdcard                    # SD card: logger healthy, test log written (disarmed)
    ensavid --link usb orient                    # board orientation from two poses -> AHRS_ORIENTATION
    ensavid log 00000012.BIN                     # post-flight analysis, no connection needed

Links: usb (/dev/ttyACM0), elrs (UDP 14550 from the Pocket backpack), sitl, sitl-elrs, or any
pymavlink connection string.
"""
import argparse
import math
import os
import re
import sys
import time

from pymavlink import mavutil

from .. import ROOT
from . import params as P
from . import flightlog as FL
from . import gnss as GN
from . import groundtest as GT
from . import mission as M
from . import orient as OR
from . import motortest as MT
from . import preflight as PF
from . import sdcard as SD
from . import servotest as ST
from .link import LinkError, Vehicle


def _layers(sim):
    return P.sim_layers() if sim else True


class AirframeError(Exception):
    pass


def _airframe(args, actual):
    """The airframe to compare with: --airframe, else the one the vehicle already matches; None in SITL."""
    if args.sim:
        return None
    if args.airframe:
        return args.airframe
    found = P.detect_airframes(actual)
    if len(found) == 1:
        return found[0]
    raise AirframeError("which airframe? %s; pass --airframe %s"
                        % ("the vehicle matches none of the airframe files" if not found
                           else "the vehicle matches several (%s)" % ", ".join(found), "|".join(P.AIRFRAMES)))


def _expected(profile, sim, extra=(), airframe=None):
    exp = P.expected(profile, _layers(sim), airframe)
    if sim:
        exp.update(P.load(os.path.join(ROOT, "sim", "sitl.param")))
    for path in extra or ():
        exp.update(P.load(path))
    return exp


def _describe(profile, args, airframe=None):
    extra = "".join(" + %s" % os.path.basename(p) for p in (getattr(args, "extra", None) or ()))
    return P.describe(profile, _layers(args.sim), airframe) + extra


def cmd_params_diff(v, args):
    actual = v.fetch_params()
    profile = args.profile or P.detect_profile(actual)
    if profile is None:
        print("cannot detect the profile from SERIAL1_PROTOCOL; pass --profile")
        return 2
    try:
        airframe = _airframe(args, actual)
    except AirframeError as e:
        print(e)
        return 2
    differences = P.diff(_expected(profile, args.sim, args.extra, airframe), actual)
    print("expected: %s, %d parameters on the vehicle" % (_describe(profile, args, airframe), len(actual)))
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
    try:
        airframe = _airframe(args, actual)
    except AirframeError as e:
        print(e)
        return 2
    expected = _expected(args.profile, args.sim, args.extra, airframe)
    bad = P.tail_servo_violations(dict(actual, **expected))
    if bad:
        print("refusing: the tail servos would go beyond the 25 deg limit: " + "; ".join(bad))
        return 2
    differences = [d for d in P.diff(expected, actual) if d[2] is not None]
    missing = [d[0] for d in P.diff(expected, actual) if d[2] is None]
    later = ("%d parameter(s) do not exist on the vehicle yet: %s\n"
             "Many appear only after an enable parameter takes effect (Q_ENABLE, then Q_TAILSIT_ENABLE): reboot the\n"
             "flight controller and run the same command again until this list stops shrinking. What is left then is\n"
             "not in this firmware." % (len(missing), ", ".join(missing[:8]) + (" ..." if len(missing) > 8 else "")))
    if not differences:
        print("vehicle already matches %s" % _describe(args.profile, args, airframe))
        if missing:
            print(later)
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
    print("written. Reboot the flight controller: SERIAL*, MAV*, SERVO_BLH_*, Q_ENABLE and similar need a reboot.")
    if missing:
        print(later)
    return 0


def cmd_params_save(v, args):
    """Every parameter of the vehicle, calibrations included, to a file params push --extra can load back."""
    actual = v.fetch_params()
    found = P.detect_airframes(actual)
    folder = os.path.dirname(os.path.abspath(args.file))
    os.makedirs(folder, exist_ok=True)
    with open(args.file, "w") as f:
        f.write("# full parameter dump of the vehicle, %d parameters, airframe %s\n"
                % (len(actual), "/".join(found) or "unknown"))
        f.write("# restore: params push --profile ... --extra %s (then reboot and push again)\n" % args.file)
        for name in sorted(actual):
            f.write("%s,%.7g\n" % (name, actual[name]))
    print("saved %d parameters to %s" % (len(actual), args.file))
    return 0


def cmd_params_get(v, args):
    status = 0
    for name in args.names:
        value = v.get_param(name.upper())
        print("%-18s %s" % (name.upper(), "no such parameter (or no answer)" if value is None else "%g" % value))
        status = status or (value is None)
    return 1 if status else 0


def cmd_params_set(v, args):
    name = args.name.upper()
    v.pump(1.0)
    if v.armed:
        print("refusing to write parameters while armed")
        return 2
    old = v.get_param(name)
    if old is None:
        print("%s: no such parameter on the vehicle (or no answer)" % name)
        return 1
    m = re.match(r"SERVO(\d+)_(MIN|MAX|TRIM|FUNCTION)$", name)
    if m:
        n = m.group(1)
        current = {"SERVO%s_%s" % (n, k): v.get_param("SERVO%s_%s" % (n, k)) for k in ("MIN", "MAX", "TRIM", "FUNCTION")}
        bad = P.tail_servo_violations(dict({k: x for k, x in current.items() if x is not None}, **{name: args.value}))
        if bad:
            print("refusing: " + "; ".join(bad) + ". Move SERVO%s_TRIM first, then MIN/MAX within +-%d us of it"
                  % (n, P.TAIL_SERVO_LIMIT_US))
            return 2
    ok = v.set_param(name, args.value)
    print("%s %g -> %g: %s" % (name, old, args.value, "OK" if ok else "FAILED"))
    if ok and not re.match(r"(RC\d+_|SERVO\d+_(MIN|MAX|TRIM|REVERSED)$)", name):   # these apply at once
        print("some parameters need a reboot of the flight controller to take effect")
    return 0 if ok else 1


TAIL_HALF_RANGE_US = 149     # +-20 deg working range of the tail servos around SERVOn_TRIM (baseline.param)


def cmd_servotrim(v, args):
    """Move one tail servo's neutral: SERVOn_TRIM and MIN/MAX = TRIM -+149 us together, within the 25 deg limit."""
    n, trim = args.output, args.pwm
    v.pump(1.0)
    if v.armed:
        print("refusing to write parameters while armed")
        return 2
    function = v.get_param("SERVO%d_FUNCTION" % n)
    if function is None or int(function) not in P.TAIL_SERVO_FUNCTIONS:
        print("output %d is not a tail servo (SERVO%d_FUNCTION %s, expected 19 or 21)" % (n, n, function))
        return 2
    if not 500 + TAIL_HALF_RANGE_US <= trim <= 2500 - TAIL_HALF_RANGE_US:
        print("trim %d leaves no +-%d us inside 500..2500" % (trim, TAIL_HALF_RANGE_US))
        return 2
    values = [("SERVO%d_TRIM" % n, trim), ("SERVO%d_MIN" % n, trim - TAIL_HALF_RANGE_US),
              ("SERVO%d_MAX" % n, trim + TAIL_HALF_RANGE_US)]
    failed = [name for name, value in values if not v.set_param(name, value)]
    if failed:
        print("FAILED to write: %s" % ", ".join(failed))
        return 1
    print("output %d: trim %d, range %d..%d us (+-20 deg) written to the FC" % (n, trim, trim - TAIL_HALF_RANGE_US,
                                                                               trim + TAIL_HALF_RANGE_US))
    if args.airframe:
        path = P.AIRFRAMES[args.airframe]
        P.set_in_file(path, values)
        print("and to %s: commit it (git commit -am 'Trim tail servo %d'), or the next params push puts the old "
              "values back" % (os.path.relpath(path, ROOT), n))
    else:
        print("only on the FC: the next params push puts the old values back. Add --airframe pianka|aero to also write "
              "them into params/airframes/<airframe>.param")
    return 0


def collect_snapshot(v, seconds=5.0):
    v.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION)
    v.command(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)
    v.pump(seconds)
    return v.latest, v.statustext


def cmd_preflight(v, args):
    msgs, texts = collect_snapshot(v)
    actual = v.fetch_params()
    checks = PF.run_checks(msgs, texts, actual, v.link_name, sim=args.sim, airframe=args.airframe)
    for c in checks:
        print("[%-4s] %-11s %s" % (c.status, c.name, c.detail))
    result = PF.worst(checks)
    print("RESULT: %s" % result)
    return {PF.OK: 0, PF.WARN: 0, PF.FAIL: 1}[result]


def format_status(v):
    m = v.latest
    hud, gps, sys_status, rc = m.get("VFR_HUD"), m.get("GPS_RAW_INT"), m.get("SYS_STATUS"), m.get("RC_CHANNELS")
    parts = ["%s %s" % (v.mode, "ARMED" if v.armed else "disarmed")]
    att = m.get("ATTITUDE")
    if att:
        parts.append("roll %+.0f pitch %+.0f yaw %.0f deg" % (math.degrees(att.roll), math.degrees(att.pitch),
                                                             math.degrees(att.yaw) % 360))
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


def _confirm(args, question):
    return args.yes or input(question + " [y/N] ").strip().lower() == "y"


def cmd_mission(v, args):
    if args.action == "upload":
        items = M.load_wpl(args.file)
        v.pump(1.0)
        if v.armed and v.mode == "AUTO" and not _confirm(args, "vehicle is flying AUTO, replace the mission?"):
            return 1
        M.upload(v, items)
        back = M.download(v)
        ok = M.same_mission(items, back)
        print("uploaded %d items, read back %s" % (len(items), "OK" if ok else "DIFFERENT"))
        return 0 if ok else 1
    if args.action == "download":
        items = M.download(v)
        M.save_wpl(items, args.file)
        print("saved %d items to %s" % (len(items), args.file))
        return 0
    M.clear(v)
    print("mission cleared")
    return 0


def cmd_mode(v, args):
    ok = v.set_mode(args.name.upper())
    print("mode %s: %s" % (args.name.upper(), "OK" if ok else "not confirmed"))
    return 0 if ok else 1


def cmd_arm(v, args):
    v.pump(1.0)
    if args.command == "arm":
        if not _confirm(args, "ARM the motors (props spin in automatic modes)?"):
            return 1
        result = v.arm()
    else:
        hud = v.latest.get("VFR_HUD")
        if hud is not None and hud.groundspeed > 3 and not args.force:
            print("refusing to disarm while moving (%.1f m/s); --force overrides" % hud.groundspeed)
            return 2
        result = v.disarm()
    print("%s: %s" % (args.command, "accepted" if result == 0 else "result %s" % result))
    return 0 if result == 0 else 1


def cmd_goto(v, args):
    result = v.goto(args.lat, args.lon, args.alt, radius=args.radius)
    print("goto: %s" % ("accepted (GUIDED)" if result == 0 else "result %s" % result))
    return 0 if result == 0 else 1


def cmd_groundtest(v, args):
    print("Bench test. REMOVE ALL PROPELLERS. Battery connected, transmitter on.")
    only = set(args.only.split(",")) if args.only else None
    results = GT.run(v, v.fetch_params(), only=only)
    print("\n== summary")
    for r in results:
        print("[%-4s] %-20s %s" % (r.status, r.step, r.detail))
    return 1 if any(r.status == GT.FAIL for r in results) else 0


def cmd_motortest(v, args):
    if not 0 < args.percent <= 100:
        print("percent must be 1-100")
        return 2
    which = "both motors" if args.motor == "both" else "%s motor" % args.motor
    if not _confirm(args, "PROPELLERS OFF? %s at %d %% for %.0f s" % (which, args.percent, args.time)):
        return 1
    if args.percent > 30 and not args.yes and input(
            "above 30 % the motor runs fast and the airframe shakes: hold it down, nothing loose near the motor. "
            "Type FULL to go on: ").strip() != "FULL":
        return 1
    ok, lines = MT.run(v, args.motor, args.percent, args.time)
    for line in lines:
        print(line)
    return 0 if ok else 1


def cmd_servotest(v, args):
    ok, lines = ST.run(v, args.time)
    for line in lines:
        print(line)
    return 0 if ok else 1


def cmd_gnss(v, args):
    ok, lines = GN.run(v, args.time)
    for line in lines:
        print(line)
    return 0 if ok else 1


def cmd_sdcard(v, args):
    ok, lines = SD.run(v, write=not args.no_write)
    for line in lines:
        print(line)
    return 0 if ok else 1


MODE_SLOTS = ((1230, 1), (1360, 2), (1490, 3), (1620, 4), (1749, 5), (2199, 6))   # ArduPlane RC_Channel::read_6pos


def mode_slot(pwm):
    """FLTMODE slot 1..6 ArduPlane reads from the mode channel PWM, None when the signal is out of range."""
    if pwm is None or pwm <= 900 or pwm >= 2200:
        return None
    return next(slot for top, slot in MODE_SLOTS if pwm <= top)


def cmd_modes(v, args):
    """Mode switch check: FLTMODE1..6, live PWM of the mode channel, the slot it falls in and the mode the FC reports."""
    ch = int(v.get_param("FLTMODE_CH") or 0)
    names = {num: name for name, num in v.mav.mode_mapping().items()}
    slots = {n: v.get_param("FLTMODE%d" % n) for n in range(1, 7)}
    print("FLTMODE_CH %d: " % ch + ", ".join("%d %s" % (n, names.get(int(m), "?") if m is not None else "?")
                                              for n, m in slots.items()))
    if not 1 <= ch <= 16:
        print("FLTMODE_CH is not a channel")
        return 1
    print("move the mode switch through all positions (%g s)..." % args.time)
    v.statustext.clear()
    seen, end, last = {}, time.time() + args.time, None
    while time.time() < end:
        msg = v.wait_for("RC_CHANNELS", 1.0)
        if msg is None:
            continue
        pwm = getattr(msg, "chan%d_raw" % ch)
        slot = mode_slot(pwm)
        want = names.get(int(slots[slot])) if slot and slots[slot] is not None else None
        line = "CH%d %4d us -> FLTMODE%s %-8s FC mode %s" % (ch, pwm, slot or "?", want or "-", v.mode)
        if line != last:
            print(line)
            last = line
        if slot:
            seen[slot] = (pwm, want, v.mode)
    for t in v.statustext[-5:]:
        print("message: " + t)
    if not seen:
        print("no RC_CHANNELS from the FC, or the mode channel is out of range (receiver bound? transmitter on?)")
        return 1
    print("positions seen: " + ", ".join("FLTMODE%d (%d us) = %s" % (s, p, w) for s, (p, w, _) in sorted(seen.items())))
    return 0


def cmd_orient(v, args):
    ok, lines = OR.run(v)
    for line in lines:
        print(line)
    return 0 if ok else 1


def cmd_magcal(v, args):
    """Fast compass calibration from GPS (MAV_CMD_FIXED_MAG_CAL_YAW): the nose points to a known heading."""
    v.pump(2.0)
    if v.armed:
        print("refusing while armed")
        return 2
    gps = v.latest.get("GPS_RAW_INT")
    if gps is None or gps.fix_type < 3:
        print("no 3D GPS fix (fix %s, %s satellites): the fast calibration needs the position for the earth's field. "
              "Wait outdoors with open sky (ensavid gnss), or calibrate by rotating the airframe in QGC"
              % (None if gps is None else gps.fix_type, None if gps is None else gps.satellites_visible))
        return 2
    if not args.yes and input("airframe level, nose pointing to %.0f deg (0 = north), still? [y/N] " % args.heading) \
            .strip().lower() != "y":
        return 1
    v.statustext.clear()
    result = v.command(mavutil.mavlink.MAV_CMD_FIXED_MAG_CAL_YAW, args.heading, 0, 0, 0, timeout=10.0)
    v.pump(2.0)
    texts = [t for t in v.statustext if "mag" in t.lower() or "compass" in t.lower()]
    print("fast compass calibration: %s %s" % ("done" if result == 0 else "FAILED (result %s)" % result,
                                                 " / ".join(texts[-3:])))
    if result == 0:
        print("reboot the FC, then check: params get COMPASS_OFS_X COMPASS_OFS_Y COMPASS_OFS_Z (each below ~300)")
    return 0 if result == 0 else 1


def cmd_log(args):
    data, params = FL.read(args.file)
    if not data:
        print("no log messages in %s" % args.file)
        return 1
    if args.timeline:
        start, end = args.timeline
        print("\n".join(FL.timeline(data, start, end, args.step)))
        return 0
    report = FL.analyse(data, params)
    print(FL.format_report(report))
    return 1 if any(level == FL.BAD for level, _ in report["findings"]) else 0


def build_parser():
    ap = argparse.ArgumentParser(prog="ensavid", description=__doc__.split("\n")[0])
    ap.add_argument("--link", default="usb", help="usb, elrs, sitl, sitl-elrs or a pymavlink string")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sim", action="store_true", help="also expect the SITL-only overrides in sim/sitl.param")
    ap.add_argument("--airframe", choices=sorted(P.AIRFRAMES), default=os.environ.get("ENSAVID_AIRFRAME") or None,
                    help="airframe file in params/airframes (default: $ENSAVID_AIRFRAME, else the one the vehicle "
                         "already matches)")
    sub = ap.add_subparsers(dest="command", required=True)

    p = sub.add_parser("params", help="compare or write parameters against the repository")
    psub = p.add_subparsers(dest="action", required=True)
    d = psub.add_parser("diff")
    d.add_argument("--profile", choices=sorted(P.PROFILES))
    d.add_argument("--extra", action="append", metavar="FILE",
                   help="also expect this file on top, e.g. params/bench/no-gnss.param (repeatable)")
    d.set_defaults(func=cmd_params_diff)
    w = psub.add_parser("push")
    w.add_argument("--profile", choices=sorted(P.PROFILES), required=True)
    w.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    w.add_argument("--extra", action="append", metavar="FILE",
                   help="write this file on top, e.g. params/bench/no-gnss.param for bench tests without GPS/compass; "
                        "a later push without it restores the normal values")
    w.set_defaults(func=cmd_params_push)
    sv = psub.add_parser("save", help="save every parameter of the vehicle (calibrations included) to a file")
    sv.add_argument("file", help="e.g. params/snapshots/pianka.param")
    sv.set_defaults(func=cmd_params_save)
    gp = psub.add_parser("get", help="read parameters, e.g. params get RC2_REVERSED RCMAP_PITCH")
    gp.add_argument("names", nargs="+")
    gp.set_defaults(func=cmd_params_get)
    sp = psub.add_parser("set", help="write one parameter, e.g. params set RC2_REVERSED 1")
    sp.add_argument("name")
    sp.add_argument("value", type=float)
    sp.set_defaults(func=cmd_params_set)

    f = sub.add_parser("preflight", help="automated pre-flight checks")
    f.set_defaults(func=cmd_preflight)

    s = sub.add_parser("status", help="print flight status")
    s.add_argument("--watch", action="store_true")
    s.set_defaults(func=cmd_status)

    m = sub.add_parser("mission", help="upload / download / clear the mission (QGC WPL 110 files)")
    msub = m.add_subparsers(dest="action", required=True)
    for name in ("upload", "download"):
        x = msub.add_parser(name)
        x.add_argument("file")
        x.add_argument("--yes", action="store_true")
    msub.add_parser("clear")
    m.set_defaults(func=cmd_mission)

    md = sub.add_parser("mode", help="change flight mode, e.g. FBWA, AUTO, RTL, LOITER, GUIDED")
    md.add_argument("name")
    md.set_defaults(func=cmd_mode)

    for name in ("arm", "disarm"):
        a = sub.add_parser(name)
        a.add_argument("--yes", action="store_true", help="do not ask for confirmation")
        a.add_argument("--force", action="store_true", help="disarm even while moving")
        a.set_defaults(func=cmd_arm)

    g = sub.add_parser("goto", help="fly to a point in GUIDED (altitude relative to home)")
    g.add_argument("lat", type=float)
    g.add_argument("lon", type=float)
    g.add_argument("alt", type=float)
    g.add_argument("--radius", type=float, default=0.0, help="loiter radius in m (0 = WP_LOITER_RAD)")
    g.set_defaults(func=cmd_goto)

    gt = sub.add_parser("groundtest", help="guided bench test from docs/bring-up.md (props off)")
    gt.add_argument("--only", help="comma separated steps: " + ",".join(n for n, _ in GT.STEPS))
    gt.set_defaults(func=cmd_groundtest)

    mt = sub.add_parser("motortest", help="spin one motor disarmed (props off) and check the FC outputs")
    mt.add_argument("motor", choices=sorted(MT.SEQ))
    mt.add_argument("percent", type=int, nargs="?", default=15,
                    help="throttle 1-100 %% (default 15; above 30 asks once more)")
    mt.add_argument("--time", type=float, default=3.0, help="seconds (default 3)")
    mt.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    mt.set_defaults(func=cmd_motortest)

    st = sub.add_parser("servotrim", help="move a tail servo's neutral: TRIM and MIN/MAX (+-20 deg) together")
    st.add_argument("output", type=int, help="5 (pitch) or 6 (yaw)")
    st.add_argument("pwm", type=int, help="new SERVOn_TRIM, where the surface stands straight")
    st.set_defaults(func=cmd_servotrim)

    so = sub.add_parser("servotest", help="tail servos follow the sticks in MANUAL, outputs shown live (disarmed)")
    so.add_argument("--time", type=float, default=20.0, help="seconds (default 20)")
    so.set_defaults(func=cmd_servotest)

    gn = sub.add_parser("gnss", help="is the GPS/compass module detected, fix and satellites")
    gn.add_argument("--time", type=float, default=10.0, help="seconds to watch (default 10)")
    gn.set_defaults(func=cmd_gnss)
    md = sub.add_parser("modes", help="mode switch: live PWM, the FLTMODE slot it selects and the FC mode")
    md.add_argument("--time", type=float, default=20.0, help="seconds (default 20)")
    md.set_defaults(func=cmd_modes)
    sd = sub.add_parser("sdcard", help="is the SD card mounted and does a test log get written (disarmed)")
    sd.add_argument("--no-write", action="store_true", help="only check the logger state and list the logs")
    sd.set_defaults(func=cmd_sdcard)

    orn = sub.add_parser("orient", help="find AHRS_ORIENTATION: airframe level, then standing on its tail")
    orn.set_defaults(func=cmd_orient)

    mc = sub.add_parser("magcal", help="fast compass calibration from GPS: nose to a known heading (needs a 3D fix)")
    mc.add_argument("heading", type=float, nargs="?", default=0.0, help="where the nose points, deg (default 0 = north)")
    mc.add_argument("--yes", action="store_true", help="do not ask for confirmation")
    mc.set_defaults(func=cmd_magcal)

    lg = sub.add_parser("log", help="analyse a DataFlash log (.BIN from the SD card), no connection needed")
    lg.add_argument("file")
    lg.add_argument("--timeline", type=float, nargs=2, metavar=("START", "END"),
                    help="table of attitude, speeds, height, sticks, outputs and battery between two log times (s)")
    lg.add_argument("--step", type=float, default=0.2, help="timeline step in s (default 0.2)")
    lg.set_defaults(func=cmd_log, offline=True)
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    if getattr(args, "offline", False):
        return args.func(args)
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
