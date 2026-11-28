"""Automated pre-flight checks. Pure functions over a snapshot of MAVLink messages and parameters."""
import os
from collections import namedtuple

from pymavlink import mavutil

from .. import ROOT
from . import params as P

Check = namedtuple("Check", "status name detail")
OK, WARN, FAIL = "OK", "WARN", "FAIL"

EKF_REQUIRED = (mavutil.mavlink.EKF_ATTITUDE | mavutil.mavlink.EKF_VELOCITY_HORIZ |
                mavutil.mavlink.EKF_POS_HORIZ_ABS | mavutil.mavlink.EKF_POS_VERT_ABS)
EKF_BAD = mavutil.mavlink.EKF_CONST_POS_MODE | mavutil.mavlink.EKF_UNINITIALIZED
EKF_NAMES = ((mavutil.mavlink.EKF_ATTITUDE, "attitude"), (mavutil.mavlink.EKF_VELOCITY_HORIZ, "horizontal velocity"),
             (mavutil.mavlink.EKF_VELOCITY_VERT, "vertical velocity"), (mavutil.mavlink.EKF_POS_HORIZ_ABS, "position"),
             (mavutil.mavlink.EKF_POS_VERT_ABS, "height"))


def ekf_text(flags):
    """What the EKF has and lacks, with the usual reason when it has no position."""
    missing = [name for bit, name in EKF_NAMES if not flags & bit]
    text = "flags 0x%x" % flags
    if missing:
        text += ", no " + ", no ".join(missing)
    if flags & mavutil.mavlink.EKF_UNINITIALIZED:
        text += "; not initialised yet"
    elif flags & mavutil.mavlink.EKF_CONST_POS_MODE:
        text += ("; constant position mode: the EKF does not use the GPS yet (heading not aligned: calibrate the "
                 "compass, check AHRS_ORIENTATION, wait for a good GPS fix outdoors)")
    return text
PREARM_BIT = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
ELRS_LINKS = ("elrs", "sitl-elrs")


def pinned_version():
    with open(os.path.join(ROOT, "ardupilot.version")) as f:
        for line in f:
            if line.startswith("VERSION="):
                return line.split("=", 1)[1].strip()
    return None


def decode_version(flight_sw_version):
    v = int(flight_sw_version)
    return "%d.%d.%d" % ((v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF)


def run_checks(msgs, statustext, actual_params, link_name, sim=False, airframe=None):
    """msgs: {type: latest message}. airframe: params/airframes name, None = the one the vehicle matches (not in
    SITL). Returns a list of Check."""
    out = []

    ver = msgs.get("AUTOPILOT_VERSION")
    want = pinned_version()
    if ver is None:
        out.append(Check(WARN, "firmware", "AUTOPILOT_VERSION not received"))
    else:
        have = decode_version(ver.flight_sw_version)
        out.append(Check(OK if have == want else FAIL, "firmware", "ArduPlane %s (pinned %s)" % (have, want)))

    hb = msgs.get("HEARTBEAT")
    if hb is None:
        out.append(Check(FAIL, "vehicle", "no heartbeat"))
    else:
        fixed_wing = hb.type == mavutil.mavlink.MAV_TYPE_FIXED_WING
        out.append(Check(OK if fixed_wing else FAIL, "vehicle", "MAV_TYPE %d" % hb.type))
        armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        out.append(Check(FAIL if armed else OK, "disarmed", "armed!" if armed else "disarmed"))

    profile = P.detect_profile(actual_params)
    if profile is None:
        out.append(Check(FAIL, "profile", "SERIAL1_PROTOCOL=%s matches no profile" % actual_params.get("SERIAL1_PROTOCOL")))
    else:
        if link_name in ELRS_LINKS and profile != "laptop":
            out.append(Check(FAIL, "profile", "connected over ELRS MAVLink but the vehicle has the %s profile" % profile))
        else:
            out.append(Check(OK, "profile", profile))
        layers = P.sim_layers() if sim else True
        if not sim and airframe is None:
            found = P.detect_airframes(actual_params)
            if len(found) == 1:
                airframe = found[0]
            else:
                out.append(Check(FAIL, "airframe", "%s: pass --airframe %s" % (
                    "matches no airframe file" if not found else "matches several (%s)" % ", ".join(found),
                    "|".join(P.AIRFRAMES))))
        expected = P.expected(profile, layers, airframe)
        if sim:
            expected.update(P.load(os.path.join(ROOT, "sim", "sitl.param")))
        differences = P.diff(expected, actual_params)
        wrong = [d for d in differences if d[2] is not None]
        missing = [d[0] for d in differences if d[2] is None]
        if wrong:
            shown = ", ".join("%s=%g (want %g)" % (n, h, w) for n, w, h in wrong[:5])
            more = "" if len(wrong) <= 5 else " and %d more" % (len(wrong) - 5)
            out.append(Check(FAIL, "parameters", shown + more))
        else:
            out.append(Check(OK, "parameters", "match %s%s" % (P.describe(profile, layers, airframe),
                                                                " + sim" if sim else "")))
        if missing:
            # On the board a missing parameter means the firmware lacks the feature. The SITL build
            # has no DShot/BLHeli output, so its SERVO_BLH_* parameters do not exist there.
            out.append(Check(WARN if sim else FAIL, "firmware features",
                             "not in this firmware: " + ", ".join(missing)))

    gps = msgs.get("GPS_RAW_INT")
    if gps is None:
        out.append(Check(FAIL, "gps", "no GPS_RAW_INT"))
    elif gps.fix_type < 3:
        out.append(Check(FAIL, "gps", "fix type %d, satellites %d" % (gps.fix_type, gps.satellites_visible)))
    else:
        status = OK if gps.satellites_visible >= 6 else WARN
        out.append(Check(status, "gps", "3D fix, %d satellites" % gps.satellites_visible))

    ekf = msgs.get("EKF_STATUS_REPORT")
    if ekf is None:
        out.append(Check(FAIL, "ekf", "no EKF_STATUS_REPORT"))
    else:
        good = (ekf.flags & EKF_REQUIRED) == EKF_REQUIRED and not ekf.flags & EKF_BAD
        out.append(Check(OK if good else FAIL, "ekf", ekf_text(ekf.flags)))

    sys_status = msgs.get("SYS_STATUS")
    arm_volt = actual_params.get("BATT_ARM_VOLT", 0.0)
    if sys_status is None:
        out.append(Check(FAIL, "battery", "no SYS_STATUS"))
    else:
        volts = sys_status.voltage_battery / 1000.0
        status = FAIL if volts < arm_volt else (WARN if volts < arm_volt + 0.3 else OK)
        out.append(Check(status, "battery", "%.2f V (arm limit %.1f V)" % (volts, arm_volt)))
        present = sys_status.onboard_control_sensors_present & PREARM_BIT
        healthy = sys_status.onboard_control_sensors_health & PREARM_BIT
        prearm_msgs = sorted({t for t in statustext if t.startswith("PreArm")})
        if not present:
            out.append(Check(WARN, "prearm", "vehicle does not report pre-arm state"))
        elif healthy:
            out.append(Check(OK, "prearm", "all pre-arm checks pass"))
        else:
            out.append(Check(FAIL, "prearm", "; ".join(prearm_msgs) or "failing (no PreArm text received yet)"))

    hud = msgs.get("VFR_HUD")
    if hud is not None:
        status = OK if hud.airspeed < 3.0 else WARN
        out.append(Check(status, "airspeed", "%.1f m/s on the ground (expect ~0; wind or a blocked pitot shows here)" % hud.airspeed))

    rc = msgs.get("RC_CHANNELS")
    if rc is None or rc.chancount < 6:
        out.append(Check(FAIL, "rc", "no RC input" if rc is None else "%d channels" % rc.chancount))
    else:
        arm_low = rc.chan5_raw < 1200
        out.append(Check(OK if arm_low else WARN, "rc",
                         "%d channels, CH5 arm switch %s, CH6 %d us" % (rc.chancount, "down" if arm_low else "UP", rc.chan6_raw)))
    return out


def worst(checks):
    statuses = {c.status for c in checks}
    return FAIL if FAIL in statuses else (WARN if WARN in statuses else OK)
