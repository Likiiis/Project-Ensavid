"""Post-flight analysis of ArduPlane DataFlash logs (.BIN from the SD card or SITL).

Answers the questions this airframe raises: does roll follow the demand when the tail is the only
roll actuator, does the yaw servo run out of travel, how close is the current to the FC sensor
limit (60 A continuous, 104 A peak), plus vibration, GPS, failsafes and the mode timeline.
"""
import math
from collections import defaultdict

from pymavlink import mavutil

from . import params as P

TYPES = ("ATT", "BAT", "VIBE", "MODE", "ERR", "MSG", "GPS", "CTUN", "RCOU", "ARSP", "BARO", "PARM", "RCIN")
STABILIZED = {"FBWA", "FBWB", "CRUISE", "AUTO", "RTL", "LOITER", "GUIDED", "CIRCLE", "TAKEOFF",
              "AUTOTUNE", "STABILIZE", "THERMAL", "AUTOLAND"}
FLYING_AIRSPEED = 7.0          # m/s (CTUN.As) and
FLYING_HEIGHT = 3.0            # m above the boot altitude (BARO.Alt): both needed to count as flying
SENSOR_CONT_A, SENSOR_PEAK_A = 60.0, 104.0
ERR_SUBSYSTEMS = {1: "MAIN", 2: "RADIO", 3: "COMPASS", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT",
                  7: "FAILSAFE_GPS", 8: "FAILSAFE_GCS", 9: "FAILSAFE_FENCE", 10: "FLIGHT_MODE", 11: "GPS",
                  12: "CRASH_CHECK", 16: "EKFCHECK", 17: "FAILSAFE_EKFINAV", 18: "BARO", 22: "NAVIGATION",
                  24: "EKF_PRIMARY", 25: "THRUST_LOSS_CHECK", 29: "FAILSAFE_VIBE", 30: "INTERNAL_ERROR"}
OK, WARN, BAD = "OK", "WARN", "BAD"


def read(path):
    """Load the message types used here. Returns ({type: [dict]}, {param: value})."""
    data = defaultdict(list)
    params = {}
    log = mavutil.mavlink_connection(path)
    while True:
        msg = log.recv_match(type=list(TYPES))
        if msg is None:
            break
        kind = msg.get_type()
        if kind == "PARM":
            params[msg.Name] = msg.Value
        else:
            data[kind].append(msg.to_dict())
    return data, params


def mode_name(num):
    return mavutil.mode_mapping_apm.get(int(num), str(num))


class _Timeline:
    """Mode and flying state at any TimeUS."""

    def __init__(self, data):
        self.modes = [(m["TimeUS"], mode_name(m["ModeNum"])) for m in data.get("MODE", [])]
        self.speed = [(c["TimeUS"], c["As"]) for c in data.get("CTUN", [])]
        self.height = [(b["TimeUS"], b["Alt"]) for b in data.get("BARO", []) if b.get("I", 0) == 0]

    def flying_mask(self, times):
        """Flying flag for each time in a sorted list: airspeed and height above boot both over threshold.
        Logs without BARO fall back to airspeed only."""
        out, i, j, speed, height = [], 0, 0, 0.0, 0.0 if self.height else FLYING_HEIGHT + 1
        for t in times:
            while i < len(self.speed) and self.speed[i][0] <= t:
                speed = self.speed[i][1]
                i += 1
            while j < len(self.height) and self.height[j][0] <= t:
                height = self.height[j][1]
                j += 1
            out.append(speed > FLYING_AIRSPEED and height > FLYING_HEIGHT)
        return out

    def mode_mask(self, times):
        out, i, mode = [], 0, None
        for t in times:
            while i < len(self.modes) and self.modes[i][0] <= t:
                mode = self.modes[i][1]
                i += 1
            out.append(mode)
        return out


TIMELINE = (  # column, message, field, format
    ("roll", "ATT", "Roll", "%6.1f"), ("pitch", "ATT", "Pitch", "%6.1f"),
    ("aspd", "ARSP", "Airspeed", "%5.1f"), ("gspd", "GPS", "Spd", "%5.1f"), ("alt", "BARO", "Alt", "%6.1f"),
    ("in_pit", "RCIN", "C2", "%5d"), ("in_thr", "RCIN", "C3", "%5d"), ("in_yaw", "RCIN", "C4", "%5d"),
    ("mot_L", "RCOU", "C1", "%5d"), ("mot_R", "RCOU", "C2", "%5d"), ("tail5", "RCOU", "C5", "%5d"),
    ("tail6", "RCOU", "C6", "%5d"), ("volt", "BAT", "Volt", "%5.2f"), ("amp", "BAT", "Curr", "%5.1f"),
)


def timeline(data, start_s, end_s, step_s=0.2):
    """Text table of the key values every step_s between start_s and end_s (seconds of log time): mode,
    attitude, speeds, height above the first baro sample, sticks, outputs, battery."""
    series = {}
    for col, kind, field, _ in TIMELINE:
        rows = [r for r in data.get(kind, []) if field in r and r.get("I", 0) == 0]
        series[col] = ([r["TimeUS"] / 1e6 for r in rows], [r[field] for r in rows])
    alt0 = series["alt"][1][0] if series["alt"][1] else 0.0
    tl = _Timeline(data)
    head = "%7s %-7s" % ("t s", "mode") + "".join(" %6s" % col for col, *_ in TIMELINE)
    lines = [head]
    t, idx = start_s, {col: 0 for col in series}
    while t <= end_s + 1e-9:
        cells = []
        for col, _, _, fmt in TIMELINE:
            times, values = series[col]
            i = idx[col]
            while i + 1 < len(times) and times[i + 1] <= t:
                i += 1
            idx[col] = i
            if not times or times[i] > t:
                cells.append(" %6s" % "-")
                continue
            value = values[i] - alt0 if col == "alt" else values[i]
            cells.append(" " + (fmt % value).rjust(6))
        mode = tl.mode_mask([t * 1e6])[0] or "-"
        lines.append("%7.1f %-7s" % (t, mode) + "".join(cells))
        t += step_s
    return lines


def _pct(n, total):
    return 100.0 * n / total if total else 0.0


def analyse(data, params):
    """Return {"sections": {name: {key: value}}, "findings": [(level, text)]}."""
    tl = _Timeline(data)
    sec, findings = {}, []

    # ---- roll tracking in stabilized modes while flying
    att = data.get("ATT", [])
    times = [a["TimeUS"] for a in att]
    flying = tl.flying_mask(times)
    modes = tl.mode_mask(times)
    errors = [a["DesRoll"] - a["Roll"] for a, f, m in zip(att, flying, modes) if f and m in STABILIZED]
    if errors:
        rms = math.sqrt(sum(e * e for e in errors) / len(errors))
        big = _pct(sum(1 for e in errors if abs(e) > 10), len(errors))
        sec["roll tracking"] = {"samples": len(errors), "rms error deg": round(rms, 1),
                                "max error deg": round(max(abs(e) for e in errors), 1),
                                "time with |error| > 10 deg %": round(big, 1)}
        level = OK if rms < 5 else (WARN if rms < 10 else BAD)
        if level != OK:
            findings.append((level, "roll follows the demand poorly (RMS %.1f deg): tail-only roll is weak or slow; "
                                    "check YAW2SRV_*/RUDD_DT_GAIN tuning, ROLL_DT_GAIN (custom firmware) or more dihedral" % rms))
    else:
        sec["roll tracking"] = {"samples": 0}

    # ---- actuators while flying
    rcou = data.get("RCOU", [])
    if rcou:
        rtimes = [r["TimeUS"] for r in rcou]
        rfly = [r for r, f in zip(rcou, tl.flying_mask(rtimes)) if f]
        sec["actuators"] = {"flying samples": len(rfly)}
        for ch, label in ((5, "tail pitch servo"), (6, "tail yaw servo")):
            lo, hi = params.get("SERVO%d_MIN" % ch, 1100), params.get("SERVO%d_MAX" % ch, 1900)
            sat = _pct(sum(1 for r in rfly if r["C%d" % ch] <= lo + 10 or r["C%d" % ch] >= hi - 10), len(rfly))
            sec["actuators"]["%s at travel limit %%" % label] = round(sat, 1)
            if sat > 10:
                findings.append((WARN if sat < 30 else BAD,
                                 "%s at its travel limit %.0f%% of the flight: not enough control authority" % (label, sat)))
        left, right = P.motor_outputs(params)
        if rfly and left and right:
            def mean(r, outputs):
                return sum(r["C%d" % n] for n in outputs) / float(len(outputs))
            split = [abs(mean(r, left) - mean(r, right)) for r in rfly]
            sec["actuators"]["max left/right throttle split us"] = round(max(split))
            thr_max = params.get("SERVO%d_MAX" % left[0], 1900)
            full = _pct(sum(1 for r in rfly if min(r["C%d" % n] for n in left + right) >= thr_max - 10), len(rfly))
            sec["actuators"]["all motors at full throttle %"] = round(full, 1)

    # ---- battery
    bat = data.get("BAT", [])
    if bat:
        b = {"min voltage V": round(min(x["Volt"] for x in bat), 2),
             "min resting voltage V": round(min(x["VoltR"] for x in bat), 2),
             "max current A": round(max(x["Curr"] for x in bat), 1),
             "used mAh": round(max(x["CurrTot"] for x in bat)),
             "estimated resistance ohm": round(bat[-1]["Res"], 4)}
        sec["battery"] = b
        if b["max current A"] > SENSOR_PEAK_A:
            findings.append((BAD, "current %.0f A above the FC sensor peak rating (%.0f A)" % (b["max current A"], SENSOR_PEAK_A)))
        elif b["max current A"] > SENSOR_CONT_A:
            findings.append((WARN, "current %.0f A above the FC sensor continuous rating (%.0f A): smaller props or lower THR_MAX"
                             % (b["max current A"], SENSOR_CONT_A)))
        crt = params.get("BATT_CRT_VOLT", 0)
        if crt and b["min resting voltage V"] < crt:
            findings.append((BAD, "resting voltage fell to %.2f V, below BATT_CRT_VOLT %.1f V" % (b["min resting voltage V"], crt)))

    # ---- vibration
    vibe = data.get("VIBE", [])
    if vibe:
        worst = max(max(v["VibeX"], v["VibeY"], v["VibeZ"]) for v in vibe)
        clips = max(v["Clip"] for v in vibe)
        sec["vibration"] = {"max m/s/s": round(worst, 1), "accelerometer clips": int(clips)}
        if worst > 60 or clips > 0:
            findings.append((BAD, "vibration %.0f m/s/s, clips %d: balance props, soft-mount the FC" % (worst, clips)))
        elif worst > 30:
            findings.append((WARN, "vibration %.0f m/s/s (aim below 30)" % worst))

    # ---- GPS while flying
    gps = data.get("GPS", [])
    if gps:
        gfly = [g for g, f in zip(gps, tl.flying_mask([g["TimeUS"] for g in gps])) if f] or gps
        sec["gps"] = {"min satellites": min(g["NSats"] for g in gfly), "max hdop": round(max(g["HDop"] for g in gfly), 2),
                      "samples without 3D fix": sum(1 for g in gfly if g["Status"] < 3)}
        if sec["gps"]["samples without 3D fix"]:
            findings.append((BAD, "GPS lost the 3D fix during flight"))

    # ---- airspeed
    ctun = data.get("CTUN", [])
    flying_as = [c["As"] for c, f in zip(ctun, tl.flying_mask([c["TimeUS"] for c in ctun])) if f]
    if flying_as:
        sec["airspeed"] = {"max m/s": round(max(flying_as), 1), "min while flying m/s": round(min(flying_as), 1)}
        aspd_min = params.get("AIRSPEED_MIN")
        if aspd_min and min(flying_as) < aspd_min:
            findings.append((WARN, "airspeed dropped to %.1f m/s, below AIRSPEED_MIN %.0f" % (min(flying_as), aspd_min)))

    # ---- events
    events = []
    for m in data.get("MODE", []):
        events.append((m["TimeUS"], "mode %s" % mode_name(m["ModeNum"])))
    for e in data.get("ERR", []):
        name = ERR_SUBSYSTEMS.get(e["Subsys"], "subsystem %d" % e["Subsys"])
        state = ("occurred" if e["ECode"] else "resolved") if name.startswith("FAILSAFE") else "code %d" % e["ECode"]
        events.append((e["TimeUS"], "ERR %s %s" % (name, state)))
        if name.startswith("FAILSAFE") and e["ECode"]:
            findings.append((WARN, "%s occurred at %.0f s" % (name, e["TimeUS"] / 1e6)))
    keywords = ("failsafe", "low", "crash", "ekf", "prearm", "error", "lost")
    for m in data.get("MSG", []):
        if any(k in m["Message"].lower() for k in keywords):
            events.append((m["TimeUS"], "MSG %s" % m["Message"]))
    events.sort()
    sec["events"] = {"%7.1f s" % (t / 1e6): text for t, text in events}

    order = {BAD: 0, WARN: 1, OK: 2}
    findings.sort(key=lambda f: order[f[0]])
    return {"sections": sec, "findings": findings}


def format_report(report):
    lines = []
    for name, values in report["sections"].items():
        lines.append("== %s" % name)
        for k, v in values.items():
            lines.append("   %-40s %s" % (k, v))
    lines.append("== findings")
    if not report["findings"]:
        lines.append("   OK: nothing above the thresholds")
    for level, text in report["findings"]:
        lines.append("   [%s] %s" % (level, text))
    return "\n".join(lines)
