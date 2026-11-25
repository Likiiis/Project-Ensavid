"""Bench servo test (props off): the tail servos follow the sticks in MANUAL, the FC outputs are shown live.

MANUAL passes the sticks straight to the surfaces, also disarmed, so this checks the servo outputs, the servo power
and the wiring without any controller in between. The previous flight mode is restored at the end.
"""
import time

from . import params as P

ELEVATOR, RUDDER = 19, 21        # SERVOn_FUNCTION
FULL_TRAVEL = 0.9                # full stick both ways covers at least this share of SERVOn_MIN..MAX
BATTERY_MIN_MV = 6000            # the servo rail is fed from the battery (BEC), not from USB


def outputs(params, function):
    return [n for n in range(1, 17) if int(params.get("SERVO%d_FUNCTION" % n, 0)) == function]


def verdict(name, out, seen, span):
    """(ok, text) from the lowest and highest PWM seen on one output; span = SERVOn_MAX - SERVOn_MIN."""
    low, high = seen
    travel = high - low
    if travel >= FULL_TRAVEL * span:
        return True, "%s (M%d): %d..%d us, travel %d us: OK" % (name, out, low, high, travel)
    return False, ("%s (M%d): %d..%d us, travel only %d us: the stick did not reach this output (check RCMAP and "
                   "the stick, or the output is not in MANUAL)" % (name, out, low, high, travel))


def run(v, seconds, say=print):
    names = ["SERVO%d_%s" % (n, k) for n in range(1, 17) for k in ("FUNCTION", "MIN", "MAX")] + ["RCMAP_PITCH", "RCMAP_YAW"]
    params = {name: v.get_param(name) for name in names}
    pitch_ch, yaw_ch = int(params["RCMAP_PITCH"] or 2), int(params["RCMAP_YAW"] or 4)
    surfaces = [("elevator", out, pitch_ch) for out in outputs(params, ELEVATOR)] + \
               [("rudder", out, yaw_ch) for out in outputs(params, RUDDER)]
    if not surfaces:
        return False, ["no output has the elevator (19) or rudder (21) function"]
    v.pump(1.0)
    if v.armed:
        return False, ["vehicle is armed: disarm first"]
    lines = []
    status = v.latest.get("SYS_STATUS")
    if status is not None and 0 <= status.voltage_battery < BATTERY_MIN_MV:
        lines.append("WARNING: battery %.2f V, is it connected? The servo rail is powered from the battery (BEC): on "
                     "USB alone the outputs change but the servos do not move" % (status.voltage_battery / 1000.0))
        say(lines[-1])
    previous = v.mode
    if not v.set_mode("MANUAL"):
        return False, lines + ["could not switch to MANUAL (mode %s)" % v.mode]
    say("MANUAL for %.0f s: move the PITCH stick fully back and forward, then the YAW stick fully right and left"
        % seconds)
    seen = {out: [9999, 0] for _, out, _ in surfaces}
    end, next_print = time.time() + seconds, 0.0
    try:
        while time.time() < end:
            msg = v.wait_for("SERVO_OUTPUT_RAW", 0.5)
            if msg is None:
                continue
            for _, out, _ in surfaces:
                value = getattr(msg, "servo%d_raw" % out)
                seen[out] = [min(seen[out][0], value), max(seen[out][1], value)]
            if time.time() >= next_print:
                next_print = time.time() + 0.5
                rc = v.latest.get("RC_CHANNELS")
                say("  " + " | ".join("%s CH%d %s -> M%d %d" % (name, ch, getattr(rc, "chan%d_raw" % ch) if rc else "?",
                                                               out, getattr(msg, "servo%d_raw" % out))
                                      for name, out, ch in surfaces))
    finally:
        if previous and previous != "MANUAL":
            v.set_mode(previous)
    ok = True
    for name, out, _ in surfaces:
        span = (params.get("SERVO%d_MAX" % out) or 1900) - (params.get("SERVO%d_MIN" % out) or 1100)
        good, text = verdict(name, out, seen[out], span)
        ok = ok and good
        lines.append(text)
    lines.append("mode back to %s. Outputs moving but a servo still: servo power (battery, BEC on the servo rail), "
                 "plug orientation on the pins (signal / + / -)" % v.mode)
    return ok, lines
