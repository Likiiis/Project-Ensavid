"""Bench motor test (props off): spin one motor through MAV_CMD_DO_MOTOR_TEST and check what the FC puts on the outputs.

The verdict separates the FC side from the ESC side: if the tested output carries the test PWM and the motor still does
not turn, the problem is after the FC (ESC power, signal wire, ESC protocol).
"""
import time

from pymavlink import mavutil

# AP_MotorsTailsitter test order: 1 right throttle, 2 right tilt, 3 left throttle, 4 left tilt
SEQ = {"right": 1, "left": 3, "both": 5}       # 5: both throttles at once (patch 0004)
FUNCTION = {"right": 74, "left": 73}       # SERVOn_FUNCTION ThrottleRight / ThrottleLeft
TOLERANCE = 15                             # us, SERVO_OUTPUT_RAW against the computed test PWM
MAX_OUTPUT = 8                             # SERVO_OUTPUT_RAW servo1..servo8
BATTERY_MIN_MV = 6000                      # below this the pack is not connected (3S is 9.9-12.6 V)


def output_of(params, function):
    """First output (1-based) carrying the servo function, or None."""
    for n in range(1, MAX_OUTPUT + 1):
        if int(params.get("SERVO%d_FUNCTION" % n, 0)) == function:
            return n
    return None


def test_pwm(percent, pwm_min, pwm_max):
    """PWM the QuadPlane motor test outputs for a throttle percentage (ArduPlane/motor_test.cpp)."""
    return int(pwm_min + (pwm_max - pwm_min) * percent * 0.01)


def capped(pwm, servo_min, servo_max):
    """PWM that reaches a motor output: patch 0007 never lets it above the output's SERVOn_MAX."""
    if servo_min is not None and servo_max is not None and servo_max > servo_min and pwm > servo_max:
        return int(servo_max)
    return pwm


def verdict(tested, other, expected, pwm_min, servo_min):
    """(ok, text) from the highest PWM seen on the tested and on the other motor output during the test."""
    if tested is None:
        return False, "no SERVO_OUTPUT_RAW during the test"
    if abs(tested - expected) <= TOLERANCE and (other is None or abs(other - pwm_min) <= TOLERANCE):
        return True, ("FC side OK: the tested output carries the test PWM, the other motor is at its minimum. "
                      "If this motor did not turn, look after the FC: ESC power (battery), signal wire and its pad, "
                      "ESC protocol (DShot300)")
    if other is not None and abs(tested - servo_min) <= TOLERANCE and abs(other - servo_min) <= TOLERANCE:
        return False, ("both motor outputs sit at SERVOn_MIN (%d): firmware without patch 0004, the stock ArduPlane "
                       "motor test does not work on a tailsitter. Flash the patched firmware or test armed in QHOVER"
                       % servo_min)
    return False, "unexpected outputs: tested %s, other %s, expected %d / %d" % (tested, other, expected, pwm_min)


def battery_sample(v):
    """(volts, amps or None) from the latest SYS_STATUS, or None."""
    status = v.latest.get("SYS_STATUS")
    if status is None or status.voltage_battery < 0:
        return None
    amps = status.current_battery / 100.0 if status.current_battery >= 0 else None
    return status.voltage_battery / 1000.0, amps


def battery_summary(rest, samples):
    """Lines on the pack sag during the test: rest (V, A) before it, samples [(V, A)] while it ran."""
    if rest is None or not samples:
        return []
    v_min = min(s[0] for s in samples)
    amps = [s[1] for s in samples if s[1] is not None]
    line = "battery: %.2f V at rest, %.2f V minimum under load" % (rest[0], v_min)
    if amps:
        i_max = max(amps)
        line += ", %.1f A maximum" % i_max
        rest_a = rest[1] or 0.0
        if i_max - rest_a > 2.0 and rest[0] > v_min:
            line += ", sag %.2f V: pack and wiring about %.0f mOhm" % (
                rest[0] - v_min, 1000.0 * (rest[0] - v_min) / (i_max - rest_a))
    return [line]


def _watch(v, seconds, outputs):
    """Peak PWM per output and battery samples while the test runs."""
    peak = {n: 0 for n in outputs}
    samples = []
    end = time.time() + seconds
    while time.time() < end:
        msg = v.wait_for("SERVO_OUTPUT_RAW", 1.0)
        if msg is not None:
            for n in outputs:
                peak[n] = max(peak[n], getattr(msg, "servo%d_raw" % n))
        sample = battery_sample(v)
        if sample is not None and time.time() < end:
            samples.append(sample)
    return peak, samples


def run(v, motor, percent, seconds):
    """Returns (ok, lines)."""
    names = ["SERVO%d_FUNCTION" % n for n in range(1, MAX_OUTPUT + 1)] + ["Q_M_PWM_MIN", "Q_M_PWM_MAX", "Q_ENABLE"]
    params = {name: v.get_param(name) for name in names}
    missing = sorted(name for name, value in params.items() if value is None and not name.startswith("SERVO"))
    if missing:
        return False, ["no answer for %s: link problem, try again" % ", ".join(missing)]
    if not params["Q_ENABLE"]:
        return False, ["Q_ENABLE is 0: the vehicle does not have the tailsitter parameters (fresh firmware or reset "
                       "parameters?). Run params diff / params push (docs/bring-up.md), then try again"]
    if motor == "both":
        return _run_both(v, params, percent, seconds)
    out = output_of(params, FUNCTION[motor])
    other_motor = "left" if motor == "right" else "right"
    other = output_of(params, FUNCTION[other_motor])
    if out is None:
        return False, ["no output has function %d (%s throttle)" % (FUNCTION[motor], motor)]
    pwm_min, pwm_max = int(params["Q_M_PWM_MIN"] or 1000), int(params["Q_M_PWM_MAX"] or 2000)
    servo_min = int(v.get_param("SERVO%d_MIN" % out) or 1100)
    expected = capped(test_pwm(percent, pwm_min, pwm_max), servo_min, v.get_param("SERVO%d_MAX" % out))

    v.pump(1.0)
    if v.armed:
        return False, ["vehicle is armed: the motor test only starts disarmed"]
    warnings = []
    status = v.latest.get("SYS_STATUS")
    if status is not None and 0 <= status.voltage_battery < BATTERY_MIN_MV:
        warnings.append("WARNING: battery %.2f V, is it connected? On USB alone the ESCs have no power and the motors "
                        "cannot turn, whatever the outputs show" % (status.voltage_battery / 1000.0))
    rest = battery_sample(v)
    v.statustext.clear()
    result = v.command(mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, SEQ[motor],
                       mavutil.mavlink.MOTOR_TEST_THROTTLE_PERCENT, percent, seconds, 0, 0)
    if result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        return False, ["motor test refused (result %s) %s" % (result, " / ".join(v.statustext[-3:]))]

    peak, samples = _watch(v, seconds, [n for n in (out, other) if n is not None])
    peak = {n: p or None for n, p in peak.items()}
    v.pump(1.0)
    ok, text = verdict(peak.get(out), peak.get(other) if other else None, expected, pwm_min, servo_min)
    lines = ["%s motor = output %d: peak %s us (test PWM %d)" % (motor, out, peak.get(out), expected)]
    if other is not None:
        lines.append("%s motor = output %d: peak %s us (minimum %d)" % (other_motor, other, peak.get(other), pwm_min))
    lines += ["texts: %s" % " / ".join(v.statustext[-4:])] if v.statustext else []
    lines.append(text)
    return ok, warnings + lines + battery_summary(rest, samples)


def _run_both(v, params, percent, seconds):
    """Both motors at once (motor 5 of the patched tailsitter motor test)."""
    outs = {m: output_of(params, FUNCTION[m]) for m in ("left", "right")}
    if None in outs.values():
        return False, ["left and right throttle outputs (functions 73/74) not both assigned"]
    pwm_min, pwm_max = int(params["Q_M_PWM_MIN"] or 1000), int(params["Q_M_PWM_MAX"] or 2000)
    expected = {m: capped(test_pwm(percent, pwm_min, pwm_max), v.get_param("SERVO%d_MIN" % n),
                          v.get_param("SERVO%d_MAX" % n)) for m, n in outs.items()}
    v.pump(1.0)
    if v.armed:
        return False, ["vehicle is armed: the motor test only starts disarmed"]
    warnings = []
    status = v.latest.get("SYS_STATUS")
    if status is not None and 0 <= status.voltage_battery < BATTERY_MIN_MV:
        warnings.append("WARNING: battery %.2f V, is it connected?" % (status.voltage_battery / 1000.0))
    rest = battery_sample(v)
    v.statustext.clear()
    result = v.command(mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST, SEQ["both"],
                       mavutil.mavlink.MOTOR_TEST_THROTTLE_PERCENT, percent, seconds, 0, 0)
    if result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        return False, warnings + ["motor test refused (result %s) %s" % (result, " / ".join(v.statustext[-3:]))]
    by_output, samples = _watch(v, seconds, list(outs.values()))
    peak = {m: by_output[n] for m, n in outs.items()}
    v.pump(1.0)
    lines = ["%s motor = output %d: peak %d us (test PWM %d)" % (m, outs[m], peak[m], expected[m])
             for m in ("left", "right")]
    ok = all(abs(peak[m] - expected[m]) <= TOLERANCE for m in outs)
    if ok:
        lines.append("FC side OK: both outputs carry the test PWM")
    elif all(p <= pwm_min + TOLERANCE for p in peak.values()):
        lines.append("both outputs stayed at the minimum: firmware without motor 5 in patch 0004 (flash the current "
                     "build), or the test was refused")
    else:
        lines.append("unexpected outputs")
    return ok, warnings + lines + battery_summary(rest, samples)
