"""Guided bench test (PROPS OFF) following docs/bring-up.md, verified from live MAVLink data.

Each step tells the pilot what to do, then reads RC_CHANNELS / SERVO_OUTPUT_RAW / ATTITUDE / HEARTBEAT
to check the result. Physical directions (which way the tail really moves) still need the pilot's eyes;
the tool checks the rest: the AHRS sees a hand tilt the right way round (board orientation) and FBWA
counters a nose-down tilt with the same pitch servo direction as the stick commands nose up.
The yaw servo's tilt response is only reported: with RUDDER_ONLY the rudder output also carries turn
coordination (g*tan(roll)/V at the minimum airspeed), which dominates on the bench.

On the tailsitter (Q_TAILSIT_ENABLE) the tail is checked in FBWA lying horizontal as in flight, arming happens in
QHOVER standing on the tail, and the thrust step checks the hover heading control: yaw stick right speeds up the
right motor (Q_TAILSIT_DTYAW, custom firmware patch 0003).
"""
import math
import time
from collections import namedtuple

from pymavlink import mavutil

from . import params as P

Result = namedtuple("Result", "status step detail")
PASS, FAIL, SKIP = "PASS", "FAIL", "SKIP"
STICK_US = 250        # a stick counts as moved beyond this many microseconds from centre
SERVO_US = 40         # a servo / throttle output counts as moved beyond this
SETTLE_S = 1.5
TRIM_US = 40          # a centred stick may read this far from RCn_TRIM


class ConsoleUI:
    def say(self, text):
        print(text)

    def action(self, key, text):
        input("  -> %s, then press Enter " % text)

    def confirm(self, key, question):
        return input("  ? %s [y/N] " % question).strip().lower() == "y"


class Context:
    def __init__(self, vehicle, ui, params):
        self.v, self.ui, self.p = vehicle, ui, params
        rudder_only = params.get("RUDDER_ONLY", 0) >= 1
        self.roll_ch = int(params.get("RCMAP_YAW" if rudder_only else "RCMAP_ROLL", 4 if rudder_only else 1))
        self.pitch_ch = int(params.get("RCMAP_PITCH", 2))
        self.thr_ch = int(params.get("RCMAP_THROTTLE", 3))
        self.yaw_ch = int(params.get("RCMAP_YAW", 4))
        self.mode_ch = int(params.get("FLTMODE_CH", 6))
        self.tailsitter = params.get("Q_ENABLE", 0) >= 1 and params.get("Q_TAILSIT_ENABLE", 0) >= 1
        self.low_mode = _mode_for_position(params, 1)
        self.arm_ch = next((ch for ch in range(1, 17) if int(params.get("RC%d_OPTION" % ch, 0)) == 153), None)
        self.profile = P.detect_profile(params)
        self.left_motors, self.right_motors = P.motor_outputs(params)
        self.signs = {}

    def rc(self, ch):
        msg = self.v.latest.get("RC_CHANNELS")
        return getattr(msg, "chan%d_raw" % ch) if msg else None

    def servo(self, ch):
        msg = self.v.latest.get("SERVO_OUTPUT_RAW")
        return getattr(msg, "servo%d_raw" % ch) if msg else None

    def thrust_split(self):
        """Mean left motor output minus mean right motor output, in us."""
        left = [self.servo(n) for n in self.left_motors]
        right = [self.servo(n) for n in self.right_motors]
        return sum(left) / len(left) - sum(right) / len(right)

    def do(self, key, text):
        self.ui.action(key, text)
        self.v.pump(SETTLE_S)


def _hold_tilt(c, key, text, axis, timeout=4.0):
    """Ask for a hand tilt, then wait until the AHRS angle on that axis stops changing. Returns degrees."""
    c.ui.action(key, text)
    last, stable_since, end = None, None, time.time() + timeout
    while time.time() < end:
        c.v.pump(0.25)
        att = c.v.latest.get("ATTITUDE")
        if att is None:
            continue
        angle = math.degrees(getattr(att, axis))
        if last is not None and abs(angle - last) < 0.5:
            stable_since = stable_since or time.time()
            if time.time() - stable_since >= 0.75:
                break
        else:
            stable_since = None
        last = angle
    c.v.pump(0.5)       # let the servo outputs follow
    att = c.v.latest.get("ATTITUDE")
    return math.degrees(getattr(att, axis)) if att else 0.0


def _sign(x):
    return (x > 0) - (x < 0)


def _mode_for_position(params, pos):
    return mavutil.mode_mapping_apm.get(int(params.get("FLTMODE%d" % pos, -1)), "?")


def step_link(c):
    c.v.pump(1.0)
    if c.v.armed:
        return Result(FAIL, "link", "vehicle is armed")
    if c.profile is None:
        return Result(FAIL, "link", "SERIAL1_PROTOCOL matches no profile")
    return Result(PASS, "link", "disarmed, %s profile" % c.profile)


def step_rc(c):
    msg = c.v.latest.get("RC_CHANNELS")
    if msg is None or msg.chancount < 6:
        return Result(FAIL, "rc", "no RC input" if msg is None else "%d channels" % msg.chancount)
    return Result(PASS, "rc", "%d channels" % msg.chancount)


def step_sticks(c):
    c.do("centre", "centre the sticks, throttle DOWN, arm switch DOWN, mode switch LOW")
    base = {ch: c.rc(ch) for ch in range(1, 9)}
    problems = []
    # a centred stick must read as the channel trim, else the surface sits deflected with the stick centred
    # (e.g. RC2_TRIM left at the stick minimum by a radio calibration that took CH2 for the throttle)
    for name, ch in (("roll", c.roll_ch), ("pitch", c.pitch_ch), ("yaw", c.yaw_ch)):
        trim = c.p.get("RC%d_TRIM" % ch)
        if trim is not None and base[ch] is not None and abs(base[ch] - trim) > TRIM_US:
            problems.append("%s stick centred reads %d us on CH%d but RC%d_TRIM is %d: params set RC%d_TRIM %d"
                            % (name, base[ch], ch, ch, trim, ch, base[ch]))
    for key, text, ch, other in (("roll_right", "hold the ROLL stick fully RIGHT", c.roll_ch, 1 if c.roll_ch != 1 else None),
                                 ("pitch_back", "hold the PITCH stick fully BACK (pulled)", c.pitch_ch, None)):
        c.do(key, text)
        moved = c.rc(ch) - base[ch]
        if abs(moved) < STICK_US:
            problems.append("%s: CH%d did not move (%+d us)" % (key, ch, moved))
        else:
            # ArduPlane reads input above trim as roll right / nose up unless RCn_REVERSED is set
            expected = -1 if c.p.get("RC%d_REVERSED" % ch, 0) >= 1 else 1
            if _sign(moved) != expected:
                problems.append("%s reads backwards on CH%d: reverse the channel in the transmitter (or RC%d_REVERSED)"
                                % (key, ch, ch))
        if other and abs(c.rc(other) - base[other]) > STICK_US:
            problems.append("%s: CH%d moved too; with RUDDER_ONLY the roll stick must go to CH%d only" % (key, other, ch))
        c.signs[key] = _sign(moved)
    c.do("throttle_up", "throttle stick fully UP")
    if c.rc(c.thr_ch) < 1800:
        problems.append("throttle up: CH%d only %d us" % (c.thr_ch, c.rc(c.thr_ch)))
    c.do("centre", "throttle DOWN again and centre the sticks")
    if c.rc(c.thr_ch) > 1150:
        problems.append("throttle down: CH%d still %d us" % (c.thr_ch, c.rc(c.thr_ch)))
    return Result(FAIL if problems else PASS, "sticks",
                  "; ".join(problems) or "roll on CH%d, pitch on CH%d, throttle on CH%d" % (c.roll_ch, c.pitch_ch, c.thr_ch))


def step_mode_switch(c):
    problems, seen = [], []
    for key, label, pos in (("mode_low", "LOW", 1), ("mode_mid", "MIDDLE", 4), ("mode_high", "HIGH", 6), ("mode_low", "LOW", 1)):
        c.do(key, "mode switch (CH%d) %s" % (c.mode_ch, label))
        want = _mode_for_position(c.p, pos)
        # a quadplane switched to RTL while in VTOL near home (on the bench) goes straight to QRTL
        accept = {want, "QRTL"} if c.tailsitter and want == "RTL" else {want}
        ok = (c.v.wait_for("HEARTBEAT", 3, lambda m: mavutil.mode_string_v10(m) in accept) is not None
              or c.v.mode in accept)
        seen.append("%s=%s" % (label, c.v.mode))
        if not ok:
            problems.append("%s: expected %s, got %s" % (label, want, c.v.mode))
    return Result(FAIL if problems else PASS, "mode switch", "; ".join(problems) or ", ".join(seen[:3]))


def step_surfaces(c):
    level = "hold the airframe LEVEL" + (", lying horizontal as in flight" if c.tailsitter else "")
    c.do("level", level)
    c.do("mode_mid", "mode switch MIDDLE (FBWA), sticks centred")
    if c.v.mode != "FBWA":
        return Result(FAIL, "tail surfaces", "not in FBWA (mode %s)" % c.v.mode)
    pitch_ch, yaw_ch = 5, 6
    base_p, base_y = c.servo(pitch_ch), c.servo(yaw_ch)
    problems = []

    c.do("pitch_back", "hold the PITCH stick fully BACK")
    d_pitch = c.servo(pitch_ch) - base_p
    c.do("centre", "centre the sticks")
    c.do("roll_right", "hold the ROLL stick fully RIGHT")
    d_yaw = c.servo(yaw_ch) - base_y
    c.do("centre", "centre the sticks")
    for name, d in (("pitch servo (S5) on pitch stick", d_pitch), ("yaw servo (S6) on roll stick", d_yaw)):
        if abs(d) < SERVO_US:
            problems.append("%s did not move (%+d us)" % (name, d))
    if not c.ui.confirm("tail_pitch_dir", "with the pitch stick BACK, did the tail move to raise the NOSE?"):
        problems.append("tail pitch direction wrong: flip SERVO5_REVERSED")
    if not c.ui.confirm("tail_yaw_dir", "with the roll stick RIGHT, did the tail move to turn the nose RIGHT?"):
        problems.append("tail yaw direction wrong: flip SERVO6_REVERSED")

    att_pitch = _hold_tilt(c, "tilt_nose_down", "hold the airframe about 20 deg NOSE DOWN", "pitch")
    t_pitch = c.servo(pitch_ch) - base_p
    att_roll = _hold_tilt(c, "tilt_left_down", "hold the airframe about 20 deg LEFT WING DOWN", "roll")
    t_yaw = c.servo(yaw_ch) - base_y
    _hold_tilt(c, "level", level + " again", "roll")
    if att_pitch > -10:
        problems.append("AHRS shows pitch %+.0f deg for a nose-down tilt: check AHRS_ORIENTATION and the board arrow" % att_pitch)
    if att_roll > -10:
        problems.append("AHRS shows roll %+.0f deg for a left-wing-down tilt: check AHRS_ORIENTATION and the board arrow" % att_roll)
    if _sign(t_pitch) != _sign(d_pitch) or abs(t_pitch) < SERVO_US:
        problems.append("FBWA does not raise the nose when tilted nose down (S5 %+d us vs stick %+d us)" % (t_pitch, d_pitch))
    return Result(FAIL if problems else PASS, "tail surfaces",
                  "; ".join(problems) or "AHRS pitch %+.0f / roll %+.0f deg; S5 stick %+d us, tilt %+d us; S6 stick %+d us, tilt %+d us (info)"
                  % (att_pitch, att_roll, d_pitch, t_pitch, d_yaw, t_yaw))


def _wait_prearm(c, timeout=30.0):
    """Handling the airframe on the bench can upset the EKF for a while; wait for pre-arm checks to pass."""
    end = time.time() + timeout
    while time.time() < end:
        status = c.v.latest.get("SYS_STATUS")
        if status is not None and status.onboard_control_sensors_health & mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK:
            return True
        c.v.pump(0.5)
    return False


def _props_off(c, key):
    return c.ui.confirm(key, "PROPELLERS REMOVED from all motors?")


def step_arm_switch(c):
    if c.arm_ch is None:
        return Result(SKIP, "arm switch", "no RCx_OPTION=153 arm switch configured")
    if not _props_off(c, "props_off_arm"):
        return Result(SKIP, "arm switch", "propellers not confirmed removed")
    c.v.statustext.clear()
    if c.tailsitter:
        c.do("stand", "stand the airframe on its TAIL as for take-off and keep it still")
    c.do("mode_low", "mode switch LOW (%s), throttle DOWN" % c.low_mode)
    c.ui.say("   waiting for the pre-arm checks (keep the airframe still)...")
    if not _wait_prearm(c):
        prearm = sorted({t for t in c.v.statustext if "PreArm" in t})
        return Result(FAIL, "arm switch", "pre-arm checks never passed: %s" % ("; ".join(prearm) or "no reason received"))
    c.do("arm_up", "flip the ARM switch (CH%d) UP" % c.arm_ch)
    armed = c.v.wait_for("HEARTBEAT", 3, lambda m: m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) is not None or c.v.armed
    c.do("arm_down", "flip the ARM switch DOWN")
    disarmed = c.v.wait_for("HEARTBEAT", 3, lambda m: not m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) is not None
    if not armed:
        prearm = sorted({t for t in c.v.statustext if "Arm" in t})
        return Result(FAIL, "arm switch", "did not arm: %s" % ("; ".join(prearm) or "no reason received"))
    if not disarmed:
        return Result(FAIL, "arm switch", "did not disarm with the switch down")
    return Result(PASS, "arm switch", "arms and disarms on CH%d" % c.arm_ch)


def step_diff_thrust(c):
    if not c.left_motors or not c.right_motors:
        return Result(FAIL, "differential thrust", "no ThrottleLeft (73) and ThrottleRight (74) outputs in SERVOn_FUNCTION")
    if c.arm_ch is None or not _props_off(c, "props_off_thrust"):
        return Result(SKIP, "differential thrust", "needs the arm switch and removed propellers")
    if c.tailsitter:
        return _hover_yaw_thrust(c)
    c.do("mode_low", "mode switch LOW (MANUAL)")
    _wait_prearm(c)
    c.do("arm_up", "flip the ARM switch UP")
    if not c.v.armed:
        return Result(FAIL, "differential thrust", "could not arm")
    c.do("throttle_half", "throttle stick to about HALF")
    centre_split = c.thrust_split()
    c.do("roll_right", "hold the ROLL stick fully RIGHT")
    right_split = c.thrust_split()
    c.do("throttle_down", "centre the roll stick, throttle DOWN")
    c.do("arm_down", "flip the ARM switch DOWN")
    gained = right_split - centre_split
    if gained < SERVO_US / 2:
        return Result(FAIL, "differential thrust",
                      "roll right did not speed up the left motor (split %+.0f us): swap 73/74 or check RUDD_DT_GAIN" % gained)
    return Result(PASS, "differential thrust", "roll right: left motor %+.0f us faster than right" % gained)


def _hover_yaw_thrust(c):
    """Tailsitter: in QHOVER the yaw stick turns the airframe about the thrust axis through the thrust split."""
    step = "hover yaw thrust"
    dtyaw = c.p.get("Q_TAILSIT_DTYAW")
    if not dtyaw:
        return Result(FAIL, step, "Q_TAILSIT_DTYAW is %s: the hover heading is not controlled (needs the custom "
                                  "firmware, patch 0003, and params/tailsitter.param)" % dtyaw)
    c.do("stand", "stand the airframe on its TAIL and keep it still")
    c.do("mode_low", "mode switch LOW (%s), throttle DOWN" % c.low_mode)
    _wait_prearm(c)
    c.do("arm_up", "flip the ARM switch UP")
    if not c.v.armed:
        return Result(FAIL, step, "could not arm")
    c.do("throttle_half", "throttle stick to about HALF (the motors speed up)")
    centre_split = c.thrust_split()
    c.do("yaw_right", "hold the YAW stick (CH%d) fully RIGHT" % c.yaw_ch)
    right_split = c.thrust_split()
    c.do("throttle_down", "centre the yaw stick, throttle DOWN")
    c.do("arm_down", "flip the ARM switch DOWN")
    right_faster = centre_split - right_split      # split = left minus right
    expected = _sign(dtyaw)                        # +1: yaw right speeds up the right motor
    if abs(right_faster) < SERVO_US / 2 or _sign(right_faster) != expected:
        return Result(FAIL, step, "yaw right moved the right motor %+.0f us against the left, expected %s: check the "
                                  "propeller directions (docs/wiring.md) and the sign of Q_TAILSIT_DTYAW"
                      % (right_faster, "faster" if expected > 0 else "slower"))
    return Result(PASS, step, "yaw right: right motor %+.0f us against the left" % right_faster)


def step_failsafe(c):
    if c.profile != "pilot":
        return Result(SKIP, "rc failsafe", "laptop profile: follow the link-loss tests in docs/control-modes.md")
    c.v.statustext.clear()
    c.do("tx_off", "switch the TRANSMITTER OFF")
    lost = c.v.wait_for("STATUSTEXT", 6, lambda m: "failsafe" in m.text.lower()) is not None
    c.do("tx_on", "switch the transmitter ON again and centre the sticks, throttle DOWN")
    back = c.v.wait_for("RC_CHANNELS", 6, lambda m: m.chancount >= 6) is not None
    if not lost:
        return Result(FAIL, "rc failsafe", "no failsafe reported within 6 s of switching the transmitter off")
    if not back:
        return Result(FAIL, "rc failsafe", "RC did not come back")
    return Result(PASS, "rc failsafe", "failsafe on transmitter off, RC back after")


STEPS = [("link", step_link), ("rc", step_rc), ("sticks", step_sticks), ("modes", step_mode_switch),
         ("surfaces", step_surfaces), ("arm", step_arm_switch), ("thrust", step_diff_thrust), ("failsafe", step_failsafe)]


def run(vehicle, params, ui=None, only=None):
    c = Context(vehicle, ui or ConsoleUI(), params)
    results = []
    for name, fn in STEPS:
        if only and name not in only:
            continue
        c.ui.say("== %s" % name)
        try:
            r = fn(c)
        except (TypeError, AttributeError) as e:     # missing telemetry (None arithmetic)
            r = Result(FAIL, name, "telemetry missing: %s" % e)
        c.ui.say("   [%s] %s" % (r.status, r.detail))
        results.append(r)
        if name == "link" and r.status == FAIL:
            break
    return results
