"""End-to-end tests: ArduPlane 4.7.1 SITL + the Ensavid physics backend + the ground tool.

Slow (about 2 minutes each). Run with:  pytest -m sitl
Needs a SITL binary: sim/get_sitl.sh (prebuilt) or firmware/build.sh sitl.
"""
import json
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time

import pytest
from pymavlink import mavutil

from ensavid import ROOT
from ensavid.gcs import preflight as PF
from ensavid.gcs.cli import collect_snapshot
from ensavid.gcs.link import Vehicle
from ensavid.sim import sitl_binary

pytestmark = [pytest.mark.sitl,
              pytest.mark.skipif(sitl_binary() is None, reason="no SITL binary: sim/get_sitl.sh or firmware/build.sh sitl")]


@pytest.fixture
def sitl(request):
    profile = request.param
    env = dict(os.environ)
    if profile.endswith("-vtol"):                    # the tailsitter: params/tailsitter.param, standing on the tail
        profile, env["VTOL"] = profile[:-len("-vtol")], "1"
    if profile.endswith("-plane") or profile.endswith("-planeaero"):    # A2212 motors, plane-only bench layer(s)
        aero = profile.endswith("-planeaero")
        profile, env["VTOL"] = profile.rsplit("-", 1)[0], "1"
        bench = os.path.join(ROOT, "params", "bench")
        env["SIM_DEFAULTS"] = os.path.join(bench, "plane-only.param") + (
            "," + os.path.join(bench, "plane-only-aero.param") if aero else "")
        env["SIM_AIR"] = "--airframe " + a2212_airframe(1.45 if aero else 1.25)
    log = open(os.path.join(ROOT, ".cache", "sitl-test-%s.log" % request.param), "w")
    proc = subprocess.Popen([os.path.join(ROOT, "sim", "run_sitl.sh"), profile], stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True, env=env)
    time.sleep(2)
    yield profile
    os.killpg(proc.pid, signal.SIGKILL)   # SITL ignores SIGTERM
    proc.wait()
    log.close()


def a2212_airframe(mass_kg):
    """sim/airframe.json with the A2212 on 8x4 at the weak end of what failed to hover (pianka 1.25 kg, aero 1.45)."""
    with open(os.path.join(ROOT, "sim", "airframe.json")) as f:
        af = json.load(f)
    af["mass_kg"] = mass_kg
    for m in af["motors"]:
        m["thrust_max_n"], m["current_max_a"] = 4.6, 15.0
    af["prop_pitch_speed_ms"] = 24.0
    path = os.path.join(ROOT, ".cache", "airframe-a2212-%.2fkg.json" % mass_kg)
    with open(path, "w") as f:
        json.dump(af, f)
    return path


def rc_backend(**channels):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(json.dumps(channels).encode(), ("127.0.0.1", 9003))


def wait_until(v, predicate, timeout):
    end = time.time() + timeout
    while time.time() < end:
        v.pump(0.5)
        if predicate():
            return True
    return False


def roll_deg(v):
    att = v.latest.get("ATTITUDE")
    return math.degrees(att.roll) if att else 0.0


def rel_alt(v):
    pos = v.latest.get("GLOBAL_POSITION_INT")
    return pos.relative_alt / 1000.0 if pos else 0.0


def ekf_ready(v):
    ekf = v.latest.get("EKF_STATUS_REPORT")
    sys_status = v.latest.get("SYS_STATUS")
    prearm = sys_status is not None and sys_status.onboard_control_sensors_health & PF.PREARM_BIT
    return ekf is not None and (ekf.flags & PF.EKF_REQUIRED) == PF.EKF_REQUIRED and bool(prearm)


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_pilot_profile_preflight_and_flight(sitl):
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
    msgs, texts = collect_snapshot(v, 3)
    checks = PF.run_checks(msgs, texts, v.fetch_params(), "sitl", sim=True)
    assert PF.worst(checks) != PF.FAIL, checks

    rc_backend(rc_5=2000)                                   # arm switch (RC5_OPTION=153)
    assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
    assert v.set_mode("TAKEOFF")
    assert wait_until(v, lambda: rel_alt(v) > 30, 40), "did not climb"

    rc_backend(rc_6=1500, rc_3=1700)                        # CH6 mid = FBWA
    assert wait_until(v, lambda: v.mode == "FBWA", 5)
    v.pump(5)
    rc_backend(rc_4=1850)                                   # roll stick is on CH4 (RUDDER_ONLY)
    assert wait_until(v, lambda: roll_deg(v) > 15, 10), "no right bank from the roll stick"
    rc_backend(rc_4=1500, rc_6=2000)                        # CH6 high = RTL
    assert wait_until(v, lambda: v.mode == "RTL", 5)
    v.close()

    # the log of this flight must be readable by the post-flight analysis
    from ensavid.gcs import flightlog as FL
    logs = os.path.join(ROOT, ".cache", "sitl-run", "pilot", "logs")
    newest = max((os.path.join(logs, f) for f in os.listdir(logs) if f.endswith(".BIN")), key=os.path.getmtime)
    report = FL.analyse(*FL.read(newest))
    assert report["sections"]["roll tracking"]["samples"] > 100
    assert report["sections"]["battery"]["max current A"] > 10
    assert any("mode RTL" in e for e in report["sections"]["events"].values())


@pytest.mark.parametrize("sitl", ["laptop"], indirect=True)
def test_laptop_profile_streams_and_link_loss(sitl):
    v = Vehicle("sitl-elrs", timeout=60)
    rc = [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500]
    sending = {"on": True, "stop": False}

    def elrs_receiver():
        # what the ELRS receiver sends in MAVLink mode: overrides from sysid 255, telemetry radio component
        while not sending["stop"]:
            if sending["on"]:
                v.mav.mav.srcComponent = mavutil.mavlink.MAV_COMP_ID_TELEMETRY_RADIO
                v.mav.mav.rc_channels_override_send(v.mav.target_system, 1, *rc, *([0] * 10))
                v.mav.mav.srcComponent = mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER
            time.sleep(0.05)

    t = threading.Thread(target=elrs_receiver, daemon=True)
    t.start()
    try:
        assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
        v.pump(5)
        for kind in ("ATTITUDE", "GLOBAL_POSITION_INT", "SYS_STATUS", "RC_CHANNELS"):
            assert kind in v.latest, "MAV2_* stream missing: %s" % kind

        rc[4] = 2000
        assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
        assert v.set_mode("TAKEOFF")
        assert wait_until(v, lambda: rel_alt(v) > 30, 40), "did not climb"

        rc[5] = 1500                                        # CH6 middle = FBWA
        assert wait_until(v, lambda: v.mode == "FBWA", 5)

        sending["on"] = False                               # short dropout, shorter than RC_OVERRIDE_TIME (9 s)
        v.pump(5)
        sending["on"] = True
        v.pump(2)
        assert v.mode == "FBWA", "a 5 s dropout changed the mode to %s" % v.mode
        assert not any("Failsafe" in s for s in v.statustext), v.statustext[-5:]

        sending["on"] = False                               # whole ELRS link lost
        t_lost = time.time()
        v.pump(7)
        assert v.mode == "FBWA", "mode changed %.0f s into the loss (expected to hold until ~9 s)" % (time.time() - t_lost)
        assert wait_until(v, lambda: v.mode == "RTL", 10), "no RTL after link loss: %s" % v.statustext[-5:]
        assert 8 < time.time() - t_lost < 15
        assert wait_until(v, lambda: any("GCS Failsafe" in s for s in v.statustext), 5), v.statustext[-5:]
        v.pump(5)
        assert v.mode == "RTL", "dropped out of RTL into %s" % v.mode
    finally:
        sending["stop"] = True
        v.close()


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_roll_dt_gain_patch_splits_throttle(sitl):
    """firmware/patches/0001: with RUDD_DT_GAIN=0 only ROLL_DT_GAIN can split left/right throttle."""
    v = Vehicle("sitl", timeout=60)
    assert v.get_param("ROLL_DT_GAIN") is not None, "SITL built without the project patches"
    assert v.set_param("RUDD_DT_GAIN", 0) and v.set_param("ROLL_DT_GAIN", 60)
    assert wait_until(v, lambda: ekf_ready(v), 90)
    rc_backend(rc_5=2000)
    assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
    assert v.set_mode("TAKEOFF")
    assert wait_until(v, lambda: rel_alt(v) > 30, 40)
    rc_backend(rc_6=1500, rc_3=1700)
    assert wait_until(v, lambda: v.mode == "FBWA", 5)
    v.pump(4)
    rc_backend(rc_4=1850)                                   # roll right

    def split():
        s = v.latest.get("SERVO_OUTPUT_RAW")
        return 0 if s is None else s.servo1_raw - s.servo2_raw          # left motor on 1, right on 2
    assert wait_until(v, lambda: split() > 20, 5), "left motor not faster than right on a right roll demand"
    v.close()


@pytest.mark.parametrize("sitl", ["laptop"], indirect=True)
def test_laptop_mission_auto_and_guided(sitl):
    """Laptop control: mission upload over the ELRS-like link, AUTO through the waypoints, then GUIDED goto."""
    from ensavid.gcs import mission as M

    v = Vehicle("sitl-elrs", timeout=60)
    rc = [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500]
    stop = threading.Event()

    def elrs_receiver():
        while not stop.is_set():
            v.mav.mav.srcComponent = mavutil.mavlink.MAV_COMP_ID_TELEMETRY_RADIO
            v.mav.mav.rc_channels_override_send(v.mav.target_system, 1, *rc, *([0] * 10))
            v.mav.mav.srcComponent = mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER
            time.sleep(0.05)

    threading.Thread(target=elrs_receiver, daemon=True).start()
    try:
        assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
        items = M.load_wpl(os.path.join(ROOT, "sim", "missions", "box.waypoints"))
        M.upload(v, items)
        assert M.same_mission(items, M.download(v))

        rc[4] = 2000                                        # arm switch on the Pocket
        assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
        assert v.set_mode("AUTO")
        reached = set()

        def track():
            msg = v.latest.get("MISSION_ITEM_REACHED")
            if msg is not None:
                reached.add(msg.seq)
            return {2, 3}.issubset(reached)
        assert wait_until(v, track, 120), "waypoints reached: %s" % sorted(reached)

        target = M.load_wpl(os.path.join(ROOT, "sim", "missions", "box.waypoints"))[2]
        assert v.goto(target.lat, target.lon, 80) == 0
        assert wait_until(v, lambda: v.mode == "GUIDED", 5)

        def near_target():
            pos = v.latest.get("GLOBAL_POSITION_INT")
            if pos is None:
                return False
            dn = (pos.lat / 1e7 - target.lat) * 111320
            de = (pos.lon / 1e7 - target.lon) * 111320 * math.cos(math.radians(target.lat))
            return math.hypot(dn, de) < 150
        assert wait_until(v, near_target, 90), "never got near the GUIDED target"
    finally:
        stop.set()
        v.close()


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_battery_failsafe_sag_compensated(sitl):
    """BATT_FS_VOLTSRC=1: no false 'battery low' in a full-throttle climb on a half pack, real depletion still caught."""
    v = Vehicle("sitl", timeout=60)
    assert v.get_param("BATT_FS_VOLTSRC") == 1
    rc_backend(soc=0.57)                                    # 11.44 V at rest, just above BATT_ARM_VOLT
    assert wait_until(v, lambda: ekf_ready(v), 90)
    rc_backend(rc_5=2000)
    assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
    assert v.set_mode("TAKEOFF")
    low = lambda: [t for t in v.statustext if "is low" in t]
    v.pump(30)                                              # full-throttle climb, voltage sags to ~10 V
    assert not low(), "false low-battery failsafe: %s" % low()
    rc_backend(rc_6=1500, rc_3=1500)
    v.pump(3)
    rc_backend(soc=0.12)                                    # pack really empty: 10.2 V at rest
    assert wait_until(v, lambda: bool(low()), 30), "depleted pack not reported"
    assert wait_until(v, lambda: v.mode == "RTL", 5)
    v.close()


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_auto_mission_in_wind_and_turbulence(sitl):
    """Box mission in AUTO with a 6 m/s crosswind and 1.5 m/s gusts: the narrow speed band has to hold the height."""
    from ensavid.gcs import mission as M
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
    M.upload(v, M.load_wpl(os.path.join(ROOT, "sim", "missions", "box.waypoints")))
    rc_backend(rc_5=2000)
    assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
    assert v.set_mode("AUTO")
    rc_backend(wind=[0, 6, 0], turbulence=1.5)              # air moving east, across the north runway
    reached, heights = set(), []

    def track():
        msg = v.latest.get("MISSION_ITEM_REACHED")
        if msg is not None:
            reached.add(msg.seq)
        pos = v.latest.get("GLOBAL_POSITION_INT")
        if 2 in reached and pos is not None:
            heights.append(pos.relative_alt / 1000.0)
        return {2, 3, 4}.issubset(reached)
    assert wait_until(v, track, 150), "waypoints reached: %s" % sorted(reached)
    assert min(heights) > 35, "lost height in the gusts: %.0f m above home" % min(heights)
    v.close()


class ScriptedPilot:
    """Plays the pilot for ensavid groundtest against the SITL backend."""
    ACTIONS = {
        "centre": dict(rc_1=1500, rc_2=1500, rc_4=1500, rc_3=1000),
        "roll_right": dict(rc_4=1900),
        "pitch_back": dict(rc_2=1900),          # ArduPlane: above trim = nose up
        "throttle_up": dict(rc_3=1950),
        "throttle_half": dict(rc_3=1500),
        "throttle_down": dict(rc_3=1000, rc_4=1500),
        "mode_low": dict(rc_6=1000), "mode_mid": dict(rc_6=1500), "mode_high": dict(rc_6=2000),
        "arm_up": dict(rc_5=2000), "arm_down": dict(rc_5=1000),
        "tilt_nose_down": dict(tilt=[0, -20]), "tilt_left_down": dict(tilt=[-20, 0]), "level": dict(tilt=None),
        "tx_off": dict(rc_off=True), "tx_on": dict(rc_off=False, rc_3=1000),
    }

    def __init__(self):
        self.log = []

    def say(self, text):
        self.log.append(text)

    def action(self, key, text):
        rc_backend(**self.ACTIONS[key])

    def confirm(self, key, question):
        return True


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_groundtest_passes_on_correct_setup(sitl):
    from ensavid.gcs import groundtest as GT
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: ekf_ready(v), 90)
    pilot = ScriptedPilot()
    results = GT.run(v, v.fetch_params(), ui=pilot)
    failed = [r for r in results if r.status != GT.PASS]
    assert not failed, "\n".join(pilot.log)
    v.close()


class ScriptedTailsitterPilot(ScriptedPilot):
    """The same for the tailsitter: AETR sticks, held level for the tail check and standing for the hover steps."""
    ACTIONS = dict(ScriptedPilot.ACTIONS,
                   roll_right=dict(rc_1=1900), yaw_right=dict(rc_4=1900),
                   level=dict(tilt=[0, 0]), stand=dict(tilt=[0, 90]))


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_sdcard_write_test(sitl):
    """ensavid sdcard on SITL (file logger in .cache/sitl-run/pilot/logs): healthy, a test log written, LOG_DISARMED back."""
    from ensavid.gcs import sdcard as SD
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: v.latest.get("SYS_STATUS") is not None, 30)
    v.pump(5)
    ok, lines = SD.run(v, say=lambda *_: None)
    assert ok, lines
    assert any("write test OK" in line for line in lines), lines
    assert v.get_param("LOG_DISARMED") == 0
    v.close()


@pytest.mark.parametrize("sitl, throw, launch_stick, stall, max_pitch, min_climb", [
    ("pilot-plane", [12, 10, 2.0], 1500, 12.2, 15, 25),    # pianka 1.25 kg, PTCH_LIM_MAX_DEG 12
    pytest.param("pilot-planeaero", [14, 5, 2.0], 1750, 13.1, 11, 10,   # aero 1.45 kg, 8 deg, half back = 4 deg
                 marks=pytest.mark.xfail(strict=True, reason="A2212 too weak for the aero: climbs, then the RTL turn "
                                         "at full throttle spirals in (docs/bring-up.md)")),
], indirect=["sitl"])
def test_plane_only_hand_launch_climb_and_rtl(sitl, throw, launch_stick, stall, max_pitch, min_climb):
    """params/bench/plane-only.param (+ plane-only-aero) with the A2212: arm in FBWA, throw, climb on full back stick
    above the stall, RTL as a plane, never a VTOL mode."""
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
    assert v.mode == "MANUAL", v.mode                       # switch low: no autopilot
    rc_backend(rc_6=1500)                                   # switch mid: FBWA for the launch
    assert wait_until(v, lambda: v.mode == "FBWA", 5), v.mode
    rc_backend(tilt=[0, 0])                                 # picked up and held level for the throw
    # after the 90 deg turn from standing the DCM backup AHRS needs a while to agree with the EKF ("DCM Roll/Pitch
    # inconsistent"); toggle the arm switch until it arms (on the field: power up and arm lying level)
    for _ in range(8):
        rc_backend(rc_5=1000)
        v.pump(1)
        rc_backend(rc_5=2000)                               # arm switch
        if wait_until(v, lambda: v.armed, 5):
            break
    assert v.armed, v.statustext[-5:]
    rc_backend(rc_3=2000)                                   # full throttle in the hand
    v.pump(1.5)
    rc_backend(throw=throw, rc_2=launch_stick)              # [speed m/s, nose up deg, height m]
    modes, speeds, pitches = set(), [], []
    end, early = time.time() + 6, []                        # let it accelerate with the stick neutral
    while time.time() < end:
        v.pump(0.2)
        modes.add(v.mode)
        hud = v.latest.get("VFR_HUD")
        early.append((round(rel_alt(v), 1), round(hud.airspeed, 1) if hud else None, round(roll_deg(v)),
                      round(math.degrees(v.latest["ATTITUDE"].pitch)) if "ATTITUDE" in v.latest else None))
    print("after the throw (alt, airspeed, roll, pitch):", early)
    rc_backend(rc_2=2000)                                   # full back stick: PTCH_LIM_MAX_DEG
    start_alt = rel_alt(v)
    end = time.time() + 20
    while time.time() < end:
        v.pump(0.2)
        modes.add(v.mode)
        hud, att = v.latest.get("VFR_HUD"), v.latest.get("ATTITUDE")
        if hud and att:
            speeds.append(hud.airspeed)
            pitches.append(math.degrees(att.pitch))
    climbed = rel_alt(v) - start_alt
    print("climbed %.1f m, airspeed %.1f..%.1f, pitch %.1f..%.1f" % (climbed, min(speeds), max(speeds),
                                                                    min(pitches), max(pitches)))
    assert modes == {"FBWA"}, modes
    assert climbed > min_climb, "climbed only %.1f m in 20 s" % climbed
    low = min(speeds[len(speeds) // 2:])
    assert low > 1.1 * stall, "airspeed fell to %.1f m/s (stall %.1f)" % (low, stall)
    assert max(pitches[len(pitches) // 2:]) < max_pitch, max(pitches)

    rc_backend(rc_2=1500, rc_6=2000)                        # switch high: RTL as a plane
    assert wait_until(v, lambda: v.mode == "RTL", 5), v.mode
    track = []
    for _ in range(40):
        v.pump(1)
        hud = v.latest.get("VFR_HUD")
        track.append((round(rel_alt(v)), round(hud.airspeed, 1) if hud else None, hud.throttle if hud else None,
                      round(roll_deg(v))))
    print("RTL (alt, airspeed, throttle, roll):", track)
    assert v.mode == "RTL" and min(a for a, *_ in track) > 10, track
    assert not any("Assist" in t or "QRTL" in t or "QLAND" in t for t in v.statustext), v.statustext[-8:]
    v.close()


@pytest.mark.parametrize("sitl", ["pilot-vtol"], indirect=True)
def test_groundtest_passes_on_tailsitter(sitl):
    from ensavid.gcs import groundtest as GT
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: ekf_ready(v), 90)
    pilot = ScriptedTailsitterPilot()
    results = GT.run(v, v.fetch_params(), ui=pilot)
    failed = [r for r in results if r.status != GT.PASS]
    assert not failed, "\n".join(pilot.log)
    v.close()


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_groundtest_catches_reversed_pitch_stick(sitl):
    from ensavid.gcs import groundtest as GT
    v = Vehicle("sitl", timeout=60)
    assert wait_until(v, lambda: ekf_ready(v), 90)
    pilot = ScriptedPilot()
    pilot.ACTIONS = dict(ScriptedPilot.ACTIONS, pitch_back=dict(rc_2=1100))   # transmitter channel reversed
    results = {r.step: r for r in GT.run(v, v.fetch_params(), ui=pilot, only={"link", "sticks"})}
    assert results["sticks"].status == GT.FAIL and "reads backwards" in results["sticks"].detail
    v.close()


def fake_joystick(path):
    """A FIFO standing in for the Pocket as /dev/input/js0 (EdgeTX Classic: CH1..CH8 = axes 0..7)."""
    from ensavid.sim import joystick as J
    os.mkfifo(path)
    fd = os.open(path, os.O_RDWR)

    def move(**channels):                                   # move(ch5=2000, ...)
        data = b""
        for name, pwm in channels.items():
            data += J.EVENT.pack(0, int(round((pwm - 1500) * 32767 / 500)), J.JS_EVENT_AXIS, int(name[2:]) - 1)
        os.write(fd, data)
    move(ch1=1500, ch2=1500, ch3=1000, ch4=1500, ch5=1000, ch6=1000, ch7=1500, ch8=1500)
    return fd, move


def start_bridge(*args):
    return subprocess.Popen([sys.executable, "-m", "ensavid.sim.joystick", *args], cwd=ROOT)


def rc_in(v, ch):
    msg = v.latest.get("RC_CHANNELS")
    return getattr(msg, "chan%d_raw" % ch) if msg else 0


@pytest.mark.parametrize("sitl", ["pilot"], indirect=True)
def test_joystick_bridge_pilot_profile(sitl, tmp_path):
    """Pocket as USB joystick -> bridge -> backend RC: sticks, arm switch, modes; closing the bridge = transmitter off."""
    path = str(tmp_path / "js0")
    fd, move = fake_joystick(path)
    bridge = start_bridge("--device", path)
    try:
        v = Vehicle("sitl", timeout=60)
        assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
        move(ch4=1750)
        assert wait_until(v, lambda: abs(rc_in(v, 4) - 1750) < 10, 5), "CH4 reads %d" % rc_in(v, 4)
        move(ch4=1500, ch5=2000)
        assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
        move(ch6=1500)
        assert wait_until(v, lambda: v.mode == "FBWA", 5)
        bridge.send_signal(signal.SIGINT)
        assert bridge.wait(5) == 0
        assert v.wait_for("STATUSTEXT", 8, lambda m: "failsafe" in m.text.lower()) is not None, v.statustext[-5:]
        v.close()
    finally:
        if bridge.poll() is None:
            bridge.kill()
        os.close(fd)


@pytest.mark.parametrize("sitl", ["laptop"], indirect=True)
def test_joystick_bridge_laptop_profile(sitl, tmp_path):
    """Laptop profile: the bridge sends RC_CHANNELS_OVERRIDE like the ELRS receiver; the GCS listens on UDP 14550."""
    path = str(tmp_path / "js0")
    fd, move = fake_joystick(path)
    bridge = start_bridge("--device", path, "--override", "sitl")
    try:
        v = Vehicle("sitl-elrs", timeout=60)
        assert wait_until(v, lambda: ekf_ready(v), 90), "EKF/pre-arm never became ready"
        move(ch5=2000)
        assert wait_until(v, lambda: v.armed, 10), v.statustext[-5:]
        move(ch6=1500)
        assert wait_until(v, lambda: v.mode == "FBWA", 5)
        v.close()
    finally:
        bridge.kill()
        os.close(fd)
