from types import SimpleNamespace as NS

from pymavlink import mavutil

from ensavid.gcs import params as P
from ensavid.gcs import preflight as PF

L = mavutil.mavlink


def snapshot(armed=False, volts=12.4, fix=3, sats=10):
    version = (4 << 24) | (7 << 16) | (1 << 8)
    return {
        "AUTOPILOT_VERSION": NS(flight_sw_version=version),
        "HEARTBEAT": NS(type=L.MAV_TYPE_FIXED_WING, base_mode=L.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0),
        "GPS_RAW_INT": NS(fix_type=fix, satellites_visible=sats),
        "EKF_STATUS_REPORT": NS(flags=PF.EKF_REQUIRED),
        "SYS_STATUS": NS(voltage_battery=int(volts * 1000), onboard_control_sensors_present=PF.PREARM_BIT,
                         onboard_control_sensors_health=PF.PREARM_BIT),
        "VFR_HUD": NS(airspeed=0.4),
        "RC_CHANNELS": NS(chancount=8, chan5_raw=1000, chan6_raw=1000),
    }


def by_name(checks):
    return {c.name: c for c in checks}


def test_all_ok_with_matching_parameters():
    checks = PF.run_checks(snapshot(), [], P.expected("pilot", airframe="pianka"), "usb")
    assert PF.worst(checks) == PF.OK, checks


def test_armed_vehicle_fails():
    assert by_name(PF.run_checks(snapshot(armed=True), [], P.expected("pilot"), "usb"))["disarmed"].status == PF.FAIL


def test_elrs_link_with_pilot_profile_fails():
    assert by_name(PF.run_checks(snapshot(), [], P.expected("pilot"), "elrs"))["profile"].status == PF.FAIL
    assert by_name(PF.run_checks(snapshot(), [], P.expected("laptop"), "elrs"))["profile"].status == PF.OK


def test_parameter_drift_and_low_battery_fail():
    actual = P.expected("pilot", airframe="pianka")   # battery thresholds are per airframe
    actual["ROLL_LIMIT_DEG"] = 60
    checks = by_name(PF.run_checks(snapshot(volts=11.0), [], actual, "usb"))
    assert checks["parameters"].status == PF.FAIL and "ROLL_LIMIT_DEG" in checks["parameters"].detail
    assert checks["battery"].status == PF.FAIL


def test_no_gps_fix_fails():
    assert by_name(PF.run_checks(snapshot(fix=2), [], P.expected("pilot"), "usb"))["gps"].status == PF.FAIL


def test_version_decode():
    assert PF.decode_version((4 << 24) | (7 << 16) | (1 << 8) | 255) == "4.7.1"


def test_missing_parameter_fails_on_board_but_warns_in_sim(monkeypatch):
    actual = P.expected("pilot")
    del actual["SERVO_BLH_OTYPE"]
    assert by_name(PF.run_checks(snapshot(), [], actual, "usb"))["firmware features"].status == PF.FAIL
    monkeypatch.delenv("VTOL", raising=False)                 # SITL without VTOL=1 runs without the layers
    sim_actual = P.expected("pilot", layers=False)
    sim_actual.update(P.load(P.os.path.join(P.ROOT, "sim", "sitl.param")))
    del sim_actual["SERVO_BLH_OTYPE"]
    checks = PF.run_checks(snapshot(), [], sim_actual, "sitl", sim=True)
    assert by_name(checks)["firmware features"].status == PF.WARN
    assert PF.worst(checks) == PF.WARN


def test_ekf_text_explains_constant_position_mode():
    from ensavid.gcs import preflight as PF
    text = PF.ekf_text(0xa7)          # seen on the bench: attitude, velocities, height, constant position mode
    assert "no position" in text and "compass" in text


def test_unknown_airframe_fails():
    checks = by_name(PF.run_checks(snapshot(), [], P.expected("pilot"), "usb"))
    assert checks["airframe"].status == PF.FAIL and "--airframe" in checks["airframe"].detail
