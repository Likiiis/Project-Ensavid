from ensavid.gcs import flightlog as FL


def synthetic(roll_error=0.0, current=30.0, yaw_servo=1500, err=None, height=50.0, n=200):
    t = [i * 100000 for i in range(n)]           # 10 Hz, 20 s
    data = {
        "MODE": [{"TimeUS": 0, "ModeNum": 5}],     # FBWA
        "CTUN": [{"TimeUS": x, "As": 15.0} for x in t],
        "BARO": [{"TimeUS": x, "I": 0, "Alt": height} for x in t],
        "ATT": [{"TimeUS": x, "DesRoll": 20.0, "Roll": 20.0 - roll_error} for x in t],
        "RCOU": [{"TimeUS": x, "C1": 1600, "C2": 1500, "C3": 0, "C4": 0, "C5": 1500, "C6": yaw_servo} for x in t],
        "BAT": [{"TimeUS": x, "Volt": 11.5, "VoltR": 12.0, "Curr": current, "CurrTot": 100.0, "Res": 0.02} for x in t],
        "VIBE": [{"TimeUS": x, "VibeX": 5, "VibeY": 5, "VibeZ": 8, "Clip": 0} for x in t],
        "GPS": [{"TimeUS": x, "NSats": 12, "HDop": 0.8, "Status": 3} for x in t],
        "ERR": [err] if err else [],
        "MSG": [],
    }
    params = {"SERVO6_MIN": 1100, "SERVO6_MAX": 1900, "BATT_CRT_VOLT": 9.9, "AIRSPEED_MIN": 9,
              "SERVO1_FUNCTION": 73, "SERVO2_FUNCTION": 74}         # left motor on 1, right on 2
    return data, params


def levels(report):
    return [level for level, _ in report["findings"]]


def test_clean_flight_has_no_findings():
    report = FL.analyse(*synthetic())
    assert report["findings"] == []
    assert report["sections"]["roll tracking"]["rms error deg"] == 0
    assert report["sections"]["actuators"]["max left/right throttle split us"] == 100


def test_poor_roll_tracking():
    assert levels(FL.analyse(*synthetic(roll_error=7))) == [FL.WARN]
    assert levels(FL.analyse(*synthetic(roll_error=15))) == [FL.BAD]


def test_current_against_fc_sensor_limits():
    assert levels(FL.analyse(*synthetic(current=70))) == [FL.WARN]
    assert levels(FL.analyse(*synthetic(current=110))) == [FL.BAD]


def test_tail_yaw_servo_saturation():
    report = FL.analyse(*synthetic(yaw_servo=1900))
    assert report["sections"]["actuators"]["tail yaw servo at travel limit %"] == 100
    assert FL.BAD in levels(report)


def test_failsafe_error_reported():
    report = FL.analyse(*synthetic(err={"TimeUS": 5000000, "Subsys": 6, "ECode": 1}))
    assert any("FAILSAFE_BATT occurred" in text for _, text in report["findings"])
    assert any("FAILSAFE_BATT" in v for v in report["sections"]["events"].values())


def test_on_the_ground_is_not_flying():
    report = FL.analyse(*synthetic(roll_error=30, height=0.5))
    assert report["sections"]["roll tracking"]["samples"] == 0
    assert report["findings"] == []


def test_timeline_takes_the_last_sample_and_height_above_the_first():
    data = {"ATT": [{"TimeUS": 1_000_000, "Roll": 1.0, "Pitch": 5.0}, {"TimeUS": 2_000_000, "Roll": 3.0, "Pitch": -20.0}],
            "BARO": [{"TimeUS": 500_000, "Alt": 100.0, "I": 0}, {"TimeUS": 1_900_000, "Alt": 104.0, "I": 0}],
            "MODE": [{"TimeUS": 0, "ModeNum": 0}]}
    lines = FL.timeline(data, 1.0, 2.0, 0.5)
    assert len(lines) == 4
    assert lines[1].split()[:5] == ["1.0", "MANUAL", "1.0", "5.0", "-"]
    assert lines[3].split()[3] == "-20.0" and "4.0" in lines[3]
