from ensavid.gcs import motortest as MT


def test_output_of_finds_throttle_functions():
    params = {"SERVO1_FUNCTION": 73, "SERVO2_FUNCTION": 74, "SERVO3_FUNCTION": 76}
    assert MT.output_of(params, MT.FUNCTION["left"]) == 1
    assert MT.output_of(params, MT.FUNCTION["right"]) == 2
    assert MT.output_of(params, 33) is None


def test_test_pwm_matches_arduplane():
    assert MT.test_pwm(15, 1000, 2000) == 1150
    assert MT.test_pwm(0, 1000, 2000) == 1000


def test_verdict_fc_side_ok():
    ok, text = MT.verdict(1150, 1000, 1150, 1000, 1100)
    assert ok and "FC side OK" in text


def test_verdict_stock_firmware_both_at_servo_min():
    # stock 4.7.1: the plane code puts both throttles back to SERVOn_MIN during the test
    ok, text = MT.verdict(1100, 1100, 1150, 1000, 1100)
    assert not ok and "0004" in text


def test_verdict_no_telemetry():
    ok, _ = MT.verdict(None, None, 1150, 1000, 1100)
    assert not ok


def test_verdict_other_motor_moving_is_not_ok():
    ok, text = MT.verdict(1150, 1150, 1150, 1000, 1100)
    assert not ok and "unexpected" in text


def test_battery_summary_estimates_pack_resistance():
    lines = MT.battery_summary((12.4, 0.3), [(11.9, 10.0), (11.2, 30.3), (11.3, 29.0)])
    assert len(lines) == 1
    assert "12.40 V at rest" in lines[0] and "11.20 V minimum" in lines[0] and "30.3 A" in lines[0]
    assert "40 mOhm" in lines[0]


def test_battery_summary_without_current_sensor():
    lines = MT.battery_summary((12.4, None), [(11.5, None)])
    assert lines == ["battery: 12.40 V at rest, 11.50 V minimum under load"]


def test_battery_summary_no_data():
    assert MT.battery_summary(None, [(11.5, 10.0)]) == []
    assert MT.battery_summary((12.4, 0.0), []) == []


def test_capped_by_servo_max_patch_0007():
    assert MT.capped(2000, 1000, 1950) == 1950
    assert MT.capped(1500, 1000, 1950) == 1500
    assert MT.capped(2000, 1000, 2000) == 2000
    assert MT.capped(2000, None, None) == 2000
