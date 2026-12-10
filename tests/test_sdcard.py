from types import SimpleNamespace

from ensavid.gcs import sdcard as SD


def status(present, enabled, healthy):
    bit = SD.LOGGING
    return SimpleNamespace(onboard_control_sensors_present=bit if present else 0,
                           onboard_control_sensors_enabled=bit if enabled else 0,
                           onboard_control_sensors_health=bit if healthy else 0)


def test_logging_state_reads_the_logger_bit():
    assert SD.logging_state(status(True, True, True)) == (True, True, True)
    assert SD.logging_state(status(True, True, False)) == (True, True, False)
    assert SD.logging_state(None) is None


def test_new_log_with_data_is_a_good_write():
    ok, text = SD.wrote({1: 5000, 2: 9000}, {1: 5000, 2: 9000, 3: 41000})
    assert ok and "new log 3" in text


def test_first_log_on_an_empty_card():
    ok, _ = SD.wrote({}, {1: 12000})
    assert ok


def test_growing_log_is_a_good_write():
    ok, text = SD.wrote({4: 1000}, {4: 30000})
    assert ok and "grew" in text


def test_empty_new_log_fails():
    ok, text = SD.wrote({}, {1: 0})
    assert not ok and "empty" in text


def test_nothing_written_fails():
    ok, _ = SD.wrote({1: 5000}, {1: 5000})
    assert not ok
    ok, _ = SD.wrote({1: 5000}, None)
    assert not ok
