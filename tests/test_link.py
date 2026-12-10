from ensavid.gcs import link as L


def test_usb_prefers_the_ardupilot_port(monkeypatch):
    monkeypatch.setattr(L.glob, "glob", lambda pattern: ["/dev/serial/by-id/usb-ArduPilot_MatekF405-Wing_33-if00"])
    assert L.resolve("usb") == "/dev/serial/by-id/usb-ArduPilot_MatekF405-Wing_33-if00"


def test_usb_falls_back_to_ttyacm0_and_explains_a_missing_board(monkeypatch):
    monkeypatch.setattr(L.glob, "glob", lambda pattern: [])
    monkeypatch.setattr(L.os.path, "exists", lambda path: True)
    assert L.resolve("usb") == "/dev/ttyACM0"
    monkeypatch.setattr(L.os.path, "exists", lambda path: False)
    try:
        L.resolve("usb")
    except L.LinkError as e:
        assert "no flight controller on USB" in str(e)
    else:
        raise AssertionError("expected LinkError")


def test_other_links_pass_through():
    assert L.resolve("sitl") == "tcp:127.0.0.1:5760"
    assert L.resolve("/dev/ttyUSB0") == "/dev/ttyUSB0"


def test_busy_port_is_a_link_error(monkeypatch):
    import errno
    import pytest
    from ensavid.gcs import link

    def busy(*a, **k):
        # what pyserial raises (serial.SerialException subclasses OSError)
        raise OSError(errno.EBUSY, "could not open port /dev/x: [Errno 16] Device or resource busy")

    monkeypatch.setattr(link.mavutil, "mavlink_connection", busy)
    with pytest.raises(link.LinkError, match="busy"):
        link.Vehicle("/dev/x")


def test_usb_skips_the_bootloader(monkeypatch):
    import pytest
    from ensavid.gcs import link
    bl = "/dev/serial/by-id/usb-ArduPilot_MatekF405-Wing-BL_330059-if00"
    app = "/dev/serial/by-id/usb-ArduPilot_MatekF405-Wing_330059-if00"
    monkeypatch.setattr(link.glob, "glob", lambda pattern: [bl, app])
    assert link.resolve("usb") == app
    monkeypatch.setattr(link.glob, "glob", lambda pattern: [bl])
    with pytest.raises(link.LinkError, match="bootloader"):
        link.resolve("usb")


def test_usb_on_windows_uses_pyserial(monkeypatch):
    import pytest
    from ensavid.gcs import link
    monkeypatch.setattr(link.glob, "glob", lambda pattern: [])
    monkeypatch.setattr(link, "_serial_ports", lambda: [("COM7", "ArduPilot MatekF405-Wing-BL"),
                                                         ("COM5", "ArduPilot MatekF405-Wing")])
    assert link.resolve("usb") == "COM5"
    monkeypatch.setattr(link, "_serial_ports", lambda: [("COM7", "ArduPilot MatekF405-Wing-BL")])
    with pytest.raises(link.LinkError, match="bootloader"):
        link.resolve("usb")
    assert link.resolve("COM9") == "COM9"            # an explicit port passes through


def test_mode_slot_matches_arduplane_bands():
    from ensavid.gcs.cli import mode_slot
    assert [mode_slot(p) for p in (1000, 1230, 1231, 1360, 1361, 1500, 1620, 1621, 1749, 1750, 2000)] == \
        [1, 1, 2, 2, 3, 4, 4, 5, 5, 6, 6]
    assert mode_slot(None) is None and mode_slot(800) is None and mode_slot(2300) is None
