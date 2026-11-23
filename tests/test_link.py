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
