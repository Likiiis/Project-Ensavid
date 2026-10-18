"""Joystick bridge: decoding the Linux joystick API and turning axes into RC channels."""
import json
import os
import socket
import threading

from ensavid.sim import joystick as J


def event(axis, value, init=False):
    kind = J.JS_EVENT_AXIS | (J.JS_EVENT_INIT if init else 0)
    return J.EVENT.pack(0, value, kind, axis)


def test_decode_keeps_partial_event_for_next_read():
    raw = event(0, 100, init=True) + event(3, -200) + event(1, 5)[:3]
    events, rest = J.decode(raw)
    assert events == [(J.JS_EVENT_AXIS, 0, 100), (J.JS_EVENT_AXIS, 3, -200)]
    events, rest = J.decode(rest + event(1, 5)[3:])
    assert events == [(J.JS_EVENT_AXIS, 1, 5)] and rest == b""


def test_axis_to_pwm_range_and_reverse():
    assert J.axis_to_pwm(0) == 1500
    assert J.axis_to_pwm(32767) == 2000
    assert J.axis_to_pwm(-32767) == 1000
    assert J.axis_to_pwm(-32768) == 1000
    assert J.axis_to_pwm(16384, reverse=True) == 1250


def test_sticks_map_reverse_and_defaults():
    sticks = J.Sticks(axis_map=[0, 1, 2, 3, 4, 5, 6, 7], reverse=[2])
    assert sticks.channels() == [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500]   # nothing reported yet
    sticks.apply([(J.JS_EVENT_AXIS, 1, 32767), (J.JS_EVENT_AXIS, 4, 32767), (J.JS_EVENT_BUTTON, 4, 1)])
    pwm = sticks.channels()
    assert pwm[1] == 1000          # CH2 reversed
    assert pwm[4] == 2000          # CH5 arm switch up
    swapped = J.Sticks(axis_map=[0, 1, 2, 4, 3, 5, 6, 7])
    swapped.apply([(J.JS_EVENT_AXIS, 4, -32767)])
    assert swapped.channels()[3] == 1000


def test_backend_output_messages():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2)
    out = J.BackendOutput(rx.getsockname()[1])
    out.send([1500, 1600, 1100, 1700, 2000, 1500, 1500, 1500])
    msg = json.loads(rx.recv(4096))
    assert msg["rc_2"] == 1600 and msg["rc_5"] == 2000 and msg["rc_off"] is False
    out.off()
    assert json.loads(rx.recv(4096)) == {"rc_off": True}


class Recorder:
    def __init__(self):
        self.sent, self.offs = [], 0

    def send(self, pwm):
        self.sent.append(pwm)

    def off(self):
        self.offs += 1


def test_run_reads_device_and_switches_transmitter_off_when_lost(tmp_path):
    path = str(tmp_path / "js0")
    os.mkfifo(path)
    writer = os.open(path, os.O_RDWR)          # keeps a writer, like a plugged-in radio
    os.write(writer, event(3, 32767, init=True) + event(4, 32767, init=True))
    out = Recorder()
    t = threading.Thread(target=J.run, args=(path, J.Sticks(), out),
                         kwargs={"rate": 50, "stop": lambda: out.offs > 0 or len(out.sent) > 200})
    t.start()
    try:
        for _ in range(100):
            if out.sent and out.sent[-1][3] == 2000:
                break
            threading.Event().wait(0.02)
        assert out.sent[-1][3] == 2000 and out.sent[-1][4] == 2000   # CH4 roll right, CH5 armed
        assert out.offs == 0
    finally:
        os.close(writer)                       # unplugged
        t.join(5)
    assert not t.is_alive()
    assert out.offs >= 1, "unplugging must switch the simulated transmitter off"
