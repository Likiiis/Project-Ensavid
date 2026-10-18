"""Fly the simulation with the real transmitter: the RadioMaster Pocket (EdgeTX) as a USB joystick.

EdgeTX: plug the Pocket in by USB and pick "USB Joystick (HID)". Keep the model's USB joystick mode
Classic: channel outputs CH1..CH8 become joystick axes 0..7, so the bridge sees exactly what the model
mixer sends to the receiver (CH2 pitch, CH3 throttle, CH4 roll, CH5 arm switch, CH6 flight modes).

    python -m ensavid.sim.joystick --show            # live channel values, nothing is sent
    python -m ensavid.sim.joystick                   # pilot profile: RC into the physics backend
    python -m ensavid.sim.joystick --override sitl   # laptop profile: RC_CHANNELS_OVERRIDE like the ELRS receiver

Pilot profile: the backend acts as the CRSF receiver. Stopping the bridge or unplugging the radio
switches the simulated transmitter off, so the RC failsafe runs as it would in the air.
Laptop profile: overrides go from system 255, component 68 (telemetry radio) over SITL SERIAL0. When
the bridge stops they stop too, and RC_OVERRIDE_TIME / FS_GCS_ENABL act as on a lost ELRS link.
Linux only (joystick API, /dev/input/js*), no extra packages.
"""
import argparse
import errno
import fcntl
import glob
import json
import os
import select
import socket
import struct
import sys
import time

from .backend import DEFAULT_RC

EVENT = struct.Struct("<IhBB")          # struct js_event: time ms, value, type, number (linux/joystick.h)
JS_EVENT_BUTTON, JS_EVENT_AXIS, JS_EVENT_INIT = 0x01, 0x02, 0x80
JSIOCGAXES = 0x80016a11
CHANNELS = 8


def jsiocgname(length):
    return 0x80006a13 | (length << 16)


def decode(buf):
    """Split raw device bytes into (type, number, value) events. Returns (events, unread rest)."""
    whole = len(buf) - len(buf) % EVENT.size
    events = []
    for offset in range(0, whole, EVENT.size):
        _, value, kind, number = EVENT.unpack_from(buf, offset)
        events.append((kind & ~JS_EVENT_INIT, number, value))
    return events, buf[whole:]


def axis_to_pwm(value, reverse=False):
    """Joystick axis -32767..32767 (EdgeTX -100..100 %) to 1000..2000 us."""
    if reverse:
        value = -value
    return max(1000, min(2000, int(round(1500 + value * 500.0 / 32767))))


class Sticks:
    """Latest axis positions mapped to RC channels. Channels whose axis never reported keep the backend default."""

    def __init__(self, axis_map=None, reverse=()):
        self.axis_map = list(axis_map) if axis_map is not None else list(range(CHANNELS))
        self.reverse = set(reverse)
        self.axes = {}

    def apply(self, events):
        for kind, number, value in events:
            if kind == JS_EVENT_AXIS:
                self.axes[number] = value

    def channels(self):
        pwm = []
        for ch, axis in enumerate(self.axis_map, start=1):
            if axis in self.axes:
                pwm.append(axis_to_pwm(self.axes[axis], ch in self.reverse))
            else:
                pwm.append(DEFAULT_RC["rc_%d" % ch])
        return pwm


class BackendOutput:
    """Pilot profile: channels go to the physics backend, which hands them to SITL as the RC receiver."""

    def __init__(self, port=9003):
        self.addr = ("127.0.0.1", port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def describe(self):
        return "physics backend 127.0.0.1:%d (pilot profile)" % self.addr[1]

    def send(self, pwm):
        msg = {"rc_%d" % ch: v for ch, v in enumerate(pwm, start=1)}
        msg["rc_off"] = False
        self.sock.sendto(json.dumps(msg).encode(), self.addr)

    def off(self):
        self.sock.sendto(json.dumps({"rc_off": True}).encode(), self.addr)


class OverrideOutput:
    """Laptop profile: RC_CHANNELS_OVERRIDE as the ELRS receiver sends it in MAVLink mode."""

    def __init__(self, link, timeout=30):
        from pymavlink import mavutil
        from ..gcs.link import GCS_SYSID, LINKS, LinkError
        self.device = LINKS.get(link, link)
        self.mav = mavutil.mavlink_connection(self.device, source_system=GCS_SYSID,
                                              source_component=mavutil.mavlink.MAV_COMP_ID_TELEMETRY_RADIO,
                                              autoreconnect=True, retries=timeout)
        if self.mav.wait_heartbeat(timeout=timeout) is None:
            raise LinkError("no heartbeat on %s within %d s" % (self.device, timeout))

    def describe(self):
        return "RC_CHANNELS_OVERRIDE on %s (laptop profile)" % self.device

    def send(self, pwm):
        while self.mav.recv_msg() is not None:      # keep the incoming stream drained
            pass
        self.mav.mav.rc_channels_override_send(self.mav.target_system, self.mav.target_component,
                                               *pwm, *([0] * 10))

    def off(self):
        pass                                        # like a lost ELRS link: the overrides just stop


def find_device():
    """The transmitter if its name says so (EdgeTX / RadioMaster), else the first joystick."""
    devices = sorted(glob.glob("/dev/input/js*"))
    for path in devices:
        try:
            fd, name, _ = open_device(path)
        except OSError:
            continue
        os.close(fd)
        if any(key in name.lower() for key in ("edgetx", "radiomaster", "opentx")):
            return path
    return devices[0] if devices else None


def open_device(path):
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    name, axes = os.path.basename(path), None
    try:
        buf = bytearray(128)
        fcntl.ioctl(fd, jsiocgname(len(buf)), buf)
        name = buf.split(b"\0", 1)[0].decode(errors="replace")
        count = bytearray(1)
        fcntl.ioctl(fd, JSIOCGAXES, count)
        axes = count[0]
    except OSError:
        pass                                        # not a joystick device (e.g. a test FIFO)
    return fd, name, axes


def run(path, sticks, output, rate=25.0, show=False, stop=None):
    """Read the joystick and send its channels `rate` times a second until interrupted (or stop() is true)."""
    period = 1.0 / rate
    fd, rest = None, b""
    next_send = time.monotonic()
    try:
        while stop is None or not stop():
            if fd is None:
                try:
                    fd, name, axes = open_device(path)
                except OSError as e:
                    if output is not None:
                        output.off()
                    print("cannot open %s (%s); retrying" % (path, e.strerror), file=sys.stderr)
                    time.sleep(1.0)
                    continue
                print("joystick: %s (%s, %s axes)" % (path, name, "?" if axes is None else axes), file=sys.stderr)
                if axes is not None and axes < 6:
                    print("warning: fewer than 6 axes; in EdgeTX set the USB joystick mode to Classic",
                          file=sys.stderr)
            ready, _, _ = select.select([fd], [], [], max(0.0, next_send - time.monotonic()))
            if ready:
                try:
                    data = os.read(fd, 64 * EVENT.size)
                except OSError as e:
                    if e.errno == errno.EAGAIN:
                        data = None
                    else:
                        data = b""
                if data == b"":                     # unplugged (or the writer of a test FIFO went away)
                    os.close(fd)
                    fd, rest = None, b""
                    if output is not None:
                        output.off()
                    print("joystick lost: transmitter off", file=sys.stderr)
                    time.sleep(0.5)
                    continue
                if data:
                    events, rest = decode(rest + data)
                    sticks.apply(events)
            if time.monotonic() >= next_send:
                next_send += period
                if next_send < time.monotonic():    # fell behind (e.g. after a reconnect)
                    next_send = time.monotonic() + period
                pwm = sticks.channels()
                if output is not None:
                    output.send(pwm)
                if show:
                    print("\r" + "  ".join("CH%d %4d" % (ch, v) for ch, v in enumerate(pwm, start=1)),
                          end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if output is not None:
            output.off()
        if fd is not None:
            os.close(fd)
        if show:
            print()


def _channel_list(text):
    return [int(x) for x in text.split(",") if x.strip()]


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fly the Ensavid SITL with the transmitter as a USB joystick")
    ap.add_argument("--device", help="joystick device (default: first /dev/input/js*)")
    ap.add_argument("--override", metavar="LINK",
                    help="laptop profile: send RC_CHANNELS_OVERRIDE over this link (e.g. sitl) instead of "
                         "feeding the physics backend")
    ap.add_argument("--control-port", type=int, default=9003, help="physics backend control port (pilot profile)")
    ap.add_argument("--map", type=_channel_list, default=list(range(CHANNELS)),
                    help="joystick axis for CH1..CH8, comma separated (default 0,1,2,3,4,5,6,7)")
    ap.add_argument("--reverse", type=_channel_list, default=[], help="channels to reverse, e.g. 2,4")
    ap.add_argument("--rate", type=float, default=25.0, help="sends per second (default 25)")
    ap.add_argument("--show", action="store_true", help="only print the channel values, send nothing")
    args = ap.parse_args(argv)

    if len(args.map) != CHANNELS:
        ap.error("--map needs %d axis numbers" % CHANNELS)
    path = args.device or find_device()
    if path is None:
        print("no joystick found: plug the Pocket in by USB and choose \"USB Joystick (HID)\"", file=sys.stderr)
        return 1
    if not os.access(path, os.R_OK):
        print("no permission to read %s: log in on the desktop seat or add yourself to the 'input' group" % path,
              file=sys.stderr)
        return 1
    output = None
    if not args.show:
        output = OverrideOutput(args.override) if args.override else BackendOutput(args.control_port)
        print("sending to %s, Ctrl+C to stop (stopping = transmitter off)" % output.describe(), file=sys.stderr)
    run(path, Sticks(args.map, args.reverse), output, rate=args.rate, show=args.show)
    return 0


if __name__ == "__main__":
    sys.exit(main())
