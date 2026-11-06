"""SITL JSON physics backend: ArduPilot sends servo PWM over UDP, we reply with the aircraft state.

Run next to the arduplane SITL binary started with --model JSON:127.0.0.1 (see sim/run_sitl.sh).

RC input: unless --no-rc is given the backend also acts as the RC receiver (like the CRSF link in
the pilot profile). Stick values are changed by sending JSON to the control port, e.g.
    echo '{"rc_5": 2000}' | nc -u -w0 127.0.0.1 9003
Also accepted: {"wind": [n, e, d]} in m/s (the direction the air moves), {"turbulence": 1.5} (gust
standard deviation per axis, m/s), {"temperature_offset": 15} (degrees C above the standard atmosphere),
{"soc": 0.5} (battery state of charge 0..1), {"tilt": [roll_deg, pitch_deg]} / {"tilt": null} (airframe
held tilted on the ground) and {"rc_off": true} (transmitter switched off).
With --no-rc the vehicle only gets RC from MAVLink RC_CHANNELS_OVERRIDE, as with the ELRS
MAVLink link in the laptop profile.
"""
import argparse
import json
import math
import os
import select
import socket
import struct

from .. import ROOT
from .model import Aircraft, Airframe

MAGIC_16 = 18458
MAGIC_32 = 29569
DEFAULT_RC = {"rc_1": 1500, "rc_2": 1500, "rc_3": 1000, "rc_4": 1500,
              "rc_5": 1000, "rc_6": 1000, "rc_7": 1500, "rc_8": 1500}


def parse_servo_packet(data):
    """Return (frame_rate, frame_count, pwm list) or None for an unknown packet."""
    if len(data) < 8:
        return None
    magic, frame_rate, frame_count = struct.unpack_from("<HHI", data, 0)
    channels = {MAGIC_16: 16, MAGIC_32: 32}.get(magic)
    if channels is None or len(data) < 8 + 2 * channels:
        return None
    return frame_rate, frame_count, list(struct.unpack_from("<%dH" % channels, data, 8))


class Backend:
    def __init__(self, aircraft, port=9002, control_port=9003, rc=True):
        self.ac = aircraft
        self.rc = dict(DEFAULT_RC) if rc else None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.ctrl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctrl.bind(("127.0.0.1", control_port))
        self.last_frame = None
        self.rc_off = False

    def handle_control(self, data):
        try:
            msg = json.loads(data.decode())
        except (ValueError, UnicodeDecodeError):
            return
        if "wind" in msg:
            self.ac.wind = tuple(float(x) for x in msg["wind"])
        if "turbulence" in msg:
            self.ac.turbulence = max(0.0, float(msg["turbulence"]))
        if "temperature_offset" in msg:
            self.ac.temp_offset = float(msg["temperature_offset"])
        if "soc" in msg:
            self.ac.soc = max(0.0, min(1.0, float(msg["soc"])))
        if "tilt" in msg:        # [roll_deg, pitch_deg] held on the ground, null to release
            t = msg["tilt"]
            self.ac.hand_tilt = (0.0, 0.0) if t is None else (math.radians(t[0]), math.radians(t[1]))
        if "rc_off" in msg:      # transmitter switched off: stop sending RC
            self.rc_off = bool(msg["rc_off"])
        if self.rc is not None:
            for key, value in msg.items():
                if key.startswith("rc_"):
                    self.rc[key] = int(value)

    def handle_servo(self, data, addr):
        pkt = parse_servo_packet(data)
        if pkt is None:
            return
        frame_rate, frame_count, pwm = pkt
        if self.last_frame is not None and frame_count < self.last_frame:
            self.ac.reset()                       # SITL restarted
        if frame_count != self.last_frame:       # duplicate frames are re-answered without stepping
            self.ac.step(1.0 / max(frame_rate, 1), pwm)
            self.last_frame = frame_count
        state = self.ac.json_state()
        if self.rc is not None and not self.rc_off:
            state["rc"] = self.rc
        self.sock.sendto(("\n" + json.dumps(state) + "\n").encode(), addr)

    def run(self):
        while True:
            ready, _, _ = select.select([self.sock, self.ctrl], [], [], 1.0)
            for s in ready:
                data, addr = s.recvfrom(4096)
                if s is self.ctrl:
                    self.handle_control(data)
                else:
                    self.handle_servo(data, addr)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Ensavid SITL JSON physics backend")
    ap.add_argument("--airframe", default=os.path.join(ROOT, "sim", "airframe.json"))
    ap.add_argument("--port", type=int, default=9002)
    ap.add_argument("--control-port", type=int, default=9003)
    ap.add_argument("--heading", type=float, default=0.0, help="initial heading in degrees")
    ap.add_argument("--home-alt", type=float, default=0.0, help="home altitude above sea level, m (air density)")
    ap.add_argument("--temp-offset", type=float, default=0.0, help="air temperature above the standard atmosphere, deg C")
    ap.add_argument("--wind", type=float, nargs=3, metavar=("N", "E", "D"), help="steady wind, m/s (direction the air moves)")
    ap.add_argument("--turbulence", type=float, default=0.0, help="gust standard deviation per axis, m/s")
    ap.add_argument("--seed", type=int, default=1, help="random seed for the turbulence")
    ap.add_argument("--ground", choices=("runway", "contacts"), help="override airframe.json: wheels on a runway, "
                    "or standing on the tail (contact points)")
    ap.add_argument("--no-rc", action="store_true", help="do not act as the RC receiver (laptop profile)")
    args = ap.parse_args(argv)
    airframe = Airframe.load(args.airframe)
    if args.ground:
        airframe.ground = dict(airframe.ground, type=args.ground)
    aircraft = Aircraft(airframe, yaw=math.radians(args.heading), home_alt_m=args.home_alt, seed=args.seed)
    aircraft.temp_offset, aircraft.turbulence = args.temp_offset, args.turbulence
    if args.wind:
        aircraft.wind = tuple(args.wind)
    Backend(aircraft, args.port, args.control_port, rc=not args.no_rc).run()


if __name__ == "__main__":
    main()
