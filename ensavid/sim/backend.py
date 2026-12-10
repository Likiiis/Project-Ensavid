"""SITL JSON physics backend: ArduPilot sends servo PWM over UDP, we reply with the aircraft state.

Run next to the arduplane SITL binary started with --model JSON:127.0.0.1 (see sim/run_sitl.sh).

RC input: unless --no-rc is given the backend also acts as the RC receiver (like the CRSF link in
the pilot profile). Stick values are changed by sending JSON to the control port, e.g.
    echo '{"rc_5": 2000}' | nc -u -w0 127.0.0.1 9003
Also accepted: {"wind": [n, e, d]} in m/s (the direction the air moves), {"turbulence": 1.5} (gust
standard deviation per axis, m/s), {"temperature_offset": 15} (degrees C above the standard atmosphere),
{"soc": 0.5} (battery state of charge 0..1), {"tilt": [roll_deg, pitch_deg]} / {"tilt": null} (airframe
held tilted on the ground, null lets go; standing on the tail [0, 90] holds it upright), {"throw": [speed_ms,
pitch_deg, height_m]} (hand launch along the heading) and {"rc_off": true} (transmitter switched off).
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
from . import vec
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
    def __init__(self, aircraft, port=9002, control_port=9003, rc=True, trace=None):
        self.ac = aircraft
        self.trace = trace           # open file: one line of model state per 20 ms of simulated time
        self._trace_next = 0.0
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
            if t is None and self.ac.af.ground["type"] == "contacts":
                self.ac.hand_tilt, self.ac._held = None, None     # let go: back to the contact physics
            else:
                self.ac.hand_tilt = (0.0, 0.0) if t is None else (math.radians(t[0]), math.radians(t[1]))
        if "throw" in msg:       # hand launch: [speed_ms, pitch_deg, height_m]
            speed, pitch, height = (float(x) for x in msg["throw"])
            self.ac.throw(speed, math.radians(pitch), height)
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
            if self.trace is not None and self.ac.time >= self._trace_next:
                self._trace_next = self.ac.time + 0.02
                self._write_trace(pwm)
        state = self.ac.json_state()
        if self.rc is not None and not self.rc_off:
            state["rc"] = self.rc
        self.sock.sendto(("\n" + json.dumps(state) + "\n").encode(), addr)

    def _write_trace(self, pwm):
        ac = self.ac
        roll, pitch, yaw = (math.degrees(a) for a in vec.q_to_euler(ac.q))
        row = [ac.time] + list(pwm[:6]) + list(ac.pos) + [roll, pitch, yaw] + \
            [math.degrees(w) for w in ac.omega] + list(ac.vel) + [ac.airspeed, ac.pitot] + list(ac.motor_thrust)
        self.trace.write(" ".join("%.4g" % x for x in row) + "\n")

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
    ap.add_argument("--trace", metavar="FILE", help="write the model state every 20 ms: time, servo 1-6, position NED, "
                    "roll pitch yaw deg, body rates deg/s, velocity NED, airspeed, pitot, motor thrust N")
    args = ap.parse_args(argv)
    airframe = Airframe.load(args.airframe)
    if args.ground:
        airframe.ground = dict(airframe.ground, type=args.ground)
    aircraft = Aircraft(airframe, yaw=math.radians(args.heading), home_alt_m=args.home_alt, seed=args.seed)
    aircraft.temp_offset, aircraft.turbulence = args.temp_offset, args.turbulence
    if args.wind:
        aircraft.wind = tuple(args.wind)
    trace = open(args.trace, "w", buffering=1) if args.trace else None
    if trace:
        trace.write("# t s1 s2 s3 s4 s5 s6 n e d roll pitch yaw p q r vn ve vd airspeed pitot thrust_l thrust_r\n")
    Backend(aircraft, args.port, args.control_port, rc=not args.no_rc, trace=trace).run()


if __name__ == "__main__":
    main()
