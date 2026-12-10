"""6-DOF flight model of the Ensavid airframe, built up from its parts.

No ailerons: an all-moving tail on a two-axis gimbal (pitch, yaw) and two tractor motors, one on
each side. Every lifting surface (wing strips, stabiliser halves, fins) is computed on its own, with
the air it actually meets: the aircraft's motion through the air, its rotation (omega x r) and, behind
a propeller, the slipstream from momentum theory. That one mechanism gives what a set of
whole-aircraft coefficients cannot: hover and transition of the tailsitter (90 deg to the free stream,
controlled by the tail in the slipstream), the slipstream lift that turns a thrust difference into
roll, and the damping in all three axes. The counter-rotating props also push back with their
reaction torque.

Ground: wheels on a runway (classic take-off) or contact points (the tailsitter standing on its tail),
"ground.type" in airframe.json.
"""
import json
import math
import random

from . import vec

GRAVITY = 9.80665
RHO = 1.225                # sea-level standard density: reference for equivalent airspeed (EAS)
TURBULENCE_LENGTH_M = 100.0   # gust correlation length near the ground
MAX_SUBSTEP = 0.0025
HAND_TILT_RATE = math.radians(60)   # rad/s, bench tilt by hand
STALL_SHARPNESS = 50.0     # how abruptly a surface goes from attached flow to a flat plate
PLATE_CN = 1.2             # normal-force coefficient of a surface broadside to the flow


def air_density(alt_amsl, temp_offset_c=0.0):
    """Air density (kg/m3): standard atmosphere pressure at this altitude, temperature shifted by temp_offset_c."""
    t_std = 288.15 - 0.0065 * alt_amsl
    pressure = 101325.0 * (t_std / 288.15) ** 5.25588
    return pressure / (287.053 * (t_std + temp_offset_c))


class Surface:
    """One lifting surface (or strip of one): wing, stabiliser or fin."""

    def __init__(self, cfg):
        self.name = cfg["name"]
        self.pos = tuple(cfg["pos_m"])                   # aerodynamic centre, body axes, from the CG
        self.vertical = cfg["orientation"] == "vertical"  # fin: force along y; otherwise along z
        self.area = cfg["area_m2"]
        self.aspect = cfg["aspect_ratio"]
        self.incidence = cfg.get("incidence_rad", 0.0)
        self.cl_alpha = cfg["cl_alpha"]
        self.alpha_stall = cfg["alpha_stall_rad"]
        self.cd0 = cfg["cd0"]
        self.oswald = cfg.get("oswald", 0.8)
        self.control = cfg.get("control")                 # "pitch", "yaw" or None
        self.downwash = cfg.get("downwash", 0.0)          # d(epsilon)/d(alpha) of the wing wake here
        slip = cfg.get("slipstream")
        self.slip_motor = slip["motor"] if slip else None
        self.slip_factor = slip["factor"] if slip else 0.0

    def coefficients(self, a):
        """Lift and drag coefficient at effective angle a (rad), any angle: linear to the stall, then a flat plate."""
        a = math.atan2(math.sin(a), math.cos(a))
        cl_lin = self.cl_alpha * a
        e1 = math.exp(min(700.0, -STALL_SHARPNESS * (a - self.alpha_stall)))
        e2 = math.exp(min(700.0, STALL_SHARPNESS * (a + self.alpha_stall)))
        sigma = (1 + e1 + e2) / ((1 + e1) * (1 + e2))      # 0 attached, 1 separated
        cl = (1 - sigma) * cl_lin + sigma * PLATE_CN * math.sin(a) * math.cos(a)
        cd = (self.cd0 + (1 - sigma) * cl_lin ** 2 / (math.pi * self.oswald * self.aspect)
              + sigma * PLATE_CN * math.sin(a) ** 2)
        return cl, cd


class Airframe:
    def __init__(self, cfg):
        self.mass = cfg["mass_kg"]
        i = cfg["inertia_kgm2"]
        self.inertia = (i["ixx"], i["iyy"], i["izz"])
        w = cfg["wing"]                                   # reference wing for coefficients
        self.area, self.span, self.chord = w["area_m2"], w["span_m"], w["chord_m"]
        self.surfaces = [Surface(s) for s in cfg["surfaces"]]
        self.body_cda = tuple(cfg["body"]["drag_area_m2"])  # fuselage, nacelles, gimbal: along x, y, z
        self.tail = cfg["tail"]
        self.motors = cfg["motors"]
        self.motor_tau = cfg["motor_tau_s"]
        self.prop_pitch_speed = cfg["prop_pitch_speed_ms"]
        self.battery = cfg["battery"]
        self.ground = cfg["ground"]

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(json.load(f))


def pitot_factor(v_air_b):
    """Share of the airspeed a pitot tube along the nose reads (same law as ArduPilot's own SITL models):
    exact up to 20 deg off the nose, then falling to zero at 90 deg, nothing for flow from behind.
    A tailsitter in the hover has the air coming from above or below the nose, so its pitot reads ~0."""
    off = math.atan2(math.hypot(v_air_b[1], v_air_b[2]), v_air_b[0])
    if off > math.pi / 2:
        return 0.0
    lim = math.radians(20)
    if off <= lim:
        return 1.0
    return math.cos((off - lim) * (math.pi / 2) / (math.pi / 2 - lim))


def thrust_factor(af, airspeed):
    """Fraction of the static thrust left at this forward airspeed (zero at the propeller pitch speed)."""
    return max(0.0, 1.0 - max(0.0, airspeed) / af.prop_pitch_speed)


PWM_MIN, PWM_TRIM, PWM_MAX = 1100, 1500, 1900   # ArduPilot SERVOn_MIN / TRIM / MAX defaults: full travel, motor stop


def _tail_angle(pwm, tail):
    """Gimbal deflection in rad from the servo PWM: the servo angle itself (direct drive), within the hard limit."""
    if not pwm:
        return 0.0
    limit = tail["limit_rad"]
    return max(-limit, min(limit, (pwm - PWM_TRIM) / tail["us_per_rad"]))


def _throttle_norm(pwm):
    if not pwm:
        return 0.0
    return max(0.0, min(1.0, (pwm - PWM_MIN) / float(PWM_MAX - PWM_MIN)))


def _lag(value, target, tau, dt):
    if tau <= 0:
        return target
    return value + (target - value) * min(1.0, dt / tau)


class Aircraft:
    """Rigid body state plus actuator and battery state. Earth frame is NED, origin at home.

    The air: standard atmosphere at home_alt_m above sea level plus height, temperature shifted by
    temp_offset_c (hot or cold day), a steady wind (N/E/D, the direction the air moves) and optional
    turbulence: random gusts of turbulence_ms standard deviation per axis, correlated over ~100 m.
    """

    def __init__(self, airframe, yaw=0.0, home_alt_m=0.0, seed=1):
        self.af = airframe
        self.home_alt = home_alt_m
        self.temp_offset = 0.0
        self.turbulence = 0.0
        self.rng = random.Random(seed)
        self.reset(yaw)

    def reset(self, yaw=0.0):
        self.time = 0.0
        self.vel = (0.0, 0.0, 0.0)
        self.omega = (0.0, 0.0, 0.0)
        self.motor_cmd = [0.0] * len(self.af.motors)
        self.motor_thrust = [0.0] * len(self.af.motors)
        self.elevator = 0.0
        self.rudder = 0.0
        self.wind = (0.0, 0.0, 0.0)
        self.gust = (0.0, 0.0, 0.0)
        self.soc = 1.0
        self.current = 0.0
        self.accel_body = (0.0, 0.0, -GRAVITY)
        self.airspeed = 0.0
        self.pitot = 0.0         # what the nose pitot sees (true airspeed, flow angle losses applied)
        self.hand_tilt = None    # (roll, pitch) in rad while held on the ground, for bench tests
        self._held = None        # attitude of the airframe in the hand (roll, pitch, yaw)
        self._held_pos = None
        if self.af.ground["type"] == "contacts":
            # standing on the contact points (the tail), lowest point just touching the ground
            self.q = vec.q_from_euler(0.0, math.radians(self.af.ground.get("start_pitch_deg", 90.0)), yaw)
            lowest = max(vec.body_to_earth(self.q, p)[2] for p in self.af.ground["contacts_m"])
            self.pos = (0.0, 0.0, -lowest)
        else:
            self.q = vec.q_from_euler(0.0, 0.0, yaw)
            self.pos = (0.0, 0.0, 0.0)
        self.on_ground = True
        self.rho = air_density(self.home_alt - self.pos[2], self.temp_offset)
        self.voltage = self._ocv()

    # ---- battery
    def _ocv(self):
        cell = 3.3 + 0.9 * max(0.0, min(1.0, self.soc))     # resting LiPo cell: 3.3 V empty .. 4.2 V full
        return self.af.battery["cells"] * cell

    # ---- forces and moments in body axes, about the CG
    def _forces(self, v_air_b):
        af = self.af
        self.airspeed = vec.norm(v_air_b)
        self.pitot = self.airspeed * pitot_factor(v_air_b)
        fx = fy = fz = mx = my = mz = 0.0

        # propellers: thrust along x, reaction torque (a prop turning clockwise seen from behind, spin +1,
        # rolls the airframe left), and the far-wake velocity increase that blows the surfaces behind them
        thrust_scale = thrust_factor(af, v_air_b[0]) * self.rho / RHO     # props push less in thin air
        inflow = max(0.0, v_air_b[0])
        wake = []
        self.current = af.battery.get("avionics_current_a", 0.0)   # FC, receiver, GPS, servos at rest
        for i, (m, u) in enumerate(zip(af.motors, self.motor_cmd)):
            t = m["thrust_max_n"] * u * u * thrust_scale
            self.motor_thrust[i] = t
            fx += t
            mx += -m.get("spin", 0) * m.get("torque_per_thrust_m", 0.0) * t
            my += m.get("z_m", 0.0) * t
            mz += -m["y_m"] * t
            self.current += m["current_max_a"] * u ** 3 * self.rho / RHO
            disc = math.pi * m["prop_diameter_m"] ** 2 / 4
            wake.append(math.sqrt(inflow * inflow + 2 * t / (self.rho * disc)) - inflow)

        # lifting surfaces, each with the air it meets
        alpha_body = math.atan2(v_air_b[2], v_air_b[0]) if self.airspeed > 0.5 else 0.0
        p, q, r = self.omega
        for s in af.surfaces:
            x, y, z = s.pos
            vx = v_air_b[0] + q * z - r * y
            vy = v_air_b[1] + r * x - p * z
            vz = v_air_b[2] + p * y - q * x
            if s.slip_motor is not None:
                vx += s.slip_factor * wake[s.slip_motor]
            vn = vy if s.vertical else vz
            v2 = vx * vx + vn * vn
            if v2 < 0.01:
                continue
            flow = math.atan2(vn, vx)
            a = flow + s.incidence
            if s.vertical:
                if s.control == "yaw":
                    a += self.rudder           # nose right: the fins push the tail left
            else:
                a -= s.downwash * max(-0.25, min(0.25, alpha_body))
                if s.control == "pitch":
                    a -= self.elevator         # nose up: the stabiliser pushes the tail down
            cl, cd = s.coefficients(a)
            qs = 0.5 * self.rho * v2 * s.area
            ft = qs * (cl * math.sin(flow) - cd * math.cos(flow))       # along x
            fn = qs * (-cl * math.cos(flow) - cd * math.sin(flow))      # along the surface normal (y or z)
            sfy, sfz = (fn, 0.0) if s.vertical else (0.0, fn)
            fx += ft
            fy += sfy
            fz += sfz
            mx += y * sfz - z * sfy
            my += z * ft - x * sfz
            mz += x * sfy - y * ft

        # fuselage, nacelles, gimbal: drag only, along each axis
        k = -0.5 * self.rho * self.airspeed
        fx += k * af.body_cda[0] * v_air_b[0]
        fy += k * af.body_cda[1] * v_air_b[1]
        fz += k * af.body_cda[2] * v_air_b[2]
        return (fx, fy, fz), (mx, my, mz)

    def _contacts(self):
        """Ground reaction at the contact points: springs with damping and friction. Returns body force, moment."""
        g = self.af.ground
        k, c, mu = g["stiffness_n_m"], g["damping_ns_m"], g["friction"]
        force, moment = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        touching = False
        for p_b in g["contacts_m"]:
            r_e = vec.body_to_earth(self.q, p_b)
            depth = self.pos[2] + r_e[2]
            if depth <= 0.0:
                continue
            touching = True
            v_p = vec.add(self.vel, vec.body_to_earth(self.q, vec.cross(self.omega, p_b)))
            normal = max(0.0, k * depth + c * v_p[2])      # v_p[2] > 0: still sinking in
            slide = math.hypot(v_p[0], v_p[1])
            grip = mu * normal / (slide + 0.05)             # Coulomb friction, smoothed near standstill
            f_b = vec.earth_to_body(self.q, (-grip * v_p[0], -grip * v_p[1], -normal))
            force = vec.add(force, f_b)
            moment = vec.add(moment, vec.cross(p_b, f_b))
        self.on_ground = touching
        return force, moment

    # ---- integration
    def step(self, dt, pwm):
        """Advance the model by dt seconds with the given servo outputs (list of PWM, channel 1 first)."""
        tail = self.af.tail
        targets = [_throttle_norm(pwm[m["channel"] - 1]) for m in self.af.motors]
        elev_target = _tail_angle(pwm[tail["pitch_channel"] - 1], tail)
        rud_target = _tail_angle(pwm[tail["yaw_channel"] - 1], tail)

        n = max(1, int(math.ceil(dt / MAX_SUBSTEP)))
        h = dt / n
        vel_start = self.vel
        for _ in range(n):
            self.motor_cmd = [_lag(c, t, self.af.motor_tau, h) for c, t in zip(self.motor_cmd, targets)]
            self.elevator = _lag(self.elevator, elev_target, tail["servo_tau_s"], h)
            self.rudder = _lag(self.rudder, rud_target, tail["servo_tau_s"], h)
            self._substep(h)
        self.time += dt

        accel_e = vec.scale(vec.sub(self.vel, vel_start), 1.0 / dt)
        self.accel_body = vec.earth_to_body(self.q, vec.sub(accel_e, (0.0, 0.0, GRAVITY)))

    def _update_air(self, h):
        self.rho = air_density(self.home_alt - self.pos[2], self.temp_offset)
        if self.turbulence <= 0.0:
            self.gust = (0.0, 0.0, 0.0)
            return
        # first-order Gauss-Markov gusts (a simple Dryden-like model), time constant = length / airspeed
        decay = math.exp(-h * max(self.airspeed, 5.0) / TURBULENCE_LENGTH_M)
        kick = self.turbulence * math.sqrt(1.0 - decay * decay)
        self.gust = tuple(g * decay + kick * self.rng.gauss(0.0, 1.0) for g in self.gust)

    def _substep(self, h):
        af = self.af
        self._update_air(h)
        v_air_b = vec.earth_to_body(self.q, vec.sub(self.vel, vec.add(self.wind, self.gust)))
        force_b, moment_b = self._forces(v_air_b)
        contacts = af.ground["type"] == "contacts"
        if contacts:
            f_c, m_c = self._contacts()
            force_b, moment_b = vec.add(force_b, f_c), vec.add(moment_b, m_c)

        accel_e = vec.add(vec.scale(vec.body_to_earth(self.q, force_b), 1.0 / af.mass), (0.0, 0.0, GRAVITY))

        if not contacts:
            # ground contact: wheels on a flat runway at down = 0
            on_ground = self.pos[2] >= 0.0 and accel_e[2] >= 0.0
            if on_ground:
                accel_e = (accel_e[0], accel_e[1], 0.0)
                normal = af.mass * (vec.body_to_earth(self.q, force_b)[2] / af.mass + GRAVITY)
                hv = (self.vel[0], self.vel[1])
                hs = math.hypot(*hv)
                if hs > 0.01:
                    fr = af.ground["rolling_friction"] * normal / af.mass
                    accel_e = (accel_e[0] - fr * hv[0] / hs, accel_e[1] - fr * hv[1] / hs, 0.0)
        self.vel = vec.add(self.vel, vec.scale(accel_e, h))
        self.pos = vec.add(self.pos, vec.scale(self.vel, h))

        # rotational dynamics with gyroscopic coupling (diagonal inertia)
        ixx, iyy, izz = af.inertia
        p, q, r = self.omega
        l, m, n = moment_b
        self.omega = (p + h * (l - (izz - iyy) * q * r) / ixx,
                      q + h * (m - (ixx - izz) * p * r) / iyy,
                      r + h * (n - (iyy - ixx) * p * q) / izz)
        self.q = vec.q_normalize(vec.add4(self.q, vec.q_mul(self.q, (0.0, *self.omega)), 0.5 * h))

        if not contacts:
            if self.pos[2] >= 0.0:
                self._ground_constraint(h)
            else:
                self.on_ground = False
        elif self.hand_tilt is not None:        # standing airframe picked up and held by hand
            self._hand_hold(h)

        # battery
        self.soc = max(0.0, self.soc - self.current * h / 3600.0 / (af.battery["capacity_mah"] / 1000.0))
        self.voltage = self._ocv() - self.current * af.battery["internal_resistance_ohm"]

    def throw(self, speed, pitch, height):
        """Hand launch: let go at height m above the ground, speed m/s along the heading, nose pitch rad up."""
        yaw = vec.q_to_euler(self.q)[2]
        self.hand_tilt, self._held = None, None
        self.q = vec.q_from_euler(0.0, pitch, yaw)
        self.omega = (0.0, 0.0, 0.0)
        self.pos = (self.pos[0], self.pos[1], -height)
        self.vel = (speed * math.cos(pitch) * math.cos(yaw), speed * math.cos(pitch) * math.sin(yaw),
                    -speed * math.sin(pitch))
        self.on_ground = False

    def _hand_hold(self, h):
        """Someone holds the airframe and tilts it by hand on the bench (wheels or standing on the tail)."""
        # rotate smoothly with matching body rates, so the gyros (and the EKF) see the motion; the hand
        # keeps its own attitude and position, so nothing the integrator did in between leaks into the sensors
        if self._held is None:
            self._held = vec.q_to_euler(self.q)
            self._held_pos = self.pos
        h_roll, h_pitch, h_yaw = self._held
        step = HAND_TILT_RATE * h
        new_roll = h_roll + max(-step, min(step, self.hand_tilt[0] - h_roll))
        new_pitch = h_pitch + max(-step, min(step, self.hand_tilt[1] - h_pitch))
        self._held = (new_roll, new_pitch, h_yaw)
        self.q = vec.q_from_euler(new_roll, new_pitch, h_yaw)
        self.omega = ((new_roll - h_roll) / h, (new_pitch - h_pitch) / h, 0.0)
        self.vel = (0.0, 0.0, 0.0)
        self.pos = self._held_pos
        self.on_ground = True
        wheels = self.af.ground["type"] != "contacts"
        if wheels and self.hand_tilt == (0.0, 0.0) and abs(new_roll) < 1e-3 and abs(new_pitch) < 1e-3:
            self.hand_tilt = None               # released level: back on the wheels, at rest
            self._held = None
            self.q = vec.q_from_euler(0.0, 0.0, h_yaw)
            self.omega = (0.0, 0.0, 0.0)

    def _ground_constraint(self, h):
        """Keep the airframe on its wheels: no sinking, wings level, no sideways slip, nose not below level."""
        self.on_ground = True
        self.pos = (self.pos[0], self.pos[1], 0.0)
        self.vel = (self.vel[0], self.vel[1], min(0.0, self.vel[2]))
        if self.hand_tilt is not None:
            self._hand_hold(h)
            return
        roll, pitch, yaw = vec.q_to_euler(self.q)
        p, q, r = self.omega
        if pitch < 0.0:
            pitch, q = 0.0, max(0.0, q)
        r *= max(0.0, 1.0 - self.af.ground["yaw_damping"] * h)
        self.q = vec.q_from_euler(0.0, pitch, yaw)
        self.omega = (0.0, q, r)
        # wheels roll along the heading: drop the sideways component of the ground speed
        c, s = math.cos(yaw), math.sin(yaw)
        along = self.vel[0] * c + self.vel[1] * s
        self.vel = (along * c, along * s, self.vel[2])

    # ---- sensor frame for the SITL JSON interface
    def json_state(self):
        return {
            "timestamp": self.time,
            "imu": {"gyro": list(self.omega), "accel_body": list(self.accel_body)},
            "position": list(self.pos),
            "velocity": list(self.vel),
            "quaternion": list(self.q),
            # SITL treats this as true airspeed and derives the pitot reading with the standard atmosphere;
            # scale it so that reading matches the real dynamic pressure on a non-standard day
            "airspeed": self.pitot * math.sqrt(self.rho / air_density(self.home_alt - self.pos[2])),
            "battery": {"voltage": self.voltage, "current": self.current},
        }
