"""6-DOF flight model of the Ensavid airframe.

No ailerons: an all-moving tail rotated on two axes (pitch, yaw) and two tractor motors, one on
each side. Left/right thrust difference makes yaw. Roll comes from the sideslip-to-roll coupling
(cl_beta, i.e. dihedral), which the autopilot relies on with RUDDER_ONLY, and from the motors
themselves: each propeller blows the wing section behind it (slipstream lift) and pushes back on the
airframe with its reaction torque, so a thrust difference also rolls the aircraft.
"""
import json
import math
import random

from . import vec

GRAVITY = 9.80665
RHO = 1.225                # sea-level standard density: reference for equivalent airspeed (EAS)
TURBULENCE_LENGTH_M = 100.0   # gust correlation length near the ground


def air_density(alt_amsl, temp_offset_c=0.0):
    """Air density (kg/m3): standard atmosphere pressure at this altitude, temperature shifted by temp_offset_c."""
    t_std = 288.15 - 0.0065 * alt_amsl
    pressure = 101325.0 * (t_std / 288.15) ** 5.25588
    return pressure / (287.053 * (t_std + temp_offset_c))
MAX_SUBSTEP = 0.0025
HAND_TILT_RATE = math.radians(60)   # rad/s, bench tilt by hand


class Airframe:
    def __init__(self, cfg):
        self.mass = cfg["mass_kg"]
        i = cfg["inertia_kgm2"]
        self.inertia = (i["ixx"], i["iyy"], i["izz"])
        w = cfg["wing"]
        self.area, self.span, self.chord = w["area_m2"], w["span_m"], w["chord_m"]
        self.k_induced = 1.0 / (math.pi * w["oswald"] * self.span ** 2 / self.area)
        self.aero = cfg["aero"]
        self.tail = cfg["tail"]
        self.motors = cfg["motors"]
        self.motor_tau = cfg["motor_tau_s"]
        self.prop_pitch_speed = cfg["prop_pitch_speed_ms"]
        self.battery = cfg["battery"]
        self.ground = cfg["ground"]
        self.slipstream = cfg.get("slipstream", {"factor": 0.0})

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(json.load(f))


def wing_coefficients(af, alpha):
    """Lift and drag coefficient at angle of attack alpha (rad): linear lift blended into a flat plate past the stall."""
    a = af.aero
    cl_lin = a["cl0"] + a["cl_alpha"] * alpha
    m, a0 = a["stall_sharpness"], a["alpha_stall_rad"]
    e1, e2 = math.exp(-m * (alpha - a0)), math.exp(m * (alpha + a0))
    sigma = (1 + e1 + e2) / ((1 + e1) * (1 + e2))
    cl_plate = 2 * math.copysign(1.0, alpha) * math.sin(alpha) ** 2 * math.cos(alpha)
    cl = (1 - sigma) * cl_lin + sigma * cl_plate
    cd = a["cd0"] + af.k_induced * cl_lin ** 2 + sigma * 1.2 * math.sin(alpha) ** 2
    return cl, cd


def thrust_factor(af, airspeed):
    """Fraction of the static thrust left at this forward airspeed (zero at the propeller pitch speed)."""
    return max(0.0, 1.0 - max(0.0, airspeed) / af.prop_pitch_speed)


def _servo_norm(pwm):
    if not pwm:
        return 0.0
    return max(-1.0, min(1.0, (pwm - 1500) / 500.0))


def _throttle_norm(pwm):
    if not pwm:
        return 0.0
    return max(0.0, min(1.0, (pwm - 1000) / 1000.0))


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
        self.pos = (0.0, 0.0, 0.0)
        self.vel = (0.0, 0.0, 0.0)
        self.q = vec.q_from_euler(0.0, 0.0, yaw)
        self.omega = (0.0, 0.0, 0.0)
        self.motor_cmd = [0.0] * len(self.af.motors)
        self.elevator = 0.0
        self.rudder = 0.0
        self.wind = (0.0, 0.0, 0.0)
        self.gust = (0.0, 0.0, 0.0)
        self.rho = air_density(self.home_alt, self.temp_offset)
        self.soc = 1.0
        self.current = 0.0
        self.voltage = self._ocv()
        self.accel_body = (0.0, 0.0, -GRAVITY)
        self.airspeed = 0.0
        self.on_ground = True
        self.hand_tilt = None    # (roll, pitch) in rad while held on the ground, for bench tests

    # ---- battery
    def _ocv(self):
        cell = 3.3 + 0.9 * max(0.0, min(1.0, self.soc))     # resting LiPo cell: 3.3 V empty .. 4.2 V full
        return self.af.battery["cells"] * cell

    # ---- forces and moments in body frame
    def _aero(self, v_air_b):
        a, af = self.af.aero, self.af
        u, v, w = v_air_b
        speed = vec.norm(v_air_b)
        if speed < 0.5:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), speed
        alpha = math.atan2(w, u)
        beta = math.asin(max(-1.0, min(1.0, v / speed)))
        p, q, r = self.omega
        ph, qh, rh = p * af.span / (2 * speed), q * af.chord / (2 * speed), r * af.span / (2 * speed)

        cl, cd = wing_coefficients(af, alpha)
        cy = a["cy_beta"] * beta + a["cy_dr"] * self.rudder
        c_roll = a["cl_beta"] * beta + a["cl_p"] * ph + a["cl_r"] * rh + a["cl_dr"] * self.rudder
        c_pitch = a["cm0"] + a["cm_alpha"] * alpha + a["cm_q"] * qh + a["cm_de"] * self.elevator
        c_yaw = a["cn_beta"] * beta + a["cn_p"] * ph + a["cn_r"] * rh + a["cn_dr"] * self.rudder

        qs = 0.5 * self.rho * speed * speed * af.area
        force = (qs * (-cd * math.cos(alpha) + cl * math.sin(alpha)),
                 qs * cy,
                 qs * (-cd * math.sin(alpha) - cl * math.cos(alpha)))
        moment = (qs * af.span * c_roll, qs * af.chord * c_pitch, qs * af.span * c_yaw)
        return force, moment, speed

    def _thrust(self, v_air_b):
        fx = mx = my = mz = 0.0
        current = 0.0
        speed_factor = thrust_factor(self.af, v_air_b[0]) * self.rho / RHO   # props push less in thin air
        self.motor_thrust = []
        for m, u in zip(self.af.motors, self.motor_cmd):
            t = m["thrust_max_n"] * m.get("efficiency", 1.0) * u * u * speed_factor
            self.motor_thrust.append(t)
            fx += t
            # reaction torque: a prop turning clockwise seen from behind (spin +1) rolls the airframe left
            mx += -m.get("spin", 0) * m.get("torque_per_thrust_m", 0.0) * t
            my += m.get("z_m", 0.0) * t
            mz += -m["y_m"] * t
            current += m["current_max_a"] * u ** 3 * self.rho / RHO
        return (fx, 0.0, 0.0), (mx, my, mz), current

    def _slipstream(self, v_air_b):
        """Extra lift and drag of the wing sections in each propeller's slipstream (momentum theory)."""
        k = self.af.slipstream.get("factor", 0.0)
        if k <= 0.0:
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        u, _, w = v_air_b
        speed = max(0.0, u)
        alpha = math.atan2(w, u) if vec.norm(v_air_b) > 0.5 else 0.0
        cl, _ = wing_coefficients(self.af, alpha)
        cd = self.af.slipstream.get("cd", 0.0)
        fx = fz = mx = mz = 0.0
        for m, t in zip(self.af.motors, self.motor_thrust):
            span = m.get("blown_span_m", 0.0)
            if span <= 0.0 or t <= 0.0:
                continue
            disc = math.pi * m["prop_diameter_m"] ** 2 / 4
            far = math.sqrt(speed * speed + 2 * t / (self.rho * disc))  # fully developed slipstream
            v_wing = speed + k * (far - speed)                          # not yet fully accelerated at the wing
            dq = 0.5 * self.rho * (v_wing * v_wing - speed * speed)
            area = span * self.af.chord
            lift, drag = dq * area * cl, dq * area * cd
            fx -= drag
            fz -= lift
            mx += -m["y_m"] * lift          # more lift on the left wing (y < 0) rolls right
            mz += m["y_m"] * drag
        return (fx, 0.0, fz), (mx, 0.0, mz)

    # ---- integration
    def step(self, dt, pwm):
        """Advance the model by dt seconds with the given servo outputs (list of PWM, channel 1 first)."""
        tail = self.af.tail
        targets = [_throttle_norm(pwm[m["channel"] - 1]) for m in self.af.motors]
        elev_target = _servo_norm(pwm[tail["pitch_channel"] - 1]) * tail["pitch_max_rad"]
        rud_target = _servo_norm(pwm[tail["yaw_channel"] - 1]) * tail["yaw_max_rad"]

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
        f_aero, m_aero, self.airspeed = self._aero(v_air_b)
        f_thr, m_thr, self.current = self._thrust(v_air_b)
        f_slip, m_slip = self._slipstream(v_air_b)
        force_b = vec.add(vec.add(f_aero, f_thr), f_slip)
        moment_b = vec.add(vec.add(m_aero, m_thr), m_slip)

        accel_e = vec.add(vec.scale(vec.body_to_earth(self.q, force_b), 1.0 / af.mass), (0.0, 0.0, GRAVITY))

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

        if self.pos[2] >= 0.0:
            self._ground_constraint(h)
        else:
            self.on_ground = False

        # battery
        self.soc = max(0.0, self.soc - self.current * h / 3600.0 / (af.battery["capacity_mah"] / 1000.0))
        self.voltage = self._ocv() - self.current * af.battery["internal_resistance_ohm"]

    def _ground_constraint(self, h):
        """Keep the airframe on its wheels: no sinking, wings level, no sideways slip, nose not below level."""
        self.on_ground = True
        self.pos = (self.pos[0], self.pos[1], 0.0)
        self.vel = (self.vel[0], self.vel[1], min(0.0, self.vel[2]))
        roll, pitch, yaw = vec.q_to_euler(self.q)
        p, q, r = self.omega
        if self.hand_tilt is not None:          # someone tilts the airframe by hand on the bench
            # rotate smoothly with matching body rates, so the gyros (and the EKF) see the motion
            step = HAND_TILT_RATE * h
            new_roll = roll + max(-step, min(step, self.hand_tilt[0] - roll))
            new_pitch = pitch + max(-step, min(step, self.hand_tilt[1] - pitch))
            self.q = vec.q_from_euler(new_roll, new_pitch, yaw)
            self.omega = ((new_roll - roll) / h, (new_pitch - pitch) / h, 0.0)
            self.vel = (0.0, 0.0, 0.0)
            if self.hand_tilt == (0.0, 0.0) and abs(new_roll) < 1e-3 and abs(new_pitch) < 1e-3:
                self.hand_tilt = None           # released level: back on the wheels
            return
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
            "airspeed": self.airspeed * math.sqrt(self.rho / air_density(self.home_alt - self.pos[2])),
            "battery": {"voltage": self.voltage, "current": self.current},
        }
