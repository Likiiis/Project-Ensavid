import math
import os
import struct

from ensavid import ROOT
from ensavid.sim import vec
from ensavid.sim.backend import MAGIC_16, parse_servo_packet
from ensavid.sim.model import GRAVITY, Aircraft, Airframe

AF = Airframe.load(os.path.join(ROOT, "sim", "airframe.json"))
IDLE = [1100, 1100, 1100, 1100, 1500, 1500] + [0] * 10


def run(ac, pwm, seconds, dt=0.02):
    for _ in range(int(seconds / dt)):
        ac.step(dt, pwm)


def trim(v=18.0):
    """Level flight from the aero report: (alpha rad, servo outputs holding it)."""
    from ensavid.sim import aero as A
    lf = A.level_flight(AF, v)
    elev = 1500 + math.radians(lf["elevator_deg"]) / AF.tail["pitch_max_rad"] * 400
    thr = 1100 + 800 * lf["throttle"]
    return math.radians(lf["alpha_deg"]), [int(thr)] * 2 + [0, 0, int(round(elev)), 1500] + [0] * 10


def airborne(v=18.0):
    """Trimmed level flight 100 m up."""
    alpha, pwm = trim(v)
    ac = Aircraft(AF)
    ac.pos, ac.vel, ac.q = (0.0, 0.0, -100.0), (v, 0.0, 0.0), vec.q_from_euler(0.0, alpha, 0.0)
    ac.motor_cmd = [(pwm[0] - 1100) / 800.0] * 2
    ac.elevator = (pwm[4] - 1500) / 400.0 * AF.tail["pitch_max_rad"]
    ac.on_ground = False
    return ac, pwm


def with_pwm(pwm, **changes):
    out = list(pwm)
    for name, value in changes.items():
        out[{"left": 0, "right": 1, "pitch": 4, "yaw": 5}[name]] = value
    return out


def test_at_rest_accelerometer_reads_minus_g():
    ac = Aircraft(AF)
    run(ac, IDLE, 1)
    assert ac.pos == (0.0, 0.0, 0.0)
    assert abs(ac.accel_body[2] + GRAVITY) < 1e-6 and abs(ac.accel_body[0]) < 1e-6


def test_trimmed_flight_holds():
    ac, pwm = airborne()
    run(ac, pwm, 3)
    roll, pitch, yaw = vec.q_to_euler(ac.q)
    assert abs(ac.pos[2] + 100) < 5 and 15 < ac.airspeed < 21
    assert abs(roll) < 0.01 and abs(yaw) < 0.01


def test_takes_off_from_the_runway_with_the_nose_held_up():
    ac = Aircraft(AF)
    for _ in range(int(8 / 0.02)):
        _, pitch, _ = vec.q_to_euler(ac.q)
        elev = max(-1.0, min(1.0, 3.0 * (math.radians(10) - pitch) - 0.5 * ac.omega[1]))
        ac.step(0.02, [1900, 1900, 0, 0, int(1500 + 400 * elev), 1500] + [0] * 10)
    assert not ac.on_ground and -ac.pos[2] > 5 and ac.airspeed > 10


def test_right_rudder_yaws_right_and_rolls_through_the_yaw_rate():
    ac, pwm = airborne()
    r0, _, y0 = vec.q_to_euler(ac.q)
    run(ac, with_pwm(pwm, yaw=1800), 1.5)
    r1, _, y1 = vec.q_to_euler(ac.q)
    assert y1 - y0 > math.radians(10)   # nose right
    assert r1 > math.radians(2)         # no dihedral: only the faster outer wing in the turn rolls it


def test_elevator_up_pitches_up():
    a, pa = airborne()
    b, pb = airborne()
    run(a, with_pwm(pa, pitch=pa[4] + 200), 0.5)
    run(b, pb, 0.5)
    assert vec.q_to_euler(a.q)[1] > vec.q_to_euler(b.q)[1]


def test_servo_packet_parsing():
    pwm = list(range(1000, 1016))
    data = struct.pack("<HHI16H", MAGIC_16, 400, 7, *pwm)
    assert parse_servo_packet(data) == (400, 7, pwm)
    assert parse_servo_packet(b"\x00" * 40) is None


def test_hand_tilt_rotates_with_gyro_rates_and_releases():
    ac = Aircraft(AF)
    ac.hand_tilt = (math.radians(-20), 0.0)
    peak = 0.0
    for _ in range(50):
        ac.step(0.02, IDLE)
        peak = max(peak, abs(ac.omega[0]))
    assert abs(math.degrees(vec.q_to_euler(ac.q)[0]) + 20) < 0.5
    assert peak > 0.5                                   # the gyros saw the rotation
    run(ac, IDLE, 0.5)
    assert max(abs(w) for w in ac.omega) < 1e-6         # held still: the gyros read zero
    ac.hand_tilt = (0.0, 0.0)
    run(ac, IDLE, 1)
    assert ac.hand_tilt is None and abs(vec.q_to_euler(ac.q)[0]) < 1e-3   # back on its wheels
    run(ac, IDLE, 1)
    assert max(abs(a) for a in vec.q_to_euler(ac.q)[:2]) < 1e-3 and max(abs(w) for w in ac.omega) < 1e-6


def test_left_motor_faster_rolls_right_through_slipstream_and_torque():
    ac, pwm = airborne()
    r0, _, y0 = vec.q_to_euler(ac.q)
    run(ac, with_pwm(pwm, left=pwm[0] + 200, right=pwm[1] - 200), 1.0)
    r1, _, y1 = vec.q_to_euler(ac.q)
    assert r1 - r0 > math.radians(5)        # more lift behind the left prop, reaction torque of the CCW left prop
    assert y1 - y0 > math.radians(3)


def test_prop_reaction_torque_direction():
    import copy
    cfg = copy.deepcopy(AF)
    cfg.motors = [dict(AF.motors[0], y_m=0.0, spin=1)]      # one centred prop turning clockwise seen from behind
    cfg.surfaces = []
    ac = Aircraft(cfg)
    ac.motor_cmd = [0.8]
    _, moment = ac._forces((0.0, 0.0, 0.0))
    assert moment[0] < 0                                    # the airframe rolls left, against the prop


def test_standard_atmosphere_density():
    from ensavid.sim.model import air_density
    assert abs(air_density(0.0) - 1.225) < 0.001
    assert abs(air_density(584.0) - 1.157) < 0.003            # ArduPilot SITL home (CMAC)
    assert air_density(200.0, temp_offset_c=17.0) < air_density(200.0) < air_density(200.0, temp_offset_c=-25.0)


def test_pitot_reading_matches_dynamic_pressure_on_a_hot_day():
    from ensavid.sim.model import RHO, air_density
    for temp in (0.0, 20.0):
        ac, pwm = airborne()
        ac.home_alt, ac.temp_offset = 300.0, temp
        run(ac, pwm, 1)
        sent = ac.json_state()["airspeed"]
        alt = 300.0 - ac.pos[2]
        eas_sitl = sent * math.sqrt(air_density(alt) / RHO)         # what SITL turns it into (standard atmosphere)
        eas_true = ac.pitot * math.sqrt(ac.rho / RHO)               # what the real pitot would measure
        assert abs(eas_sitl - eas_true) < 1e-6


def test_pitot_reads_only_air_from_the_nose():
    from ensavid.sim.model import pitot_factor
    assert pitot_factor((20.0, 0.0, 3.0)) == 1.0                     # cruise, a few degrees of alpha
    assert pitot_factor((0.0, 0.0, 5.0)) < 1e-9                      # hover: air from below the nose
    assert pitot_factor((-5.0, 0.0, 0.0)) == 0.0                     # flying backwards
    assert 0.0 < pitot_factor((10.0, 0.0, 10.0)) < 1.0               # 45 deg off the nose: reads low


def test_turbulence_has_the_requested_strength():
    ac = Aircraft(AF)
    ac.turbulence, ac.airspeed = 2.0, 20.0          # correlation time 100 m / 20 m/s = 5 s
    gusts = []
    for i in range(200000):                         # 500 s of air in 2.5 ms steps
        ac._update_air(0.0025)
        if i % 40 == 0:
            gusts.append(ac.gust)
    for axis in range(3):
        values = [g[axis] for g in gusts[400:]]
        std = math.sqrt(sum(x * x for x in values) / len(values))
        assert 1.6 < std < 2.4, (axis, std)


def tailsitter():
    import copy
    cfg = copy.deepcopy(AF)
    cfg.ground = dict(AF.ground, type="contacts")
    return cfg


def test_stands_on_its_tail():
    ac = Aircraft(tailsitter())
    run(ac, IDLE, 3)
    roll, pitch, _ = vec.q_to_euler(ac.q)
    assert ac.on_ground
    assert 88 < math.degrees(pitch) <= 90                   # nose up
    assert abs(vec.norm(ac.vel)) < 0.01 and abs(ac.accel_body[0] - GRAVITY) < 0.3   # at rest the IMU feels g along the nose


def test_lifts_off_vertically_and_the_tail_steers_in_the_slipstream():
    ac = Aircraft(tailsitter())
    run(ac, [1880, 1880, 0, 0, 1500, 1500] + [0] * 10, 1.0)
    assert not ac.on_ground and -ac.pos[2] > 1.0              # climbing straight up on the props
    for channel, axis in ((4, 1), (5, 2)):                   # tail pitch -> pitch rate, tail yaw -> yaw rate
        a = Aircraft(tailsitter())
        b = Aircraft(tailsitter())
        hover = [1760, 1760, 0, 0, 1500, 1500] + [0] * 10
        run(a, hover, 0.8)
        run(b, hover, 0.8)
        deflect = list(hover)
        deflect[channel] = 1900
        run(a, deflect, 0.3)
        run(b, hover, 0.3)
        assert a.omega[axis] - b.omega[axis] > 0.5, (channel, a.omega, b.omega)


def test_hover_needs_less_than_full_throttle():
    """Thrust/weight of the required motors: hover with the throttle well below the top."""
    weight = AF.mass * GRAVITY
    hover = math.sqrt(weight / sum(m["thrust_max_n"] for m in AF.motors))
    assert hover < 0.85
