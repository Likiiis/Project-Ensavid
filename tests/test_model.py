import math
import os
import struct

from ensavid import ROOT
from ensavid.sim import vec
from ensavid.sim.backend import MAGIC_16, parse_servo_packet
from ensavid.sim.model import GRAVITY, Aircraft, Airframe

AF = Airframe.load(os.path.join(ROOT, "sim", "airframe.json"))
IDLE = [1000, 1000, 1000, 1000, 1500, 1500] + [0] * 10


def run(ac, pwm, seconds, dt=0.02):
    for _ in range(int(seconds / dt)):
        ac.step(dt, pwm)


def airborne():
    ac = Aircraft(AF)
    run(ac, [2000] * 2 + [0] * 2 + [1500, 1500] + [0] * 10, 8)
    assert not ac.on_ground
    return ac


def test_at_rest_accelerometer_reads_minus_g():
    ac = Aircraft(AF)
    run(ac, IDLE, 1)
    assert ac.pos == (0.0, 0.0, 0.0)
    assert abs(ac.accel_body[2] + GRAVITY) < 1e-6 and abs(ac.accel_body[0]) < 1e-6


def test_full_throttle_takes_off():
    ac = airborne()
    assert -ac.pos[2] > 5 and ac.airspeed > 10


def test_right_rudder_yaws_and_rolls_right():
    ac = airborne()
    r0, _, y0 = vec.q_to_euler(ac.q)
    run(ac, [1600] * 2 + [0] * 2 + [1500, 1800] + [0] * 10, 1.5)
    r1, _, y1 = vec.q_to_euler(ac.q)
    assert y1 - y0 > math.radians(10)   # nose right
    assert r1 > math.radians(10)        # roll follows through the dihedral effect


def test_left_motor_stronger_yaw_right():
    ac = airborne()
    _, _, y0 = vec.q_to_euler(ac.q)
    run(ac, [1900, 1400, 0, 0, 1500, 1500] + [0] * 10, 1.0)
    _, _, y1 = vec.q_to_euler(ac.q)
    assert y1 - y0 > math.radians(3)


def test_elevator_up_pitches_up():
    a, b = airborne(), airborne()
    run(a, [1700] * 2 + [0] * 2 + [1800, 1500] + [0] * 10, 0.5)
    run(b, [1700] * 2 + [0] * 2 + [1500, 1500] + [0] * 10, 0.5)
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
    ac.hand_tilt = (0.0, 0.0)
    run(ac, IDLE, 1)
    assert ac.hand_tilt is None and abs(vec.q_to_euler(ac.q)[0]) < 1e-3
    run(ac, [2000] * 2 + [0] * 2 + [1500, 1500] + [0] * 10, 6)    # can still take off afterwards
    assert not ac.on_ground


def test_left_motor_faster_rolls_right_through_slipstream_and_torque():
    ac = airborne()
    r0, _, y0 = vec.q_to_euler(ac.q)
    run(ac, [1850, 1450, 0, 0, 1500, 1500] + [0] * 10, 1.0)
    r1, _, y1 = vec.q_to_euler(ac.q)
    assert r1 - r0 > math.radians(5)        # more lift behind the left prop, reaction torque of the CCW left prop
    assert y1 - y0 > math.radians(3)


def test_prop_reaction_torque_direction():
    import copy
    cfg = copy.deepcopy(AF)
    cfg.motors = [dict(AF.motors[0], y_m=0.0, spin=1)]      # one centred prop turning clockwise seen from behind
    ac = Aircraft(cfg)
    ac.motor_cmd = [0.8]
    _, moment, _ = ac._thrust((0.0, 0.0, 0.0))
    assert moment[0] < 0                                    # the airframe rolls left, against the prop
