"""Find AHRS_ORIENTATION from gravity: the airframe lying level as in flight, then standing on its tail.

The accelerometer (RAW_IMU, already rotated by the current AHRS_ORIENTATION) gives the gravity direction in the
board frame for both poses. Level means the body down axis, standing on the tail the body forward axis (the nose
points up), so the two poses fix the whole board-to-body rotation. It is matched against ArduPilot's rotations.
"""
import math
import time

# ArduPilot Vector3::rotate() as matrices (body = M * board), generated from libraries/AP_Math/vector3.cpp (4.7.1)
ROTATIONS = {
    0: ('NONE', ((1, 0, 0), (0, 1, 0), (0, 0, 1))),
    1: ('YAW_45', ((0.7071, -0.7071, 0.0), (0.7071, 0.7071, 0.0), (0, 0, 1))),
    2: ('YAW_90', ((0, -1, 0), (1, 0, 0), (0, 0, 1))),
    3: ('YAW_135', ((-0.7071, -0.7071, -0.0), (0.7071, -0.7071, 0.0), (0, 0, 1))),
    4: ('YAW_180', ((-1, 0, 0), (0, -1, 0), (0, 0, 1))),
    5: ('YAW_225', ((-0.7071, 0.7071, 0.0), (-0.7071, -0.7071, -0.0), (0, 0, 1))),
    6: ('YAW_270', ((0, 1, 0), (-1, 0, 0), (0, 0, 1))),
    7: ('YAW_315', ((0.7071, 0.7071, 0.0), (-0.7071, 0.7071, 0.0), (0, 0, 1))),
    8: ('ROLL_180', ((1, 0, 0), (0, -1, 0), (0, 0, -1))),
    9: ('ROLL_180_YAW_45', ((0.7071, 0.7071, 0.0), (0.7071, -0.7071, 0.0), (0, 0, -1))),
    10: ('ROLL_180_YAW_90', ((0, 1, 0), (1, 0, 0), (0, 0, -1))),
    11: ('ROLL_180_YAW_135', ((-0.7071, 0.7071, 0.0), (0.7071, 0.7071, 0.0), (0, 0, -1))),
    12: ('PITCH_180', ((-1, 0, 0), (0, 1, 0), (0, 0, -1))),
    13: ('ROLL_180_YAW_225', ((-0.7071, -0.7071, -0.0), (-0.7071, 0.7071, 0.0), (0, 0, -1))),
    14: ('ROLL_180_YAW_270', ((0, -1, 0), (-1, 0, 0), (0, 0, -1))),
    15: ('ROLL_180_YAW_315', ((0.7071, -0.7071, 0.0), (-0.7071, -0.7071, -0.0), (0, 0, -1))),
    16: ('ROLL_90', ((1, 0, 0), (0, 0, -1), (0, 1, 0))),
    17: ('ROLL_90_YAW_45', ((0.7071, 0.0, 0.7071), (0.7071, 0.0, -0.7071), (0, 1, 0))),
    18: ('ROLL_90_YAW_90', ((0, 0, 1), (1, 0, 0), (0, 1, 0))),
    19: ('ROLL_90_YAW_135', ((-0.7071, -0.0, 0.7071), (0.7071, 0.0, 0.7071), (0, 1, 0))),
    20: ('ROLL_270', ((1, 0, 0), (0, 0, 1), (0, -1, 0))),
    21: ('ROLL_270_YAW_45', ((0.7071, 0.0, -0.7071), (0.7071, 0.0, 0.7071), (0, -1, 0))),
    22: ('ROLL_270_YAW_90', ((0, 0, -1), (1, 0, 0), (0, -1, 0))),
    23: ('ROLL_270_YAW_135', ((-0.7071, -0.0, -0.7071), (0.7071, 0.0, -0.7071), (0, -1, 0))),
    24: ('PITCH_90', ((0, 0, 1), (0, 1, 0), (-1, 0, 0))),
    25: ('PITCH_270', ((0, 0, -1), (0, 1, 0), (1, 0, 0))),
    26: ('PITCH_180_YAW_90', ((0, -1, 0), (-1, 0, 0), (0, 0, -1))),
    27: ('PITCH_180_YAW_270', ((0, 1, 0), (1, 0, 0), (0, 0, -1))),
    28: ('ROLL_90_PITCH_90', ((0, 1, 0), (0, 0, -1), (-1, 0, 0))),
    29: ('ROLL_180_PITCH_90', ((0, 0, -1), (0, -1, 0), (-1, 0, 0))),
    30: ('ROLL_270_PITCH_90', ((0, -1, 0), (0, 0, 1), (-1, 0, 0))),
    31: ('ROLL_90_PITCH_180', ((-1, 0, 0), (0, 0, -1), (0, -1, 0))),
    32: ('ROLL_270_PITCH_180', ((-1, 0, 0), (0, 0, 1), (0, 1, 0))),
    33: ('ROLL_90_PITCH_270', ((0, -1, 0), (0, 0, -1), (1, 0, 0))),
    34: ('ROLL_180_PITCH_270', ((0, 0, 1), (0, -1, 0), (1, 0, 0))),
    35: ('ROLL_270_PITCH_270', ((0, 1, 0), (0, 0, 1), (1, 0, 0))),
    36: ('ROLL_90_PITCH_180_YAW_90', ((0, 0, 1), (-1, 0, 0), (0, -1, 0))),
    37: ('ROLL_90_YAW_270', ((0, 0, -1), (-1, 0, 0), (0, 1, 0))),
}
MIN_MATCH = 0.95       # cosine between the measured and the expected gravity direction, both poses


def _mul(m, v):
    return tuple(sum(m[r][c] * v[c] for c in range(3)) for r in range(3))


def _mul_t(m, v):      # transpose: undo a rotation
    return tuple(sum(m[c][r] * v[c] for c in range(3)) for r in range(3))


def _unit(v):
    n = math.sqrt(sum(a * a for a in v))
    return tuple(a / n for a in v) if n > 0 else v


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def best_rotation(level_board, stand_board):
    """(rotation id, name, worst cosine) for accelerometer vectors in the board frame. At rest the accelerometer
    reads 'up': level -> body (0, 0, -1), standing on the tail -> body (1, 0, 0)."""
    level, stand = _unit(level_board), _unit(stand_board)
    best = None
    for rid, (name, m) in ROTATIONS.items():
        score = min(_dot(_mul(m, level), (0, 0, -1)), _dot(_mul(m, stand), (1, 0, 0)))
        if best is None or score > best[2]:
            best = (rid, name, score)
    return best


def _average_accel(v, seconds=2.0):
    total, n, end = [0.0, 0.0, 0.0], 0, time.time() + seconds
    while time.time() < end:
        msg = v.wait_for("RAW_IMU", 0.5)
        if msg is not None:
            total = [total[0] + msg.xacc, total[1] + msg.yacc, total[2] + msg.zacc]
            n += 1
    return tuple(t / n for t in total) if n else None


def run(v, ask=input, say=print):
    current = int(v.get_param("AHRS_ORIENTATION") or 0)
    if current not in ROTATIONS:
        return False, ["AHRS_ORIENTATION is %d, not one of the 90/45 degree rotations this tool knows" % current]
    m = ROTATIONS[current][1]
    poses = []
    for text in ("lay the airframe LEVEL as in flight (wings level, nose level) and keep it still",
                 "stand the airframe on its TAIL (nose straight up) and keep it still"):
        ask("  -> %s, then press Enter " % text)
        accel = _average_accel(v)
        if accel is None:
            return False, ["no RAW_IMU from the FC"]
        poses.append(_mul_t(m, accel))
        say("     accelerometer (board frame) %+.0f %+.0f %+.0f mg" % poses[-1])
    rid, name, score = best_rotation(*poses)
    lines = ["current AHRS_ORIENTATION %d (%s)" % (current, ROTATIONS[current][0])]
    if score < MIN_MATCH:
        lines.append("no rotation matches well (best %d %s, match %.2f): were both poses held still and square? "
                     "Try again" % (rid, name, score))
        return False, lines
    if rid == current:
        lines.append("AHRS_ORIENTATION is right (match %.2f): nothing to change" % score)
        return True, lines
    lines.append("the board needs AHRS_ORIENTATION %d (%s), match %.2f:" % (rid, name, score))
    lines.append("  python -m ensavid.gcs.cli --link usb params set AHRS_ORIENTATION %d" % rid)
    lines.append("then reboot the FC and redo the accelerometer calibration and Level Horizon (and the compass) in QGC")
    return True, lines
