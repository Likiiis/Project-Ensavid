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


STILL_WINDOW_S = 1.0       # the accelerometer must stay within STILL_SPREAD_MG on every axis for this long
STILL_SPREAD_MG = 40
STILL_TIMEOUT_S = 20.0
G_TOLERANCE = 0.1          # a still reading is 1 g within 10 %
SQUARE_TOLERANCE_DEG = 10  # the two poses are 90 deg apart within this


def from_euler(roll, pitch, yaw):
    """ArduPilot Matrix3::from_euler (radians): the matrix of a custom rotation (CUST_ROTn_*), body = M * board."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return ((cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy),
            (cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy),
            (-sp, sr * cp, cr * cp))


def to_euler(m):
    """(roll, pitch, yaw) in degrees, ArduPilot Matrix3::to_euler."""
    pitch = -math.asin(max(-1.0, min(1.0, m[2][0])))
    return (math.degrees(math.atan2(m[2][1], m[2][2])), math.degrees(pitch), math.degrees(math.atan2(m[1][0], m[0][0])))


def board_to_body(level_board, stand_board):
    """Exact rotation (body = M * board) from the two poses, and the angle between them in degrees (90 when square)."""
    up_level, up_stand = _unit(level_board), _unit(stand_board)
    angle = math.degrees(math.acos(max(-1.0, min(1.0, _dot(up_level, up_stand)))))
    z = tuple(-a for a in up_level)                       # body down, in board coordinates
    x = _unit(tuple(a - _dot(up_stand, z) * b for a, b in zip(up_stand, z)))   # body forward (nose), square to z
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    return (x, y, z), angle


def _still_accel(v, say):
    """Wait until the airframe is still, then average the accelerometer for STILL_WINDOW_S. Returns (x, y, z) mg."""
    window, end = [], time.time() + STILL_TIMEOUT_S
    while time.time() < end:
        msg = v.wait_for("RAW_IMU", 0.5)
        if msg is None:
            continue
        now = time.time()
        window = [w for w in window if now - w[0] <= STILL_WINDOW_S] + [(now, (msg.xacc, msg.yacc, msg.zacc))]
        if now - window[0][0] < STILL_WINDOW_S * 0.9 or len(window) < 5:
            continue
        axes = list(zip(*(w[1] for w in window)))
        if all(max(a) - min(a) <= STILL_SPREAD_MG for a in axes):
            mean = tuple(sum(a) / len(a) for a in axes)
            g = math.sqrt(sum(a * a for a in mean)) / 1000.0
            if abs(g - 1.0) <= G_TOLERANCE:
                return mean
            say("     still, but %.2f g instead of 1 g: is the accelerometer calibrated?" % g)
            return mean
    return None


def run(v, ask=input, say=print):
    current = int(v.get_param("AHRS_ORIENTATION") or 0)
    if current in ROTATIONS:
        m = ROTATIONS[current][1]
    elif current == 101:
        m = from_euler(*(math.radians(v.get_param("CUST_ROT1_%s" % k) or 0.0) for k in ("ROLL", "PITCH", "YAW")))
    else:
        return False, ["AHRS_ORIENTATION is %d, not one this tool knows" % current]
    v.mav.mav.request_data_stream_send(v.mav.target_system, v.mav.target_component, 1, 20, 1)   # RAW_SENSORS 20 Hz
    poses = []
    for text in ("lay the airframe LEVEL as in flight (wings level, nose level) and keep it still",
                 "stand the airframe on its TAIL (nose straight up) and keep it still"):
        ask("  -> %s, then press Enter " % text)
        say("     waiting until it is still...")
        accel = _still_accel(v, say)
        if accel is None:
            return False, ["the airframe never kept still for %.0f s (or no RAW_IMU): try again" % STILL_WINDOW_S]
        poses.append(_mul_t(m, accel))
        say("     accelerometer (board frame) %+.0f %+.0f %+.0f mg" % poses[-1])
    exact, angle = board_to_body(*poses)
    lines = ["current AHRS_ORIENTATION %d (%s)" % (current, ROTATIONS[current][0] if current in ROTATIONS else "CUSTOM_1"),
             "the two poses are %.0f deg apart (90 when square)" % angle]
    if abs(angle - 90) > SQUARE_TOLERANCE_DEG:
        lines.append("not square: hold the airframe level for the first pose and straight up for the second, then "
                     "try again")
        return False, lines
    rid, name, score = best_rotation(*poses)
    if score >= MIN_MATCH:
        if rid == current:
            lines.append("AHRS_ORIENTATION is right (match %.2f): nothing to change" % score)
            return True, lines
        lines.append("the board needs AHRS_ORIENTATION %d (%s), match %.2f:" % (rid, name, score))
        lines.append("  python -m ensavid.gcs.cli --link usb params set AHRS_ORIENTATION %d" % rid)
    else:
        roll, pitch, yaw = to_euler(exact)
        lines.append("the board is not at a 45/90 deg angle in the airframe (best standard %d %s, match %.2f); "
                     "custom rotation roll %.0f, pitch %.0f, yaw %.0f deg:" % (rid, name, score, roll, pitch, yaw))
        lines += ["  python -m ensavid.gcs.cli --link usb params set CUST_ROT_ENABLE 1",
                  "  (reboot, then)",
                  "  python -m ensavid.gcs.cli --link usb params set CUST_ROT1_ROLL %.0f" % roll,
                  "  python -m ensavid.gcs.cli --link usb params set CUST_ROT1_PITCH %.0f" % pitch,
                  "  python -m ensavid.gcs.cli --link usb params set CUST_ROT1_YAW %.0f" % yaw,
                  "  python -m ensavid.gcs.cli --link usb params set AHRS_ORIENTATION 101"]
    lines.append("then reboot the FC and redo the accelerometer calibration and Level Horizon (and the compass) in QGC")
    return True, lines
