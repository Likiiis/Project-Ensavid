from ensavid.gcs import orient as OR


def test_table_is_rotations():
    for rid, (name, m) in OR.ROTATIONS.items():
        for row in m:
            assert abs(sum(a * a for a in row) - 1) < 1e-3, name


def test_board_as_mounted_gives_none():
    # level: accelerometer reads up = -Z; standing on the tail: up = +X (nose)
    assert OR.best_rotation((0, 0, -1000), (1000, 0, 0))[:2] == (0, "NONE")


def test_upside_down_board_gives_roll_180():
    # board mounted labels down, arrow forward: board Z points up, board Y to the left
    rid, name, score = OR.best_rotation((0, 0, 1000), (1000, 0, 0))
    assert (rid, name) == (8, "ROLL_180") and score > 0.99


def test_every_rotation_is_recovered():
    for rid, (name, m) in OR.ROTATIONS.items():
        # board vectors that this mounting would produce: board = M^T * body
        level = OR._mul_t(m, (0, 0, -1000))
        stand = OR._mul_t(m, (1000, 0, 0))
        got = OR.best_rotation(level, stand)
        assert OR.ROTATIONS[got[0]][1] == m, (rid, name, got)


def test_from_euler_matches_the_standard_rotations():
    import math
    for rid, angles in ((8, (180, 0, 0)), (2, (0, 0, 90)), (24, (0, 90, 0)), (6, (0, 0, 270))):
        m = OR.from_euler(*(math.radians(a) for a in angles))
        table = OR.ROTATIONS[rid][1]
        assert all(abs(m[r][c] - table[r][c]) < 1e-3 for r in range(3) for c in range(3)), rid


def test_custom_mounting_is_recovered():
    import math
    true = OR.from_euler(math.radians(10), math.radians(26), math.radians(-35))
    level, stand = OR._mul_t(true, (0, 0, -1000)), OR._mul_t(true, (1000, 0, 0))
    m, angle = OR.board_to_body(level, stand)
    assert abs(angle - 90) < 1e-6
    roll, pitch, yaw = OR.to_euler(m)
    assert abs(roll - 10) < 0.01 and abs(pitch - 26) < 0.01 and abs(yaw + 35) < 0.01


def test_users_first_reading_is_not_square():
    # a pose taken while still moving: 0.69 g and only ~64 deg from the level one
    _, angle = OR.board_to_body((421, 73, -841), (-405, 192, -527))
    assert abs(angle - 90) > OR.SQUARE_TOLERANCE_DEG
