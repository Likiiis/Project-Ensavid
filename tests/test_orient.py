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
