"""Missions: QGC WPL 110 files (the format QGroundControl and Mission Planner save) and the MAVLink mission protocol.

Item 0 is the home position; ArduPilot overwrites it with the real home on upload.
"""
import time
from collections import namedtuple

from pymavlink import mavutil

Item = namedtuple("Item", "seq current frame command p1 p2 p3 p4 lat lon alt autocontinue")
HEADER = "QGC WPL 110"
M = mavutil.mavlink


class MissionError(RuntimeError):
    pass


def load_wpl(path):
    with open(path) as f:
        lines = [l.strip() for l in f if l.strip()]
    if not lines or not lines[0].startswith(HEADER):
        raise MissionError("%s: not a QGC WPL 110 file" % path)
    items = []
    for n, line in enumerate(lines[1:], 2):
        f = line.split()
        if len(f) != 12:
            raise MissionError("%s:%d: expected 12 fields, got %d" % (path, n, len(f)))
        items.append(Item(int(f[0]), int(f[1]), int(f[2]), int(f[3]), float(f[4]), float(f[5]), float(f[6]),
                          float(f[7]), float(f[8]), float(f[9]), float(f[10]), int(f[11])))
    for i, item in enumerate(items):
        if item.seq != i:
            raise MissionError("%s: sequence numbers must be 0..N-1 in order (item %d has seq %d)" % (path, i, item.seq))
    return items


def save_wpl(items, path):
    with open(path, "w") as f:
        f.write(HEADER + "\n")
        for it in items:
            f.write("\t".join([str(it.seq), str(it.current), str(it.frame), str(it.command),
                               "%.8f" % it.p1, "%.8f" % it.p2, "%.8f" % it.p3, "%.8f" % it.p4,
                               "%.8f" % it.lat, "%.8f" % it.lon, "%.6f" % it.alt, str(it.autocontinue)]) + "\n")


def _send_item(v, it):
    v.mav.mav.mission_item_int_send(v.mav.target_system, v.mav.target_component, it.seq, it.frame, it.command,
                                    it.current, it.autocontinue, it.p1, it.p2, it.p3, it.p4,
                                    int(round(it.lat * 1e7)), int(round(it.lon * 1e7)), it.alt,
                                    M.MAV_MISSION_TYPE_MISSION)


def upload(v, items, timeout=10.0):
    """Upload items with the MISSION_COUNT / MISSION_REQUEST(_INT) / MISSION_ACK handshake."""
    v.mav.mav.mission_count_send(v.mav.target_system, v.mav.target_component, len(items), M.MAV_MISSION_TYPE_MISSION)
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = v.mav.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=0.5)
        if msg is None:
            continue
        if msg.get_type() == "MISSION_ACK":
            if msg.type != M.MAV_MISSION_ACCEPTED:
                raise MissionError("vehicle rejected the mission: result %d" % msg.type)
            return
        if msg.seq >= len(items):
            raise MissionError("vehicle asked for item %d of %d" % (msg.seq, len(items)))
        _send_item(v, items[msg.seq])
        deadline = time.time() + timeout
    raise MissionError("mission upload timed out")


def download(v, timeout=10.0):
    v.mav.mav.mission_request_list_send(v.mav.target_system, v.mav.target_component, M.MAV_MISSION_TYPE_MISSION)
    count = v.mav.recv_match(type="MISSION_COUNT", blocking=True, timeout=timeout)
    if count is None:
        raise MissionError("no MISSION_COUNT")
    items = []
    for seq in range(count.count):
        for _attempt in range(3):
            v.mav.mav.mission_request_int_send(v.mav.target_system, v.mav.target_component, seq, M.MAV_MISSION_TYPE_MISSION)
            msg = v.mav.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=2.0,
                                   condition="MISSION_ITEM_INT.seq==%d" % seq)
            if msg is not None:
                items.append(Item(msg.seq, msg.current, msg.frame, msg.command, msg.param1, msg.param2, msg.param3,
                                  msg.param4, msg.x / 1e7, msg.y / 1e7, msg.z, msg.autocontinue))
                break
        else:
            raise MissionError("item %d not received" % seq)
    v.mav.mav.mission_ack_send(v.mav.target_system, v.mav.target_component, M.MAV_MISSION_ACCEPTED,
                               M.MAV_MISSION_TYPE_MISSION)
    return items


def clear(v, timeout=5.0):
    v.mav.mav.mission_clear_all_send(v.mav.target_system, v.mav.target_component, M.MAV_MISSION_TYPE_MISSION)
    ack = v.mav.recv_match(type="MISSION_ACK", blocking=True, timeout=timeout)
    if ack is None or ack.type != M.MAV_MISSION_ACCEPTED:
        raise MissionError("mission clear not acknowledged")


def same_mission(a, b, pos_tol=1e-6, alt_tol=0.01):
    """Compare missions ignoring item 0 (home is rewritten by the vehicle) and float32 rounding."""
    if len(a) != len(b):
        return False
    for x, y in zip(a[1:], b[1:]):
        if x.command != y.command:
            return False
        # commands without a position (e.g. RTL) come back from ArduPilot with frame 0
        if any((x.lat, x.lon, x.alt)) and x.frame != y.frame:
            return False
        if abs(x.lat - y.lat) > pos_tol or abs(x.lon - y.lon) > pos_tol or abs(x.alt - y.alt) > alt_tol:
            return False
        if any(abs(p - q) > 1e-3 for p, q in zip((x.p1, x.p2, x.p3, x.p4), (y.p1, y.p2, y.p3, y.p4))):
            return False
    return True
