"""SD card check: does ArduPilot have a working logger on the card, and does a test log actually get written.

Disarmed the FC writes nothing (LOG_DISARMED 0), so the write test switches LOG_DISARMED on for a few seconds,
looks for a new or growing log in the log list (LOG_REQUEST_LIST, the same list QGC shows), and puts the parameter
back. A short test log stays on the card.
"""
import time

from pymavlink import mavutil

LOGGING = mavutil.mavlink.MAV_SYS_STATUS_LOGGING
WRITE_SECONDS = 8
NO_CARD_HINT = ("check: card pushed in until it clicks, formatted FAT32 (MBR, one partition, docs/bring-up.md), "
                "a branded card; then reboot the FC")


def logging_state(status):
    """(present, enabled, healthy) of the logger from SYS_STATUS, or None without SYS_STATUS."""
    if status is None:
        return None
    return tuple(bool(mask & LOGGING) for mask in (status.onboard_control_sensors_present,
                                                    status.onboard_control_sensors_enabled,
                                                    status.onboard_control_sensors_health))


def list_logs(v, timeout=5.0):
    """{log id: size in bytes} from the vehicle's log list, or None when it does not answer."""
    v.mav.mav.log_request_list_send(v.mav.target_system, v.mav.target_component, 0, 0xffff)
    logs, total, end = {}, None, time.time() + timeout
    while time.time() < end:
        msg = v.wait_for("LOG_ENTRY", 1.0)
        if msg is None:
            if total is not None:
                break
            continue
        total = msg.num_logs
        if total == 0:
            break
        logs[msg.id] = msg.size
        if len(logs) >= total:
            break
    v.mav.mav.log_request_end_send(v.mav.target_system, v.mav.target_component)
    return None if total is None else logs


def wrote(before, after):
    """(ok, text): did a log appear or grow between the two lists."""
    if after is None:
        return False, "no log list after the write test"
    new = sorted(set(after) - set(before or {}))
    if new and after[new[-1]] > 0:
        return True, "new log %d, %d bytes written in %d s" % (new[-1], after[new[-1]], WRITE_SECONDS)
    grown = [i for i in after if before and i in before and after[i] > before[i]]
    if grown:
        i = grown[-1]
        return True, "log %d grew by %d bytes in %d s" % (i, after[i] - before[i], WRITE_SECONDS)
    if new:
        return False, "log %d was created but stayed empty: the card does not take writes (worn out, locked, " \
                      "fake capacity?)" % new[-1]
    return False, "no log was created or grew in %d s of logging" % WRITE_SECONDS


def run(v, write=True, say=print):
    """Returns (ok, lines)."""
    v.pump(1.5)
    if v.armed:
        return False, ["refusing while armed"]
    backend = v.get_param("LOG_BACKEND_TYPE")
    disarmed = v.get_param("LOG_DISARMED")
    if backend is None:
        return False, ["no answer for LOG_BACKEND_TYPE: link problem, try again"]
    say("LOG_BACKEND_TYPE %g, LOG_DISARMED %s" % (backend, "?" if disarmed is None else "%g" % disarmed))
    if not int(backend) & 1:
        return False, ["LOG_BACKEND_TYPE %g: logging to the card is off. Set LOG_BACKEND_TYPE 1 in "
                       "params/airframes/<airframe>.param, params push, reboot the FC, run again" % backend]
    lines, ok = [], True
    state = logging_state(v.latest.get("SYS_STATUS"))
    if state is not None:
        present, enabled, healthy = state
        say("logger: present %s, enabled %s, healthy %s" % ("yes" if present else "no", "yes" if enabled else "no",
                                                           "yes" if healthy else "no"))
        if not healthy:
            lines.append("logger NOT healthy: no card, or ArduPilot could not open it at boot; " + NO_CARD_HINT)
            ok = False
    before = list_logs(v)
    if before is None:
        lines.append("the FC did not answer the log list request")
        return False, lines
    say("logs on the card: %d%s" % (len(before), (", newest %d (%d bytes)" % (max(before), before[max(before)]))
                                    if before else ""))
    if write and ok:
        if not disarmed:
            if not v.set_param("LOG_DISARMED", 1):
                return False, lines + ["could not set LOG_DISARMED 1 for the write test"]
        try:
            v.statustext.clear()
            v.pump(WRITE_SECONDS)
        finally:
            if not disarmed and not v.set_param("LOG_DISARMED", 0):
                lines.append("WARNING: LOG_DISARMED is still 1, set it back: params set LOG_DISARMED 0")
        v.pump(1.0)
        good, text = wrote(before, list_logs(v))
        lines.append(("write test OK: " if good else "write test FAILED: ") + text)
        ok = ok and good
    texts = [t for t in v.statustext if "log" in t.lower() or "sd" in t.lower() or "card" in t.lower()]
    if texts:
        lines.append("messages: " + " / ".join(texts[-4:]))
    if ok:
        lines.append("SD card OK: flight logs will be written (APM/LOGS/*.BIN on the card)")
    return ok, lines
