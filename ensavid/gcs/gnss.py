"""GNSS/compass check: is the module powered and talking to the FC, does it have a fix, is the compass seen.

The M10Q-5883 hangs off the FC 5V pad, which is powered from the battery only, and GPS1_TYPE / COMPASS_ENABLE only
take effect after a reboot.
"""
import time

from pymavlink import mavutil

FIX = {0: "no GPS (not detected)", 1: "detected, no fix", 2: "2D fix", 3: "3D fix", 4: "3D DGPS", 5: "RTK float",
       6: "RTK fixed"}
BATTERY_MIN_MV = 6000
MAG = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_3D_MAG


def run(v, seconds, say=print):
    names = ("GPS1_TYPE", "SERIAL3_PROTOCOL", "SERIAL3_BAUD", "COMPASS_ENABLE", "COMPASS_USE", "COMPASS_DEV_ID")
    p = {n: v.get_param(n) for n in names}
    lines, ok = [], True
    say(", ".join("%s %s" % (n, "?" if p[n] is None else "%g" % p[n]) for n in names))
    if not p["GPS1_TYPE"]:
        lines.append("GPS1_TYPE is 0, the GPS is switched off (params/bench/no-gnss.param?): "
                     "params set GPS1_TYPE 1, reboot the FC with the battery connected, run again")
        ok = False
    if p["SERIAL3_PROTOCOL"] != 5:
        lines.append("SERIAL3_PROTOCOL is %s, not 5 (GPS): the module on R3/T3 is not read" % p["SERIAL3_PROTOCOL"])
        ok = False
    v.statustext.clear()
    v.pump(1.0)
    status = v.latest.get("SYS_STATUS")
    if status is not None and 0 <= status.voltage_battery < BATTERY_MIN_MV:
        lines.append("WARNING: battery %.2f V: the GPS is powered from the FC 5V pad, which works on the battery only"
                     % (status.voltage_battery / 1000.0))
    best, end, next_print = None, time.time() + seconds, 0.0
    while time.time() < end:
        msg = v.wait_for("GPS_RAW_INT", 1.0)
        if msg is not None:
            best = msg if best is None or msg.fix_type > best.fix_type else best
            if time.time() >= next_print:
                next_print = time.time() + 1.0
                say("  fix %d (%s), sats %d, hdop %.1f" % (msg.fix_type, FIX.get(msg.fix_type, "?"),
                                                           msg.satellites_visible, msg.eph / 100.0))
    texts = [t for t in v.statustext if "GPS" in t or "u-blox" in t.lower() or "compass" in t.lower()]
    if texts:
        lines.append("messages: " + " / ".join(texts[-4:]))
    if best is None or best.fix_type == 0:
        if p["GPS1_TYPE"]:
            lines.append("GPS NOT DETECTED: no data from the module. Check: battery connected (5V pad), module LED "
                         "lit, wiring 5V/G and TX->R3, RX->T3 (crossed), plug in the right socket")
        ok = False
    elif best.fix_type == 1:
        lines.append("GPS detected, no fix yet: outdoors with open sky, a cold start takes 1-3 minutes")
    else:
        lines.append("GPS OK: %s, %d satellites" % (FIX.get(best.fix_type, "?"), best.satellites_visible))
    status = v.latest.get("SYS_STATUS")
    if not p["COMPASS_ENABLE"]:
        lines.append("compass switched off (COMPASS_ENABLE 0)")
    elif not p["COMPASS_DEV_ID"]:
        lines.append("compass NOT detected (COMPASS_DEV_ID 0): no compass answered on I2C at boot. Check the module's "
                     "CL/DA wires to CL2/DA2 (not swapped), its 5V/G, then reboot with the battery connected")
        ok = False
    elif status is not None and status.onboard_control_sensors_present & MAG:
        healthy = bool(status.onboard_control_sensors_health & MAG)
        lines.append("compass found (COMPASS_DEV_ID %g), %s" % (p["COMPASS_DEV_ID"] or 0, "healthy" if healthy else
                                                              "NOT healthy: calibrate it in QGC"))
        ok = ok and healthy
    else:
        lines.append("compass NOT found: I2C wires CL/DA from the module to the FC (DA1/CL1), module powered")
        ok = False
    return ok, lines
