"""MAVLink connection to the aircraft (real or SITL)."""
import errno
import glob
import os
import time

from pymavlink import mavutil

# Named connections. Anything else is passed to pymavlink as-is (e.g. "/dev/ttyUSB0" or "udpin:0.0.0.0:14551").
LINKS = {
    "usb": "/dev/ttyACM0",              # FC over USB, on the ground
    "elrs": "udpin:0.0.0.0:14550",      # ELRS MAVLink via the Pocket backpack WiFi (laptop profile)
    "sitl": "tcp:127.0.0.1:5760",       # SITL SERIAL0 (= USB)
    "sitl-elrs": "udpin:0.0.0.0:14550", # SITL laptop profile, SERIAL1 streamed like the backpack
}
GCS_SYSID = 255
GCS_COMPID = mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER


class LinkError(RuntimeError):
    pass


ARDUPILOT_VID = 0x1209       # pid.codes VID used by ArduPilot boards (bootloader and firmware)


def _serial_ports():
    """[(device, text)] of the serial ports pyserial sees; text = manufacturer + product + description."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    ports = []
    for p in list_ports.comports():
        text = " ".join(str(x) for x in (p.manufacturer, p.product, p.description) if x)
        if p.vid == ARDUPILOT_VID or "ArduPilot" in text:
            ports.append((p.device, text))
    return ports


def resolve(link):
    """Device string for a named link. 'usb' prefers the ArduPilot entry in /dev/serial/by-id, so a radio that is
    also on USB (it takes /dev/ttyACM0 when plugged in first) is never mistaken for the flight controller."""
    if link == "usb":
        found = sorted(glob.glob("/dev/serial/by-id/usb-ArduPilot_*-if00"))
        running = [p for p in found if "-BL_" not in p]     # "...-BL_<serial>" is the bootloader, not ArduPilot
        if running:
            return running[0]
        if found:
            raise LinkError("the flight controller is in its bootloader (%s): it is being flashed or just rebooting; "
                            "wait a few seconds, or unplug and re-plug USB" % found[0])
        # Windows / macOS: no /dev/serial/by-id, ask pyserial (COM5, /dev/cu.usbmodem...)
        ports = _serial_ports()
        app = [d for d, text in ports if "-BL" not in text]
        if app:
            return app[0]
        if ports:
            raise LinkError("the flight controller is in its bootloader (%s): wait a few seconds, or unplug and "
                            "re-plug USB" % ports[0][0])
        if os.name == "nt":
            raise LinkError("no ArduPilot flight controller among the COM ports: USB cable, driver, or the board is "
                            "in DFU mode; pass --link COM5 (your port) to force one")
        if not os.path.exists(LINKS["usb"]):
            raise LinkError("no flight controller on USB: no /dev/serial/by-id/usb-ArduPilot_* and no %s "
                            "(cable, or the board is in DFU/bootloader mode)" % LINKS["usb"])
    return LINKS.get(link, link)


class Vehicle:
    def __init__(self, link="usb", baud=115200, timeout=30):
        device = resolve(link)
        self.link_name = link
        try:
            self.mav = mavutil.mavlink_connection(device, baud=baud, source_system=GCS_SYSID,
                                                  source_component=GCS_COMPID, autoreconnect=True)
        except OSError as e:   # serial.SerialException is an OSError
            if getattr(e, "errno", None) == errno.EBUSY or "busy" in str(e).lower():
                raise LinkError("%s is busy: another program holds the port (close QGroundControl / Mission Planner "
                                "or the ELRS configurator)" % device) from e
            raise LinkError("cannot open %s: %s" % (device, e)) from e
        hb = self.mav.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise LinkError("no heartbeat on %s within %d s" % (device, timeout))
        self.latest = {}
        self.statustext = []
        self.mav.mav.request_data_stream_send(self.mav.target_system, self.mav.target_component,
                                              mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)

    # ---- receiving
    def _record(self, msg):
        kind = msg.get_type()
        if kind == "BAD_DATA":
            return
        if kind == "HEARTBEAT" and msg.get_srcComponent() != mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1:
            return
        self.latest[kind] = msg
        if kind == "STATUSTEXT":
            self.statustext.append(msg.text)

    def pump(self, seconds):
        """Receive for a while, keeping the latest message of every type."""
        end = time.time() + seconds
        while time.time() < end:
            msg = self.mav.recv_match(blocking=True, timeout=0.2)
            if msg is not None:
                self._record(msg)

    def wait_for(self, kind, timeout=5.0, condition=None):
        end = time.time() + timeout
        while time.time() < end:
            msg = self.mav.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            self._record(msg)
            if msg.get_type() == kind and (condition is None or condition(msg)):
                return msg
        return None

    # ---- state
    @property
    def armed(self):
        hb = self.latest.get("HEARTBEAT")
        return bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    @property
    def mode(self):
        hb = self.latest.get("HEARTBEAT")
        return mavutil.mode_string_v10(hb) if hb else None

    # ---- parameters
    def get_param(self, name, timeout=3.0):
        self.mav.mav.param_request_read_send(self.mav.target_system, self.mav.target_component,
                                             name.encode(), -1)
        msg = self.wait_for("PARAM_VALUE", timeout, lambda m: m.param_id == name)
        return None if msg is None else msg.param_value

    def fetch_params(self, timeout=60.0):
        """Download the full parameter list. Returns {name: value}.

        Complete only when every index 0..param_count-1 has arrived (names alone can fall short of the real list,
        e.g. while the FC is still booting or the count changes after an enable parameter); missing indices are
        asked for one by one."""
        self.mav.mav.param_request_list_send(self.mav.target_system, self.mav.target_component)
        params, indices, count, end = {}, set(), None, time.time() + timeout
        last_rx = time.time()
        while time.time() < end:
            msg = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if msg is None:
                if count is not None and time.time() - last_rx > 2.0:
                    self._request_missing(indices, count)
                    last_rx = time.time()
                continue
            last_rx = time.time()
            if count is not None and msg.param_count != count:
                indices = set()                  # the list changed under us: count everything again
            count = msg.param_count
            params[msg.param_id] = msg.param_value
            if 0 <= msg.param_index < count:
                indices.add(msg.param_index)
            if len(indices) >= count:
                return params
        raise LinkError("parameter download incomplete: %d of %s" % (len(indices), count))

    def _request_missing(self, indices, count):
        missing = [i for i in range(count) if i not in indices]
        for i in missing[:50]:
            self.mav.mav.param_request_read_send(self.mav.target_system, self.mav.target_component, b"", i)

    def set_param(self, name, value, timeout=3.0):
        """Write one parameter and confirm the echo. Returns True when the vehicle reports the new value."""
        self.mav.mav.param_set_send(self.mav.target_system, self.mav.target_component, name.encode(),
                                    float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        msg = self.wait_for("PARAM_VALUE", timeout, lambda m: m.param_id == name)
        return msg is not None and abs(msg.param_value - float(value)) <= max(1e-3, 1e-4 * abs(float(value)))

    # ---- commands
    def command(self, cmd, *params, timeout=3.0):
        p = list(params) + [0] * (7 - len(params))
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component, cmd, 0, *p)
        ack = self.wait_for("COMMAND_ACK", timeout, lambda m: m.command == cmd)
        return None if ack is None else ack.result

    def set_mode(self, name):
        mapping = self.mav.mode_mapping()
        if name not in mapping:
            raise ValueError("unknown mode %r" % name)
        self.mav.set_mode(mapping[name])
        return self.wait_for("HEARTBEAT", 5, lambda m: mavutil.mode_string_v10(m) == name) is not None

    def arm(self):
        return self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    def disarm(self):
        return self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    def goto(self, lat, lon, alt_rel, radius=0.0, timeout=3.0):
        """Fly to a point in GUIDED (switches mode). Altitude is relative to home. Returns MAV_RESULT or None."""
        self.mav.mav.command_int_send(self.mav.target_system, self.mav.target_component,
                                      mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                      mavutil.mavlink.MAV_CMD_DO_REPOSITION, 0, 0,
                                      -1, mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE, radius, 0,
                                      int(round(lat * 1e7)), int(round(lon * 1e7)), alt_rel)
        ack = self.wait_for("COMMAND_ACK", timeout, lambda m: m.command == mavutil.mavlink.MAV_CMD_DO_REPOSITION)
        return None if ack is None else ack.result

    def close(self):
        self.mav.close()
