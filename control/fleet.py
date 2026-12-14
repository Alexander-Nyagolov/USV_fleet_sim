"""Small pymavlink helper for talking to every USV in the simulated fleet.

Each SITL's MAVProxy forwards MAVLink to dedicated local UDP ports
(see generated/fleet.json): `api_port` for scripts like fleet_cli.py and
`teleop_port` for teleop.py, so both can run at the same time.

World coordinates are Gazebo ENU metres relative to the world origin
(x = East, y = North), the same frame as `pose` in config/fleet.yaml.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

try:
    from pymavlink import mavutil
except ImportError:  # Ubuntu 24.04: pymavlink lives in ArduPilot's venv
    import os
    import sys

    _venv_py = Path.home() / "venv-ardupilot" / "bin" / "python3"
    if _venv_py.exists() and Path(sys.executable) != _venv_py:
        os.execv(str(_venv_py), [str(_venv_py), *sys.argv])
    raise

ROOT = Path(__file__).resolve().parent.parent
FLEET_JSON = ROOT / "generated" / "fleet.json"
EARTH_R = 6378137.0

# ArduRover custom modes
ROVER_MODES = {
    "MANUAL": 0, "ACRO": 1, "STEERING": 3, "HOLD": 4, "LOITER": 5, "FOLLOW": 6,
    "SIMPLE": 7, "DOCK": 8, "CIRCLE": 9, "AUTO": 10, "RTL": 11, "SMART_RTL": 12, "GUIDED": 15,
}
ROVER_MODE_NAMES = {v: k for k, v in ROVER_MODES.items()}


def load_fleet() -> dict:
    if not FLEET_JSON.exists():
        raise SystemExit(f"{FLEET_JSON} not found - run scripts/launch_fleet.sh (or tools/generate_fleet.py) first")
    return json.loads(FLEET_JSON.read_text())


def enu_to_latlon(origin: dict, x_east: float, y_north: float) -> tuple[float, float]:
    lat0 = math.radians(origin["lat"])
    lat = origin["lat"] + math.degrees(y_north / EARTH_R)
    lon = origin["lon"] + math.degrees(x_east / (EARTH_R * math.cos(lat0)))
    return lat, lon


def latlon_to_enu(origin: dict, lat: float, lon: float) -> tuple[float, float]:
    lat0 = math.radians(origin["lat"])
    y = math.radians(lat - origin["lat"]) * EARTH_R
    x = math.radians(lon - origin["lon"]) * EARTH_R * math.cos(lat0)
    return x, y


@dataclass
class VehicleState:
    armed: bool = False
    mode: str = "?"
    x_east: float = float("nan")
    y_north: float = float("nan")
    heading_deg: float = float("nan")
    groundspeed: float = float("nan")
    throttle: float = float("nan")
    last_heartbeat: float = 0.0
    last_text: str = ""

    @property
    def alive(self) -> bool:
        return time.time() - self.last_heartbeat < 3.0


@dataclass
class Vehicle:
    name: str
    sysid: int
    port: int
    origin: dict
    conn: mavutil.mavfile | None = None
    state: VehicleState = field(default_factory=VehicleState)

    # ---------------------------------------------------------------- comms
    def connect(self, timeout: float = 10.0) -> bool:
        self.conn = mavutil.mavlink_connection(
            f"udpin:127.0.0.1:{self.port}", source_system=255, source_component=191, dialect="ardupilotmega"
        )
        self.conn.target_system = self.sysid
        self.conn.target_component = 1
        end = time.time() + timeout
        while time.time() < end:
            self.poll(0.2)
            if self.state.alive:
                return True
        return False

    def poll(self, duration: float = 0.0) -> None:
        """Drain incoming messages for `duration` seconds (0 = non-blocking)."""
        assert self.conn is not None
        end = time.time() + duration
        while True:
            remaining = end - time.time()
            if remaining > 0:
                msg = self.conn.recv_match(blocking=True, timeout=remaining)
            else:
                msg = self.conn.recv_match(blocking=False)
            if msg is None:
                if remaining <= 0:
                    return
                continue
            if msg.get_srcSystem() != self.sysid:
                continue
            self._handle(msg)

    def _handle(self, msg) -> None:
        t = msg.get_type()
        s = self.state
        if t == "HEARTBEAT" and msg.get_srcComponent() == 1:
            s.last_heartbeat = time.time()
            s.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            s.mode = ROVER_MODE_NAMES.get(msg.custom_mode, str(msg.custom_mode))
        elif t == "GLOBAL_POSITION_INT":
            s.x_east, s.y_north = latlon_to_enu(self.origin, msg.lat / 1e7, msg.lon / 1e7)
            if msg.hdg != 65535:
                s.heading_deg = msg.hdg / 100.0
        elif t == "VFR_HUD":
            s.groundspeed = msg.groundspeed
            s.throttle = msg.throttle
        elif t == "STATUSTEXT":
            s.last_text = msg.text

    # ------------------------------------------------------------- commands
    def _cmd(self, command: int, *params: float) -> None:
        p = list(params) + [0.0] * (7 - len(params))
        self.conn.mav.command_long_send(self.sysid, 1, command, 0, *p)

    def arm(self, force: bool = False) -> None:
        self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 21196 if force else 0)

    def disarm(self, force: bool = False) -> None:
        self._cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196 if force else 0)

    def set_mode(self, mode: str) -> None:
        mode = mode.upper()
        if mode not in ROVER_MODES:
            raise ValueError(f"unknown mode {mode}; choose from {sorted(ROVER_MODES)}")
        self.conn.mav.set_mode_send(
            self.sysid, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, ROVER_MODES[mode]
        )

    def goto_enu(self, x_east: float, y_north: float) -> None:
        """GUIDED-mode position target in world ENU metres."""
        lat, lon = enu_to_latlon(self.origin, x_east, y_north)
        self.goto_latlon(lat, lon)

    def goto_latlon(self, lat: float, lon: float) -> None:
        type_mask = 0b0000_1101_1111_1000  # position only (ignore vel/accel/yaw/yaw-rate)
        self.conn.mav.set_position_target_global_int_send(
            0, self.sysid, 1,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, type_mask,
            int(lat * 1e7), int(lon * 1e7), 0.0,
            0, 0, 0, 0, 0, 0, 0, 0,
        )

    def set_speed(self, speed_ms: float) -> None:
        self._cmd(mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 1, speed_ms, -1)

    def upload_mission(self, points: list[tuple[float, float]], speed: float | None = None,
                       loop: bool = False, timeout: float = 10.0) -> None:
        """Upload an AUTO mission through world-ENU waypoints (MAVLink mission protocol).

        Item 0 is the home slot (ArduPilot keeps its own home). Optional
        DO_CHANGE_SPEED first; with loop, a DO_JUMP back to the first waypoint
        repeats forever.
        """
        m = mavutil.mavlink
        lat0, lon0 = enu_to_latlon(self.origin, 0.0, 0.0)
        items = [(m.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat0, lon0)]  # home placeholder
        if speed is not None:
            items.append((m.MAV_CMD_DO_CHANGE_SPEED, 1, speed, -1, 0, 0.0, 0.0))
        first_wp = len(items)
        for x, y in points:
            lat, lon = enu_to_latlon(self.origin, x, y)
            items.append((m.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat, lon))
        if loop:
            items.append((m.MAV_CMD_DO_JUMP, first_wp, -1, 0, 0, 0.0, 0.0))

        c = self.conn
        c.mav.mission_count_send(self.sysid, 1, len(items), m.MAV_MISSION_TYPE_MISSION)
        end = time.time() + timeout
        while time.time() < end:
            msg = c.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                               blocking=True, timeout=0.5)
            if msg is None or msg.get_srcSystem() != self.sysid:
                continue
            if msg.get_type() == "MISSION_ACK":
                if msg.type != m.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"{self.name}: mission rejected (MAV_MISSION_RESULT {msg.type})")
                return
            seq = msg.seq
            cmd, p1, p2, p3, p4, lat, lon = items[seq]
            frame = m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if cmd == m.MAV_CMD_NAV_WAYPOINT else m.MAV_FRAME_MISSION
            c.mav.mission_item_int_send(
                self.sysid, 1, seq, frame, cmd, 0, 1, p1, p2, p3, p4,
                int(lat * 1e7), int(lon * 1e7), 0.0, m.MAV_MISSION_TYPE_MISSION,
            )
            end = time.time() + timeout
        raise TimeoutError(f"{self.name}: no MISSION_ACK (upload timed out)")

    def set_current_wp(self, seq: int) -> None:
        """Jump to mission item seq. Send it in AUTO: outside AUTO, Rover 4.7
        starts running the mission with no speed set and raises a sticky
        internal error (SCurve, 0x20000000) that blocks arming until reboot."""
        self._cmd(mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT, seq, 0)

    def rc_override(self, steering: int = 65535, throttle: int = 65535) -> None:
        """PWM override on RC1 (steering) / RC3 (throttle). 65535 = leave, 0 = release."""
        self.conn.mav.rc_channels_override_send(
            self.sysid, 1, steering, 65535, throttle, 65535, 65535, 65535, 65535, 65535
        )

    def release_override(self) -> None:
        self.conn.mav.rc_channels_override_send(self.sysid, 1, 0, 0, 0, 0, 0, 0, 0, 0)


class Fleet:
    def __init__(self, port_key: str = "api_port"):
        doc = load_fleet()
        self.origin = doc["origin"]
        self.vehicles = [
            Vehicle(v["name"], v["sysid"], v[port_key], self.origin) for v in doc["vehicles"]
        ]

    def connect(self, timeout: float = 10.0) -> None:
        for v in self.vehicles:
            ok = v.connect(timeout)
            print(f"  {v.name}: {'connected' if ok else 'NO HEARTBEAT on udp:%d' % v.port}")

    def select(self, names: list[str] | str) -> list[Vehicle]:
        if names in ("all", ["all"]):
            return list(self.vehicles)
        names = [names] if isinstance(names, str) else names
        by_name = {v.name: v for v in self.vehicles}
        by_id = {str(v.sysid): v for v in self.vehicles}
        out = []
        for n in names:
            v = by_name.get(n) or by_id.get(n)
            if v is None:
                raise SystemExit(f"unknown vehicle '{n}'; have {list(by_name)} (or sysids {list(by_id)})")
            out.append(v)
        return out

    def poll(self, duration: float = 0.0) -> None:
        end = time.time() + duration
        while True:
            for v in self.vehicles:
                if v.conn is not None:
                    v.poll(0)
            if time.time() >= end:
                return
            time.sleep(0.02)
