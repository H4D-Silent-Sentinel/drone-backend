"""ArduPilot over MAVLink: the chaser's Jetson talks to the flight controller (FC).

The Tango 2 is always in charge. Its sticks and switches reach the FC over Crossfire, never
through this code. This backend:

  reads  RC_CHANNELS   what the FC receives from the Tango (sticks, mode switch, link quality)
  reads  HEARTBEAT     the FC's current flight mode and armed state
  reads  GLOBAL_POSITION_INT + ATTITUDE   where the drone is and how it is tilted (pose())
  sends  velocity      SET_POSITION_TARGET_LOCAL_NED in the body frame, ONLY while the FC is in GUIDED

Why velocity setpoints and not RC_CHANNELS_OVERRIDE: in ArduPilot an RC override replaces the
radio's values on those channels until it times out (RC_OVERRIDE_TIME), so the pilot's own sticks
would be ignored for a moment. With GUIDED setpoints the takeover lives in the FC firmware: the
pilot flips the Tango mode switch out of GUIDED and the FC stops listening to us at once, even if
this computer has frozen.

This code never switches the FC INTO GUIDED; only the pilot does that. It arms and takes off only
on an explicit launch (on_drone/launch.py), and only while the pilot has the FC in GUIDED. The one
mode change it may request is OUT of GUIDED, to hand the aircraft back (see hand_back).

Expected FC setup (Mission Planner), Tango 3-position switch on channel 5:
  FLTMODE_CH = 5        FLTMODE1 = LOITER (switch low)   FLTMODE4 = ALT_HOLD (mid)   FLTMODE6 = GUIDED (high)
  Crossfire RX on a UART with SERIALx_PROTOCOL = 23, RSSI_TYPE = 3
  Jetson on another UART with SERIALy_PROTOCOL = 2 (MAVLink2)
  a kill switch: RCx_OPTION = 31 (motor emergency stop), and RC/GCS failsafes
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field

from on_drone.fc_interface.base import FlightController, StickCommand
from on_drone.geo import DroneState
from on_drone.modes.rc import RcChannels

GUIDED = "GUIDED"
# velocities + yaw rate used; position, acceleration and yaw angle ignored
VELOCITY_YAWRATE_MASK = 0b0000_0101_1100_0111  # = 1479


@dataclass
class MavlinkConfig:
    max_speed_mps: float = 5.0  # |pitch| or |roll| = 1 -> this horizontal speed
    max_climb_mps: float = 2.0  # |throttle| = 1 -> this climb or sink rate
    max_yaw_rate_dps: float = 60.0  # |yaw| = 1 -> this turn rate
    hand_back_mode: str = "LOITER"  # where hand_back() puts the FC: the pilot flies, GPS holds position
    # add "standoff": <channel> to read the pilot's follow-distance knob from the radio,
    # and "assist": <channel> for the 2-position yaw-assist switch
    rc_map: dict = field(default_factory=lambda: {"roll": 1, "pitch": 2, "throttle": 3, "yaw": 4, "mode": 5})
    heartbeat_timeout_s: float = 2.0
    rc_timeout_s: float = 1.0
    pose_timeout_s: float = 1.0
    pose_rate_hz: float = 20.0
    rc_rate_hz: float = 50.0  # yaw assist flies the pilot's sticks through this stream
    pitch_forward_low: bool = True  # ArduPilot: pitch stick forward lowers the PWM


def _clip(v: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return max(lo, min(hi, v))


def velocity_setpoint(cmd: StickCommand, cfg: MavlinkConfig) -> tuple[float, float, float, float]:
    """StickCommand -> (vx forward m/s, vy right m/s, vz DOWN m/s, yaw rate rad/s), body frame.

    pitch > 0 = forward, roll > 0 = right, yaw > 0 = turn right (clockwise from above).
    throttle is a signed climb command here (> 0 = climb), as PursuitController produces it.
    """
    vx = _clip(cmd.pitch) * cfg.max_speed_mps
    vy = _clip(cmd.roll) * cfg.max_speed_mps
    vz = -_clip(cmd.throttle) * cfg.max_climb_mps  # NED: positive is down
    yaw_rate = math.radians(_clip(cmd.yaw) * cfg.max_yaw_rate_dps)
    return vx, vy, vz, yaw_rate


class MavlinkFlightController(FlightController):
    """ArduPilot (ArduCopter) over MAVLink. `device` is a pymavlink connection string:
    a serial port ('/dev/ttyTHS1') with `baud`, or for the simulator 'tcp:127.0.0.1:5762'."""

    name = "mavlink"
    can_launch = True

    def __init__(self, device: str = "/dev/ttyACM0", baud: int = 115200, config: MavlinkConfig | None = None,
                 connection=None, clock=time.monotonic) -> None:
        self.device, self.baud = device, baud
        self.cfg = config or MavlinkConfig()
        self.conn = connection  # injected in tests; made by connect() otherwise
        self.clock = clock
        self._lock = threading.Lock()
        self._mode: str | None = None
        self._armed = False
        self._hb_t: float | None = None
        self._rc: dict | None = None
        self._rc_t: float | None = None
        self._pos: dict | None = None  # GLOBAL_POSITION_INT
        self._att: dict | None = None  # ATTITUDE
        self._gps_fix = 0  # GPS_RAW_INT fix_type: 3 = 3D fix
        self._ekf_flags: int | None = None  # EKF_STATUS_REPORT flags
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self.sent = 0  # setpoints sent (for status and tests)
        self.last_setpoint: tuple[float, float, float, float] | None = None

    # -- connection ---------------------------------------------------------------------
    def connect(self, wait_s: float = 15.0) -> None:
        from pymavlink import mavutil

        if self.conn is None:
            self.conn = mavutil.mavlink_connection(
                self.device, baud=self.baud, source_system=1,
                source_component=mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER, autoreconnect=True)
        deadline = self.clock() + wait_s
        while self.clock() < deadline and self._hb_t is None:
            self.poll(timeout=0.5)
        if self._hb_t is None:
            raise RuntimeError(f"no heartbeat from the flight controller on {self.device}")
        self._request_rc_stream()
        for target in (self._reader, self._heartbeat):
            t = threading.Thread(target=target, daemon=True, name=f"mavlink-{target.__name__}")
            t.start()
            self._threads.append(t)

    def close(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        if self.conn is not None:
            try:
                self.conn.close()
            except Exception:
                pass

    def _request_rc_stream(self) -> None:
        m = self.conn.mav
        interval_us = int(1e6 / self.cfg.rc_rate_hz)
        m.command_long_send(self.conn.target_system, self.conn.target_component,
                            511, 0, 65, interval_us, 0, 0, 0, 0, 0)  # MAV_CMD_SET_MESSAGE_INTERVAL, RC_CHANNELS
        pose_us = int(1e6 / self.cfg.pose_rate_hz)
        for msg_id in (33, 30, 24, 193):  # GLOBAL_POSITION_INT, ATTITUDE, GPS_RAW_INT, EKF_STATUS_REPORT
            m.command_long_send(self.conn.target_system, self.conn.target_component,
                                511, 0, msg_id, pose_us, 0, 0, 0, 0, 0)

    def _heartbeat(self) -> None:  # the FC's GCS failsafe and our link status both rely on it
        while not self._stop.wait(1.0):
            try:
                self.conn.mav.heartbeat_send(18, 8, 0, 0, 4)  # ONBOARD_CONTROLLER, AUTOPILOT_INVALID, ACTIVE
            except Exception:
                pass

    def _reader(self) -> None:
        while not self._stop.is_set():
            try:
                self.poll(timeout=0.5)
            except Exception:
                time.sleep(0.2)

    def poll(self, timeout: float = 0.0) -> None:
        """Read one message (if any) and update state. Called by the reader thread."""
        msg = self.conn.recv_match(type=["HEARTBEAT", "RC_CHANNELS", "GLOBAL_POSITION_INT", "ATTITUDE", "GPS_RAW_INT",
                                         "EKF_STATUS_REPORT"],
                                   blocking=timeout > 0, timeout=timeout)
        if msg is None:
            return
        now = self.clock()
        if msg.get_type() == "HEARTBEAT":
            if msg.autopilot == 8 or msg.type in (6, 18):  # INVALID autopilot, GCS or companion: not the FC
                return
            from pymavlink import mavutil
            with self._lock:
                self._mode = mavutil.mode_string_v10(msg)
                self._armed = bool(msg.base_mode & 128)  # MAV_MODE_FLAG_SAFETY_ARMED
                self._hb_t = now
        elif msg.get_type() == "GLOBAL_POSITION_INT":
            if msg.lat == 0 and msg.lon == 0:
                return  # the EKF has no origin yet: 0°, 0° is not a position (it once became "home", 1000s of km off)
            with self._lock:
                self._pos = {"lat": msg.lat / 1e7, "lon": msg.lon / 1e7, "alt": msg.relative_alt / 1000.0,
                             "hdg": None if msg.hdg == 65535 else msg.hdg / 100.0, "t": now}
        elif msg.get_type() == "EKF_STATUS_REPORT":
            with self._lock:
                self._ekf_flags = int(msg.flags)
        elif msg.get_type() == "GPS_RAW_INT":
            with self._lock:
                self._gps_fix = int(msg.fix_type)
        elif msg.get_type() == "ATTITUDE":
            with self._lock:
                self._att = {"roll": math.degrees(msg.roll), "pitch": math.degrees(msg.pitch),
                             "yaw": math.degrees(msg.yaw) % 360.0, "t": now}
        else:
            chans = {i: getattr(msg, f"chan{i}_raw", 0) for i in range(1, 19)}
            with self._lock:
                self._rc = {"chans": chans, "rssi": msg.rssi, "count": msg.chancount}
                self._rc_t = now

    # -- what the FC knows ----------------------------------------------------------------
    def healthy(self) -> bool:
        with self._lock:
            return self._hb_t is not None and self.clock() - self._hb_t <= self.cfg.heartbeat_timeout_s

    def flight_mode(self) -> str | None:
        with self._lock:
            return self._mode if self._hb_t is not None else None

    def armed(self) -> bool:
        with self._lock:
            return self._armed

    def pose(self) -> DroneState | None:
        """Position (above home) and attitude, or None if either is stale or the GPS has no 3D fix
        (before that the FC reports a position it will not navigate on, and will not arm in GUIDED)."""
        with self._lock:
            pos, att, fix = self._pos, self._att, self._gps_fix
        if fix < 3:
            return None
        now = self.clock()
        if pos is None or att is None or now - pos["t"] > self.cfg.pose_timeout_s \
                or now - att["t"] > self.cfg.pose_timeout_s:
            return None
        return DroneState(lat=pos["lat"], lon=pos["lon"], alt_m=pos["alt"], heading_deg=att["yaw"],
                          pitch_deg=att["pitch"], roll_deg=att["roll"], t=min(pos["t"], att["t"]))

    def in_guided(self) -> bool | None:
        """True / False when the FC is heard from; None when it isn't (treated as not GUIDED)."""
        if not self.healthy():
            return None
        return self.flight_mode() == GUIDED

    def read_rc(self) -> RcChannels | None:
        """The Tango's sticks and mode switch as the FC receives them, or None if stale."""
        with self._lock:
            rc, t = self._rc, self._rc_t
        if rc is None or t is None or self.clock() - t > self.cfg.rc_timeout_s or not rc["count"]:
            return None
        c, m = rc["chans"], self.cfg.rc_map
        rssi = rc["rssi"]
        lq = 100.0 if rssi in (None, 255) else rssi * 100.0 / 254.0  # 255 = FC doesn't know
        standoff = c.get(m["standoff"]) if m.get("standoff") else None
        assist = c.get(m["assist"]) if m.get("assist") else None
        return RcChannels(roll=c[m["roll"]], pitch=c[m["pitch"]], yaw=c[m["yaw"]],
                          throttle=c[m["throttle"]], mode_switch=c[m["mode"]], lq=lq,
                          standoff=standoff or None, assist=assist or None)

    # -- commands -----------------------------------------------------------------------
    def send_sticks(self, cmd: StickCommand) -> None:
        """Send one velocity setpoint. Dropped unless the FC is in GUIDED; the FC would ignore it anyway."""
        if self.conn is None:
            raise RuntimeError("mavlink backend not connected")
        if not self.in_guided():
            self.last_setpoint = None
            return
        vx, vy, vz, yaw_rate = velocity_setpoint(cmd, self.cfg)
        self.conn.mav.set_position_target_local_ned_send(
            int(self.clock() * 1000) & 0xFFFFFFFF, self.conn.target_system, self.conn.target_component,
            9, VELOCITY_YAWRATE_MASK,  # MAV_FRAME_BODY_OFFSET_NED
            0, 0, 0, vx, vy, vz, 0, 0, 0, 0, yaw_rate)
        self.last_setpoint = (vx, vy, vz, yaw_rate)
        self.sent += 1

    def launch_ready(self) -> bool:
        """Whether the FC's position estimate is good enough to arm in GUIDED: absolute horizontal
        position (EKF_POS_HORIZ_ABS) and not stuck in constant-position mode (EKF_CONST_POS_MODE)."""
        with self._lock:
            flags = self._ekf_flags
        return flags is not None and bool(flags & 16) and not flags & 128

    def arm(self) -> bool:
        """Ask the FC to arm. Only in GUIDED, i.e. only once the pilot has given the companion the aircraft."""
        if self.conn is None or not self.in_guided():
            return False
        self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component,
                                        400, 0, 1, 0, 0, 0, 0, 0, 0)  # MAV_CMD_COMPONENT_ARM_DISARM
        return True

    def takeoff(self, alt_m: float) -> bool:
        """Climb to alt_m above home (GUIDED takeoff)."""
        if self.conn is None or not self.in_guided():
            return False
        self.conn.mav.command_long_send(self.conn.target_system, self.conn.target_component,
                                        22, 0, 0, 0, 0, 0, 0, 0, float(alt_m))  # MAV_CMD_NAV_TAKEOFF
        return True

    def stop(self) -> None:
        """Hover in place (zero velocity), if we are still the one flying."""
        self.send_sticks(StickCommand())

    def hand_back(self) -> bool:
        """Put the FC in the pilot's mode (LOITER by default). Only ever moves OUT of GUIDED.
        ArduPilot changes mode on switch movement, so the pilot must cycle the switch to
        give autonomy back: a deliberate act, never a surprise."""
        if self.conn is None or not self.in_guided():
            return False
        target = self.cfg.hand_back_mode.upper()
        if target == GUIDED:
            raise ValueError("hand_back_mode must not be GUIDED")
        mapping = self.conn.mode_mapping() or {}
        if target not in mapping:
            return False
        self.conn.set_mode(mapping[target])
        return True
