"""ArduPilot backend against a fake flight controller made of real pymavlink messages."""
import math

import pytest

mavutil = pytest.importorskip("pymavlink.mavutil")
mav = mavutil.mavlink

from on_drone.fc_interface.base import StickCommand  # noqa: E402
from on_drone.fc_interface.mavlink import (  # noqa: E402
    VELOCITY_YAWRATE_MASK, MavlinkConfig, MavlinkFlightController, velocity_setpoint)
from on_drone.main import mode_inputs  # noqa: E402
from on_drone.modes.manager import FlightMode, ModeManager  # noqa: E402

COPTER_MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeMav:
    def __init__(self):
        self.setpoints, self.commands, self.heartbeats = [], [], 0

    def set_position_target_local_ned_send(self, *a):
        self.setpoints.append(a)

    def command_long_send(self, *a):
        self.commands.append(a)

    def heartbeat_send(self, *a):
        self.heartbeats += 1


class FakeConn:
    target_system, target_component = 1, 1

    def __init__(self):
        self.mav, self.inbox, self.modes_set = FakeMav(), [], []

    def recv_match(self, type=None, blocking=False, timeout=None):
        return self.inbox.pop(0) if self.inbox else None

    def mode_mapping(self):
        return COPTER_MODES

    def set_mode(self, mode_id):
        self.modes_set.append(mode_id)

    def close(self):
        pass


def heartbeat(mode="LOITER", armed=True, mav_type=mav.MAV_TYPE_QUADROTOR, autopilot=mav.MAV_AUTOPILOT_ARDUPILOTMEGA):
    base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
    return mav.MAVLink_heartbeat_message(mav_type, autopilot, base, COPTER_MODES[mode], 4, 3)


def rc(roll=1500, pitch=1500, throttle=1500, yaw=1500, mode_sw=2000, rssi=254, count=8):
    ch = [roll, pitch, throttle, yaw, mode_sw] + [1500] * 13
    return mav.MAVLink_rc_channels_message(0, count, *ch, rssi)


def fc_with(*msgs, clock=None):
    conn = FakeConn()
    fc = MavlinkFlightController(connection=conn, clock=clock or Clock())
    for m in msgs:
        conn.inbox.append(m)
        fc.poll()
    return fc, conn


def feed(fc, conn, *msgs):
    for m in msgs:
        conn.inbox.append(m)
        fc.poll()


def test_reads_flight_mode_and_armed():
    fc, _ = fc_with(heartbeat("GUIDED", armed=True))
    assert fc.healthy() and fc.flight_mode() == "GUIDED" and fc.armed() and fc.in_guided() is True
    fc, _ = fc_with(heartbeat("LOITER", armed=False))
    assert fc.in_guided() is False and not fc.armed()


def test_ignores_heartbeats_that_are_not_the_fc():
    fc, _ = fc_with(heartbeat("GUIDED"),
                    heartbeat("LOITER", mav_type=mav.MAV_TYPE_GCS, autopilot=mav.MAV_AUTOPILOT_INVALID))
    assert fc.flight_mode() == "GUIDED"  # a ground station's heartbeat didn't overwrite it


def test_silent_fc_is_unhealthy_and_not_guided():
    clock = Clock()
    fc, _ = fc_with(heartbeat("GUIDED"), clock=clock)
    clock.t += 3.0
    assert not fc.healthy() and fc.in_guided() is None


def test_reads_the_tango_channels_and_link_quality():
    fc, _ = fc_with(heartbeat("GUIDED"), rc(roll=1600, pitch=1400, throttle=1300, yaw=1550, mode_sw=1900, rssi=127))
    r = fc.read_rc()
    assert (r.roll, r.pitch, r.throttle, r.yaw, r.mode_switch) == (1600, 1400, 1300, 1550, 1900)
    assert r.lq == pytest.approx(50.0)
    fc, _ = fc_with(rc(rssi=255))
    assert fc.read_rc().lq == 100.0  # FC doesn't know the link quality


def test_stale_or_empty_radio_reads_as_none():
    clock = Clock()
    fc, _ = fc_with(rc(), clock=clock)
    clock.t += 1.5
    assert fc.read_rc() is None
    fc, _ = fc_with(rc(count=0))
    assert fc.read_rc() is None


def test_sends_velocity_only_in_guided():
    fc, conn = fc_with(heartbeat("LOITER"))
    fc.send_sticks(StickCommand(pitch=1.0))
    assert conn.mav.setpoints == [] and fc.last_setpoint is None  # pilot's mode: nothing sent
    feed(fc, conn, heartbeat("GUIDED"))
    fc.send_sticks(StickCommand(pitch=0.5, roll=-0.2, yaw=0.5, throttle=0.25))
    (sp,) = conn.mav.setpoints
    assert sp[3] == mav.MAV_FRAME_BODY_OFFSET_NED and sp[4] == VELOCITY_YAWRATE_MASK
    vx, vy, vz, yaw_rate = sp[8], sp[9], sp[10], sp[15]
    assert (vx, vy, vz) == pytest.approx((2.5, -1.0, -0.5))  # forward, left, climbing (NED z is down)
    assert yaw_rate == pytest.approx(math.radians(30))


def test_mask_uses_velocity_and_yaw_rate_only():
    m = VELOCITY_YAWRATE_MASK
    ignored = [mav.POSITION_TARGET_TYPEMASK_X_IGNORE, mav.POSITION_TARGET_TYPEMASK_Y_IGNORE,
               mav.POSITION_TARGET_TYPEMASK_Z_IGNORE, mav.POSITION_TARGET_TYPEMASK_AX_IGNORE,
               mav.POSITION_TARGET_TYPEMASK_AY_IGNORE, mav.POSITION_TARGET_TYPEMASK_AZ_IGNORE,
               mav.POSITION_TARGET_TYPEMASK_YAW_IGNORE]
    used = [mav.POSITION_TARGET_TYPEMASK_VX_IGNORE, mav.POSITION_TARGET_TYPEMASK_VY_IGNORE,
            mav.POSITION_TARGET_TYPEMASK_VZ_IGNORE, mav.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE]
    assert all(m & b for b in ignored) and not any(m & b for b in used)


def test_velocity_is_capped():
    vx, vy, vz, yr = velocity_setpoint(StickCommand(pitch=5, roll=-5, throttle=-5, yaw=5), MavlinkConfig())
    assert (vx, vy, vz) == (5.0, -5.0, 2.0) and yr == pytest.approx(math.radians(60))


def test_hand_back_only_leaves_guided():
    fc, conn = fc_with(heartbeat("LOITER"))
    assert fc.hand_back() is False and conn.modes_set == []
    feed(fc, conn, heartbeat("GUIDED"))
    assert fc.hand_back() is True and conn.modes_set == [COPTER_MODES["LOITER"]]
    fc.cfg.hand_back_mode = "GUIDED"
    with pytest.raises(ValueError):
        fc.hand_back()


def test_never_arms_or_enters_guided():
    fc, conn = fc_with(heartbeat("GUIDED"))
    fc.send_sticks(StickCommand(pitch=0.3))
    fc.stop()
    fc.hand_back()
    assert COPTER_MODES["GUIDED"] not in conn.modes_set
    assert not any(c[2] == mav.MAV_CMD_COMPONENT_ARM_DISARM for c in conn.mav.commands)


@pytest.mark.parametrize("fc_mode,switch,sticks,expect,reason", [
    ("GUIDED", 2000, {}, FlightMode.AUTONOMOUS, "tracking"),
    ("LOITER", 2000, {}, FlightMode.MANUAL, "fc_not_guided"),       # pilot flipped the FC out of GUIDED
    ("GUIDED", 1000, {}, FlightMode.MANUAL, "switch_manual"),
    ("GUIDED", 2000, {"roll": 1700}, FlightMode.MANUAL, "stick_breakout"),  # 40% roll
    ("GUIDED", 2000, {"throttle": 1000}, FlightMode.AUTONOMOUS, "tracking"),  # throttle isn't a breakout
])
def test_mode_inputs_from_the_real_radio(fc_mode, switch, sticks, expect, reason):
    fc, _ = fc_with(heartbeat(fc_mode), rc(mode_sw=switch, **sticks))
    m = ModeManager()
    assert m.update(mode_inputs(fc, has_track=True, bench_autonomous=False)) is expect
    assert m.reason == reason


def test_no_radio_from_a_real_fc_means_no_autonomy():
    fc, _ = fc_with(heartbeat("GUIDED"))  # FC heard, but no RC_CHANNELS
    m = ModeManager()
    assert m.update(mode_inputs(fc, has_track=True, bench_autonomous=True)) is FlightMode.MANUAL


class _LaptopTango:
    """Stands in for TangoLink (tango fly over UDP) with a fixed reading."""

    def __init__(self, switch_autonomous, stick_deflection=0.0):
        from on_drone.telemetry.tango_link import TangoSticks
        self.sticks = TangoSticks(t=0.0, connected=True, switch_autonomous=switch_autonomous,
                                  stick_deflection=stick_deflection)

    def reading(self, now):
        return self.sticks


def test_real_fc_radio_wins_over_the_laptop_link():
    fc, _ = fc_with(heartbeat("GUIDED"), rc(mode_sw=1000))  # drone's own receiver: switch LOW
    m = ModeManager()
    assert m.update(mode_inputs(fc, _LaptopTango(True), has_track=True, bench_autonomous=True)) is FlightMode.MANUAL
    assert m.reason == "switch_manual"


def test_laptop_link_cannot_stand_in_for_lost_fc_radio():
    fc, _ = fc_with(heartbeat("GUIDED"))
    m = ModeManager()
    assert m.update(mode_inputs(fc, _LaptopTango(True), has_track=True, bench_autonomous=True)) is FlightMode.MANUAL


@pytest.mark.parametrize("switch,deflection,expect", [
    (True, 0.0, FlightMode.AUTONOMOUS),
    (False, 0.0, FlightMode.MANUAL),
    (True, 0.6, FlightMode.MANUAL),
])
def test_bench_backend_uses_the_laptop_link(switch, deflection, expect):
    from on_drone.fc_interface.base import NullFlightController
    m = ModeManager()
    got = m.update(mode_inputs(NullFlightController(), _LaptopTango(switch, deflection),
                               has_track=True, bench_autonomous=not switch))
    assert got is expect


def test_moving_the_throttle_after_engaging_is_a_breakout():
    m = ModeManager()
    fc, conn = fc_with(heartbeat("GUIDED"), rc(mode_sw=2000, throttle=1500))
    assert m.update(mode_inputs(fc, has_track=True, bench_autonomous=False)) is FlightMode.AUTONOMOUS
    feed(fc, conn, rc(mode_sw=2000, throttle=1800))  # pilot pushes throttle to climb away
    assert m.update(mode_inputs(fc, has_track=True, bench_autonomous=False)) is FlightMode.MANUAL
    assert m.reason == "stick_breakout"


def test_standoff_knob_read_from_the_radio_when_mapped():
    fc, _ = fc_with(heartbeat("GUIDED"), rc(mode_sw=2000))
    assert fc.read_rc().standoff is None
    fc.cfg.rc_map["standoff"] = 6
    assert fc.read_rc().standoff is not None


def test_pose_from_position_and_attitude():
    clock = Clock()
    pos = mav.MAVLink_global_position_int_message(0, int(40.8075e7), int(-73.9626e7), 50000, 22500, 0, 0, 0, 9000)
    att = mav.MAVLink_attitude_message(0, math.radians(2), math.radians(-8), math.radians(95), 0, 0, 0)
    fc, conn = fc_with(heartbeat("GUIDED"), clock=clock)
    assert fc.pose() is None
    feed(fc, conn, pos, att)
    assert fc.pose() is None  # no GPS fix yet
    feed(fc, conn, mav.MAVLink_gps_raw_int_message(0, 3, int(40.8075e7), int(-73.9626e7), 50000, 100, 100, 0, 0, 12))
    p = fc.pose()
    assert abs(p.lat - 40.8075) < 1e-6 and p.alt_m == 22.5
    assert abs(p.heading_deg - 95) < 1e-6 and abs(p.pitch_deg + 8) < 1e-6 and abs(p.roll_deg - 2) < 1e-6
    clock.t += 2.0
    assert fc.pose() is None  # stale
