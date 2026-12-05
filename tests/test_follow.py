"""Pursuit in physical units: range, standoff, turn-then-go, height, coasting, limits."""
import math

import pytest

from on_drone.control.pursuit import (CameraModel, PursuitConfig, PursuitController, TrackObservation, angles,
                                      estimate_range)

W, H = 640.0, 480.0
DT = 0.033


def cfg(**over):
    over.setdefault("camera", CameraModel(hfov_deg=78.0))
    return PursuitConfig(**over)


def box_at(range_m, bearing_deg=0.0, elevation_deg=0.0, c=None, track_id=1, conf=0.9):
    """A box for a 0.35 m target at this range and angle."""
    c = c or cfg()
    f = c.camera.focal_px(W)
    span = c.target_span_m * f / range_m
    b, e = math.radians(bearing_deg), math.radians(elevation_deg)
    x, y, z = math.sin(b) * math.cos(e), math.sin(e), math.cos(b) * math.cos(e)  # pinhole projection
    cx, cy = W / 2 + f * x / z, H / 2 - f * y / z
    return TrackObservation(cx - span / 2, cy - span / 2, cx + span / 2, cy + span / 2, W, H, conf, track_id)


def settle(ctrl, obs, seconds=3.0):
    cmd = None
    for _ in range(int(seconds / DT)):
        cmd = ctrl.step(obs, DT)
    return cmd


def test_range_matches_the_mil_relation():
    c = cfg()
    obs = box_at(20.0, c=c)
    mils = obs.span_px * 1000.0 / c.camera.focal_px(W)
    assert estimate_range(obs, c) == pytest.approx(c.target_span_m * 1000.0 / mils)
    assert estimate_range(obs, c) == pytest.approx(20.0, rel=1e-6)


def test_no_range_from_tiny_or_clipped_boxes():
    c = cfg()
    assert estimate_range(TrackObservation(300, 200, 302, 202, W, H), c) is None
    assert estimate_range(TrackObservation(0, 200, 40, 240, W, H), c) is None  # cut off by the frame edge


def test_angles():
    b, e = angles(box_at(15, bearing_deg=20, elevation_deg=-5), cfg())
    assert b == pytest.approx(20, abs=0.01) and e == pytest.approx(-5, abs=0.01)
    _, tilted = angles(box_at(15), cfg(camera=CameraModel(tilt_deg=10)))
    assert tilted == pytest.approx(10, abs=0.01)


def test_far_target_dead_ahead_closes_in():
    cmd = settle(PursuitController(cfg(standoff_m=15)), box_at(30))
    assert cmd.pitch > 0.5 and abs(cmd.yaw) < 0.05


def test_target_too_small_to_range_is_approached_cautiously():
    ctrl = PursuitController(cfg(standoff_m=15))
    tiny = box_at(60)
    assert estimate_range(tiny, ctrl.cfg) is None
    cmd = settle(ctrl, tiny)
    assert 0.3 < cmd.pitch <= ctrl.cfg.far_speed_frac + 1e-9


def test_at_standoff_holds_position():
    cmd = settle(PursuitController(cfg(standoff_m=15)), box_at(15))
    assert abs(cmd.pitch) < 0.05


def test_too_close_backs_off():
    cmd = settle(PursuitController(cfg(standoff_m=15)), box_at(10))
    assert cmd.pitch < -0.1


def test_never_closes_inside_min_range_even_if_standoff_is_lower():
    ctrl = PursuitController(cfg(standoff_m=2.0, min_range_m=6.0))
    cmd = settle(ctrl, box_at(5.0))
    assert cmd.pitch < 0


def test_set_standoff_clamps_to_safety_minimum():
    ctrl = PursuitController(cfg(min_range_m=6.0))
    ctrl.set_standoff(1.0)
    assert ctrl.standoff_m == 7.0
    ctrl.set_standoff(None)
    assert ctrl.standoff_m == 7.0
    ctrl.set_standoff(25.0)
    assert ctrl.standoff_m == 25.0


def test_turns_first_then_goes():
    off_axis = settle(PursuitController(cfg(standoff_m=15)), box_at(30, bearing_deg=40), 0.5)
    assert off_axis.yaw > 0.3
    assert off_axis.pitch <= 0.0  # no closing speed while the target is far off to the side


def test_low_confidence_slows_the_approach():
    sure = settle(PursuitController(cfg(standoff_m=15)), box_at(25, conf=0.9))
    unsure = settle(PursuitController(cfg(standoff_m=15)), box_at(25, conf=0.2))
    assert 0 < unsure.pitch < sure.pitch


def test_matches_target_height():
    above = settle(PursuitController(cfg()), box_at(15, elevation_deg=10))
    below = settle(PursuitController(cfg()), box_at(15, elevation_deg=-10))
    level = settle(PursuitController(cfg()), box_at(15))
    assert above.throttle > 0.3 and below.throttle < -0.3 and abs(level.throttle) < 0.05


def test_height_offset_holds_above_the_target():
    cmd = settle(PursuitController(cfg(height_offset_m=3.0)), box_at(15))
    assert cmd.throttle > 0.3


def test_coasts_toward_where_the_target_went_then_stops():
    ctrl = PursuitController(cfg())
    for i in range(60):  # target sweeping right across the view
        ctrl.step(box_at(15, bearing_deg=-10 + i * 0.5), DT)
    coasting = [ctrl.step(None, DT) for _ in range(int(1.0 / DT))]
    assert all(c.yaw > 0 for c in coasting)  # keeps turning the way it was going
    assert ctrl.estimate()["coasting"]
    for _ in range(int(2.0 / DT)):
        last = ctrl.step(None, DT)
    assert abs(last.yaw) < 1e-6 and abs(last.pitch) < 1e-6  # gave up: hover
    assert ctrl.estimate()["range_m"] is None  # nothing stale reported


def test_new_track_id_does_not_inherit_old_motion():
    ctrl = PursuitController(cfg())
    settle(ctrl, box_at(15, bearing_deg=20, track_id=1), 1.0)
    ctrl.step(box_at(30, track_id=2), DT)
    assert ctrl.range.x == pytest.approx(30, rel=1e-6)  # fresh filter, not a blend with the old drone


def test_commands_are_rate_limited():
    ctrl = PursuitController(cfg())
    first = ctrl.step(box_at(40, bearing_deg=30), DT)
    assert abs(first.yaw) <= ctrl.cfg.slew_yaw * DT + 1e-9
    assert abs(first.pitch) <= ctrl.cfg.slew_pitch * DT + 1e-9


def test_observe_keeps_estimates_but_no_stick_output():
    ctrl = PursuitController(cfg())
    for _ in range(30):
        ctrl.observe(box_at(20, bearing_deg=15), DT)
    assert ctrl.estimate()["range_m"] == pytest.approx(20, abs=0.5)
    assert ctrl.out.yaw == 0 and ctrl.out.pitch == 0


def test_lead_reduces_lag_on_a_crossing_target():
    def lag(lead):
        ctrl = PursuitController(cfg(yaw_lead=lead))
        heading = 0.0  # our heading, deg; the target moves around us at 15 deg/s
        for i in range(int(4.0 / DT)):
            target = 15.0 * i * DT
            cmd = ctrl.step(box_at(15, bearing_deg=target - heading), DT)
            heading += cmd.yaw * ctrl.cfg.max_yaw_rate_dps * DT
        return abs(target - heading)
    assert lag(0.5) < lag(0.0)


def test_acoustic_only_cue_is_fresh():
    """A track held by the microphones alone: its radar sighting is old, its acoustic one is not."""
    from on_drone.cues import CueBook
    book = CueBook(stale_s=3.0, clock=lambda: 100.0)
    book.add({"type": "cue", "track_id": 4, "lat": 36.19, "lon": 44.0, "alt_m": 14, "sigma_m": 8,
              "radar_age_s": 30.0, "visual_age_s": None, "acoustic_age_s": 0.4}, rx_t=100.0)
    assert [c.track_id for c in book.fresh()] == [4]


def test_last_known_cue_outlives_stale():
    from on_drone.cues import CueBook
    t = [100.0]
    book = CueBook(stale_s=3.0, clock=lambda: t[0])
    book.add({"type": "cue", "track_id": 7, "lat": 36.19, "lon": 44.0, "alt_m": 14, "radar_age_s": 0.2}, rx_t=100.0)
    t[0] = 110.0
    assert book.get(7) is None and book.last_known(7, 15.0) is not None
    t[0] = 120.0
    assert book.last_known(7, 15.0) is None


def test_flies_to_last_known_position_when_the_base_loses_it():
    """Cue goes stale: the pursuer keeps flying to where the base last had the drone (15 s), then stops."""
    from on_drone.control.pursuit import PursuitConfig, PursuitController
    from on_drone.cues import CueBook
    from on_drone.flight_loop import FlightLoop
    from on_drone.fc_interface.mavlink import MavlinkConfig
    from on_drone.geo import move
    from on_drone.sim.city import ORIGIN, SimFC
    from on_drone.sim.closed_loop import _Link, _Tango

    t = [0.0]
    fc = SimFC((0.0, 0.0, 20.0), 0.0, MavlinkConfig(max_speed_mps=8))
    link = _Link()
    loop = FlightLoop(fc, PursuitController(PursuitConfig()), tango=_Tango(), link=link, log=lambda *_: None,
                      clock=lambda: t[0], cues=CueBook(clock=lambda: t[0]), max_speed_mps=8)
    lat, lon = move(*ORIGIN, 0.0, 150.0)
    link.inbox.append({"type": "cue", "track_id": 5, "lat": lat, "lon": lon, "alt_m": 20, "radar_age_s": 0.0})
    reasons = {}
    for k in range(int(25 * 30)):
        t[0] = k / 30
        loop.tick(t[0])
        fc.step(1 / 30)
        reasons.setdefault(loop.reason, t[0])
    assert "following_cue" in reasons and "last_known_position" in reasons
    assert 2.5 < reasons["last_known_position"] < 4.0  # once the cue is 3 s old
    assert fc.pos[1] > 60  # kept going north toward the last report (it used to stop ~20 m out)
    assert loop.reason in ("lost_track", "lost_track_hold")  # and stopped after 15 s


def test_ignores_a_cue_that_teleports():
    """The base's track jumps 200 m in a second (clutter): the pursuer keeps the last believable cue."""
    from on_drone.control.pursuit import PursuitConfig, PursuitController
    from on_drone.cues import CueBook
    from on_drone.flight_loop import FlightLoop
    from on_drone.fc_interface.mavlink import MavlinkConfig
    from on_drone.geo import move
    from on_drone.sim.city import ORIGIN, SimFC
    from on_drone.sim.closed_loop import _Link, _Tango

    t = [0.0]
    fc = SimFC((0.0, 0.0, 20.0), 0.0, MavlinkConfig(max_speed_mps=8))
    link = _Link()
    loop = FlightLoop(fc, PursuitController(PursuitConfig()), tango=_Tango(), link=link, log=lambda *_: None,
                      clock=lambda: t[0], cues=CueBook(clock=lambda: t[0]), max_speed_mps=8)
    cue = lambda e, n: {"type": "cue", "track_id": 5, "lat": move(*ORIGIN, e, n)[0],  # noqa: E731
                        "lon": move(*ORIGIN, e, n)[1], "alt_m": 20, "radar_age_s": 0.0}
    link.inbox.append(cue(0.0, 100.0))
    for k in range(30):
        t[0] = k / 30
        loop.tick(t[0])
    link.inbox.append(cue(200.0, 100.0))  # 200 m east in one second
    for k in range(30, 60):
        t[0] = k / 30
        loop.tick(t[0])
    good = loop._last_good_cue
    assert good is not None and abs(good.lon - move(*ORIGIN, 0.0, 100.0)[1]) < 1e-6


def test_home_is_where_it_stands_until_armed():
    """A first, still-settling fix must not become the fence's centre: home follows the aircraft on the
    ground and freezes when it arms (backends that report arming)."""
    from on_drone.control.pursuit import PursuitConfig, PursuitController
    from on_drone.flight_loop import FlightLoop, SafetyLimits
    from on_drone.fc_interface.mavlink import MavlinkConfig
    from on_drone.sim.city import SimFC
    from on_drone.sim.closed_loop import _Tango

    class FC(SimFC):
        can_launch = True
        is_armed = False

        def armed(self):
            return self.is_armed

    fc = FC((0.0, 0.0, 0.0), 0.0, MavlinkConfig())
    loop = FlightLoop(fc, PursuitController(PursuitConfig()), tango=_Tango(), link=None, log=lambda *_: None,
                      clock=lambda: 0.0, limits=SafetyLimits(fence_radius_m=100.0))
    loop.tick(0.0)
    fc.pos = [5000.0, 0.0, 0.0]  # the first fix was far off; the settled one is here
    loop.tick(0.1)
    fc.is_armed = True
    loop.tick(0.2)
    home = loop.home
    fc.pos = [5050.0, 0.0, 20.0]
    loop.tick(0.3)
    assert loop.home == home and loop.limited != "fence"


def test_frame_measured_with_the_pose_it_was_taken_at():
    from on_drone.control.pursuit import PursuitConfig, PursuitController
    from on_drone.flight_loop import FlightLoop
    from on_drone.geo import DroneState
    from on_drone.sim.city import SimFC
    from on_drone.sim.closed_loop import _Tango
    loop = FlightLoop(SimFC((0.0, 0.0, 20.0)), PursuitController(PursuitConfig()), tango=_Tango(), link=None,
                      log=lambda *_: None, clock=lambda: 0.0)
    a = DroneState(lat=0, lon=0, alt_m=20, heading_deg=10, pitch_deg=0, roll_deg=0, t=1.0)
    b = DroneState(lat=0, lon=0, alt_m=20, heading_deg=40, pitch_deg=0, roll_deg=0, t=1.2)
    loop._poses.extend([(1.0, a), (1.2, b)])
    assert loop._pose_at(1.03) is a and loop._pose_at(1.18) is b and loop._pose_at(5.0) is None
