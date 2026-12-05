"""ROAREE cue hand-off and fallback, tilt compensation, size learning, safety limits, routing."""
import math

import pytest

from on_drone.control.pursuit import (CameraModel, PursuitConfig, PursuitController, TrackObservation, angles,
                                      measure)
from on_drone.cues import CueBook
from on_drone.fc_interface.base import NullFlightController, StickCommand
from on_drone.flight_loop import FlightLoop, SafetyLimits, avoid_walls
from on_drone.geo import DroneState, move, offset_m, relative
from on_drone.modes.manager import FlightMode
from on_drone.route import Router, line_blocked
from on_drone.telemetry.tango_link import TangoSticks

O = (40.8075, -73.9626)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FC(NullFlightController):
    def __init__(self, pose):
        super().__init__()
        self._pose = pose

    def pose(self):
        return self._pose


class Tango:
    def __init__(self):
        self.sticks = TangoSticks(t=0.0, connected=True, switch_autonomous=True, stick_deflection=0.0, throttle=0.5)

    def poll(self):
        pass

    def reading(self, now=None):
        return self.sticks

    def send_status(self, s):
        pass


def cue_at(e, n, alt=25.0, tid=7, **kw):
    lat, lon = move(*O, e, n)
    return {"type": "cue", "track_id": tid, "lat": lat, "lon": lon, "alt_m": alt, "sigma_m": 5.0,
            "vel_e": 0.0, "vel_n": 0.0, "radar_age_s": 0.1, **kw}


def loop_with(pose, clock, **kw):
    fc = FC(pose)
    loop = FlightLoop(fc, PursuitController(PursuitConfig(max_speed_mps=12.0)), tango=Tango(),
                      log=lambda *_: None, clock=clock, cues=CueBook(clock=clock), max_speed_mps=12.0, **kw)
    return loop, fc


def test_geo_offset_and_relative():
    lat, lon = move(*O, 30.0, 40.0)
    e, n = offset_m(*O, lat, lon)
    assert e == pytest.approx(30.0, abs=0.01) and n == pytest.approx(40.0, abs=0.01)
    me = DroneState(*O, alt_m=20.0, heading_deg=90.0)
    rel = relative(me, lat, lon, 20.0)
    assert rel.range_m == pytest.approx(50.0, abs=0.05)
    assert rel.bearing_deg == pytest.approx(math.degrees(math.atan2(30, 40)) - 90, abs=0.05)


def test_cue_freshness_counts_how_old_the_data_already_was():
    clock = Clock()
    book = CueBook(stale_s=3.0, clock=clock)
    book.add(cue_at(0, 0, radar_age_s=2.5))
    assert book.fresh()
    clock.t += 1.0
    assert not book.fresh()  # 1 s here + 2.5 s at the base


def test_hand_off_flies_toward_a_cue_with_nothing_in_view():
    clock = Clock()
    loop, fc = loop_with(DroneState(*O, alt_m=25.0, heading_deg=0.0, t=clock.t), clock)
    loop.cues.add(cue_at(0.0, 200.0))  # 200 m north, dead ahead
    for _ in range(60):
        loop.tick()
        clock.t += 1 / 30
    assert loop.mode is FlightMode.AUTONOMOUS and loop.reason == "following_cue"
    assert fc.last.pitch > 0.5 and abs(fc.last.yaw) < 0.1
    assert loop.status()["cue_track"] == 7


def test_turns_toward_a_cue_off_to_the_side():
    clock = Clock()
    loop, fc = loop_with(DroneState(*O, alt_m=25.0, heading_deg=0.0, t=clock.t), clock)
    loop.cues.add(cue_at(-150.0, 20.0))  # well to the left
    for _ in range(30):
        loop.tick()
        clock.t += 1 / 30
    assert fc.last.yaw < -0.3 and fc.last.pitch <= 0.05  # turn first, then go


def test_operator_selected_cue_wins_over_nearest():
    clock = Clock()
    loop, _ = loop_with(DroneState(*O, alt_m=25.0, heading_deg=0.0, t=clock.t), clock)
    loop.cues.add(cue_at(0.0, 50.0, tid=1))
    loop.cues.add(cue_at(0.0, 300.0, tid=2, selected=True))
    loop.tick()
    assert loop.cue_id == 2


def test_camera_lock_takes_over_and_matches_its_cue_then_cue_carries_a_hidden_target():
    clock = Clock()
    cfg = PursuitConfig(camera=CameraModel(hfov_deg=78.0))
    loop, fc = loop_with(DroneState(*O, alt_m=25.0, heading_deg=0.0, t=clock.t), clock)
    f = cfg.camera.focal_px(1280)
    span = 0.35 * f / 30.0
    obs = TrackObservation(640 - span / 2, 360 - span / 2, 640 + span / 2, 360 + span / 2, 1280, 720, 0.9, 3)
    loop.cues.add(cue_at(0.0, 30.0, tid=9))
    loop.cues.add(cue_at(80.0, 80.0, tid=4))
    loop.offer(obs, {"id": 3, "conf": 0.9})
    loop.tick()
    assert loop.reason == "tracking" and loop.cue_id == 9  # the cue the camera lock sits on
    assert loop.cue_match({"box": [obs.x1, obs.y1, obs.x2, obs.y2]}, 1280, 720)
    clock.t += 1.0  # target ducks behind a building: frames keep coming, no lock
    loop.cues.add(cue_at(0.0, 30.0, tid=9))
    loop.offer(None)
    loop.tick()
    assert loop.reason == "following_cue" and loop.cue_id == 9


def test_tilt_compensation():
    cfg = PursuitConfig(camera=CameraModel(hfov_deg=78.0))
    obs = TrackObservation(630, 350, 650, 370, 1280, 720)  # dead center of the image
    nose_down = DroneState(*O, alt_m=20.0, heading_deg=0.0, pitch_deg=-12.0)
    _, el = angles(obs, cfg, nose_down)
    assert el == pytest.approx(-12.0, abs=0.01)  # camera tilts with the nose: center is 12 deg below level
    f = cfg.camera.focal_px(1280)
    right = TrackObservation(640 + f * math.tan(math.radians(10)) - 10, 350,
                             640 + f * math.tan(math.radians(10)) + 10, 370, 1280, 720)
    rolled = DroneState(*O, alt_m=20.0, heading_deg=0.0, roll_deg=20.0)
    b, e = angles(right, cfg, rolled)
    assert b < 10.0 and e < 0  # rolled right: a point right of center is really lower and less far right


def test_learns_target_size_from_cue_range():
    cfg = PursuitConfig(camera=CameraModel(hfov_deg=78.0), target_span_m=0.9)
    p = PursuitController(cfg)
    f = cfg.camera.focal_px(1280)
    span = 0.35 * f / 25.0
    obs = TrackObservation(640 - span / 2, 360 - span / 2, 640 + span / 2, 360 + span / 2, 1280, 720)
    for _ in range(40):
        p.learn_size(obs, 25.0, 5.0)
    assert p.span_m == pytest.approx(0.35, rel=0.02)
    assert measure(obs, cfg, None, p.span_m).range_m == pytest.approx(25.0, rel=0.02)


def test_alt_floor_and_fence():
    clock = Clock()
    lim = SafetyLimits(fence_radius_m=100.0, alt_min_m=10.0)
    loop, _ = loop_with(DroneState(*O, alt_m=5.0, heading_deg=0.0, t=clock.t), clock, limits=lim)
    loop.home = O
    out = loop._safe(StickCommand(throttle=-0.8), loop.fc.pose(), searching=False)
    assert out.throttle > 0 and loop.limited == "alt_min"
    lat, lon = move(*O, 0.0, 99.0)  # at the edge, heading north (outward)
    edge = DroneState(lat, lon, alt_m=30.0, heading_deg=0.0)
    out = loop._safe(StickCommand(pitch=1.0), edge, searching=False)
    assert out.pitch <= 0.0 and loop.limited == "fence"
    assert loop._safe(StickCommand(pitch=1.0), None, searching=False) == StickCommand()  # no position: hover


def test_virtual_walls_slide_instead_of_hit():
    box = [(10.0, -50.0, 40.0, 50.0, 30.0)]  # a building just east
    (ve, vn), hit = avoid_walls((5.0, 0.0, 20.0), (8.0, 3.0), box, 4.0, 2.0)
    assert hit and ve < 0.1 * 8.0 and vn == pytest.approx(3.0)  # 5 m out: nearly all of the push into it removed
    (ve, _), _ = avoid_walls((6.0, 0.0, 20.0), (8.0, 3.0), box, 4.0, 2.0)
    assert ve <= 0.0  # inside the 4 m margin: none of it, and pushed back out
    (ve, vn), hit = avoid_walls((5.0, 0.0, 40.0), (8.0, 3.0), box, 4.0, 2.0)
    assert not hit  # above the roof


def test_router_goes_around_a_block():
    box = [(10.0, -50.0, 40.0, 50.0, 30.0)]
    assert line_blocked((0.0, 0.0, 20.0), (60.0, 0.0, 20.0), box)
    r = Router(box)
    pts = r.path((0.0, 0.0), (60.0, 0.0), 20.0)
    assert pts and not any(10 - 4 <= x <= 40 + 4 and -50 - 4 <= y <= 50 + 4 for x, y in pts)
    assert r.path((0.0, 0.0), (60.0, 0.0), 40.0) is not None  # above the roof: straight over


def test_closed_loop_cues_and_building_map_pay_off():
    from on_drone.sim.closed_loop import Scenario, run
    start = (10.0, -30.0, 25.0)
    camera_only = run(Scenario("cam", start, cues=False), 60, seed=1)
    with_map = run(Scenario("map", start, walls=True), 60, seed=1)
    assert camera_only["locked"] < 0.1
    # 0.45, not 0.6: since the sim drone leans like ArduPilot does (30-45° when sprinting), a camera
    # fixed to the airframe loses the target more often; a pitch gimbal gets it back (test_gimbal_keeps_it_in_view)
    assert with_map["locked"] > 0.45 and with_map["wall hits"] == 0 and with_map["false lock"] == 0


def test_gimbal_keeps_it_in_view():
    """Sprinting, the airframe pitches 30-45° nose down: a pitch-stabilised camera keeps the target in frame."""
    from dataclasses import replace

    from on_drone.sim.cities import street
    from on_drone.sim.closed_loop import Scenario, run
    b = street("erbil", 0.5, -0.5)
    sc = Scenario("erbil", start=(b[0], b[1], 32.0), heading_deg=90, walls=True, city="erbil", max_speed_mps=15,
                  search_alt_m=32.0, camera_tilt_deg=-25, height_offset_m=10, real_cues=True)
    fixed, gimbal = run(sc, 120, 1), run(replace(sc, gimbal=True), 120, 1)
    assert gimbal["locked"] > fixed["locked"] + 0.05


def test_lock_handover_and_crop_never_take_the_bird():
    """Keeping the lock through YOLO ID changes must not hand it to the gull that crosses where the drone
    went behind a building (building map + confidence guard)."""
    from dataclasses import replace

    from on_drone.sim.closed_loop import SCENARIOS, run
    sc = replace(SCENARIOS[3], handover=True, crop=True)
    for seed in (1, 2, 3):
        assert run(sc, 120, seed)["false lock"] == 0
