"""Closed-loop test of the real pursuer code in a simulated street grid.

The real FlightLoop, PursuitController, ModeManager and TargetLock fly a simulated
multirotor (SimFC). What its camera sees depends on where it flew, so this tests the
whole chain: detection -> lock -> commands -> motion -> what the camera sees next.

  python -m on_drone.sim.closed_loop                 # the standard scenarios, side by side
  python -m on_drone.sim.closed_loop --seconds 300 --seeds 5
  python -m on_drone.sim.closed_loop --view replay.html --scenario 4   # watch one run in a browser

Scores per run:
  in view      share of the time the target was in the camera (in frame, not behind a building)
  locked       share of the time the lock was on the target; on the bird = false lock
  following    share of the time the pursuer was flying after it (camera or cue)
  first lock   seconds until the camera first locked the target
  hidden       times the target went behind a building while being followed, and the share
               of those where the camera had it again within 10 s
  range        median distance while locked
  wall hits    times the pursuer flew into a building (the sim lets it pass through)
"""

from __future__ import annotations

import argparse
import math
import random
import statistics
from dataclasses import dataclass, field

from on_drone.control.pursuit import CameraModel, PursuitConfig, PursuitController, TrackObservation
from on_drone.cues import CueBook
from on_drone.flight_loop import FlightLoop, SafetyLimits
from on_drone.geo import offset_m
from on_drone.modes.manager import FlightMode
from on_drone.sim.city import (ORIGIN, CameraSim, CueFeed, Mover, SimFC, VlmSim, YoloSim, blocked,
                               street_grid, street_route)
from on_drone.target_lock import TargetLock
from on_drone.telemetry.tango_link import TangoSticks

RATE = 30.0  # control and physics ticks per second
FPS = 15.0  # camera frames per second


class _Tango:
    """The pilot's switch held at autonomous."""

    def __init__(self):
        self.sticks = TangoSticks(t=0.0, connected=True, switch_autonomous=True, stick_deflection=0.0, throttle=0.5)

    def poll(self):
        pass

    def reading(self, now=None):
        return self.sticks

    def send_status(self, s):
        pass


class _Link:
    """ROAREE link stand-in: cues in, telemetry out (dropped)."""

    def __init__(self):
        self.inbox = []

    def poll_cue(self):
        return self.inbox.pop(0) if self.inbox else None

    def send_visual(self, **kw):
        pass


@dataclass
class Scenario:
    name: str
    start: tuple  # pursuer start (e, n, up)
    heading_deg: float = 0.0
    cues: bool = True
    search_alt_m: float | None = None
    camera_tilt_deg: float = 0.0
    height_offset_m: float = 0.0
    walls: bool = False  # give the pursuer the building map (virtual walls)
    false_reject: float = 0.15
    max_speed_mps: float = 12.0
    assumed_size_m: float = 0.35  # what the pursuer is told the target's size is (the real one is 0.35 m)
    pursuit: dict = field(default_factory=dict)  # PursuitConfig overrides
    standoff_m: float = 15.0
    city: str = "grid"  # or one of Tai's Range cities (erbil, nyc, dc, doha): his buildings and the demo route
    real_cues: bool = False  # city only: cues from the demo's sensor layout, with its gaps at corners
    lost_alt_m: float | None = None  # climb to this when the base loses the drone (FlightLoop.lost_alt_m)
    corner_search: bool = False  # go to the corner it was heading into and look, not straight on
    gimbal: bool = False  # camera on a pitch-stabilised mount
    vision_only: bool = False  # after the first camera lock, no ROAREE cues: the camera alone
    handover: bool = False  # keep the lock through YOLO ID changes (FlightLoop.predict_box)
    crop: bool = False  # full-resolution crop pass around the predicted target
    visual_last_known: bool = True  # the camera's own fixes as last known position
    wall_margin_m: float = 4.0
    imgsz: int = 640  # the model's input size on the full frame (with `detector`)
    detector: str | None = None  # size_curve.py output: a real model's measured detection instead of the ideal one


SCENARIOS = [
    Scenario("camera only, starts behind it", start=(10.0, -30.0, 25.0), cues=False),
    Scenario("camera + ROAREE cues, starts behind it", start=(10.0, -30.0, 25.0)),
    Scenario("hand-off: starts 250 m away, cues only", start=(-180.0, -170.0, 25.0), heading_deg=45.0),
    Scenario("camera + cues + building map", start=(10.0, -30.0, 25.0), walls=True),
    Scenario("hand-off + building map", start=(-180.0, -170.0, 25.0), heading_deg=45.0, walls=True),
    Scenario("hand-off, overwatch above rooftops", start=(-180.0, -170.0, 25.0), heading_deg=45.0,
             search_alt_m=80.0, camera_tilt_deg=-40.0, height_offset_m=45.0, standoff_m=60.0),
]


def run(sc: Scenario, seconds: float = 180.0, seed: int = 1, record: list | None = None) -> dict:
    """One run. Pass a list as `record` to get a frame every 0.1 s for the viewer."""
    rng = random.Random(seed)
    if sc.city == "grid":
        city = street_grid(seed=seed)
        target = Mover(street_route(alt_m=25.0), speed_mps=7.0)
        origin = ORIGIN
    else:
        from on_drone.sim.cities import buildings
        from on_drone.sim.demo_world import world
        w = world(city=sc.city)
        city, origin = buildings(sc.city), ORIGIN  # the sim keeps its own lat/lon anchor
        route = [tuple(p) for p in w["route"][2:-1]]  # the street part of the demo route, looped
        target = Mover(route + route[-2:0:-1], speed_mps=7.0)
    bird = Mover([(150, 70, 20), (190, 70, 22), (190, 110, 20), (150, 110, 22)], speed_mps=6.0)
    cam = CameraSim(tilt_deg=sc.camera_tilt_deg, gimbal_pitch=sc.gimbal)
    from on_drone.fc_interface.mavlink import MavlinkConfig
    fc = SimFC(sc.start, sc.heading_deg, MavlinkConfig(max_speed_mps=sc.max_speed_mps))
    clock = [0.0]
    link = _Link()
    cfg = PursuitConfig(camera=CameraModel(hfov_deg=cam.hfov_deg, tilt_deg=cam.tilt_deg, gimbal_pitch=sc.gimbal),
                        target_span_m=sc.assumed_size_m,
                        standoff_m=sc.standoff_m, height_offset_m=sc.height_offset_m, max_speed_mps=sc.max_speed_mps,
                        **sc.pursuit)
    loop = FlightLoop(fc, PursuitController(cfg), tango=_Tango(), link=link, log=lambda *_: None,
                      clock=lambda: clock[0], cues=CueBook(clock=lambda: clock[0]),
                      limits=SafetyLimits(alt_min_m=5.0, search_alt_m=sc.search_alt_m,
                                          obstacles=[(b.x0, b.y0, b.x1, b.y1, b.h) for b in city] if sc.walls else [],
                                          obstacle_origin=origin if sc.walls else None,
                                          wall_margin_m=sc.wall_margin_m),
                      max_speed_mps=sc.max_speed_mps)
    from on_drone.sim.city import measured_curve
    yolo = YoloSim(rng, curve=measured_curve(sc.detector) if sc.detector else None, imgsz=sc.imgsz)
    vlm = VlmSim(rng, false_reject=sc.false_reject)
    lock = TargetLock(clock=lambda: clock[0])
    lock.recheck = vlm.recheck
    if sc.handover:
        lock.predict = lambda: loop.predict_box(cam.width, cam.height)
    if sc.real_cues and sc.city != "grid":
        from on_drone.sim.city import SensorCueFeed
        feed = SensorCueFeed(rng, enabled=sc.cues, world=w, buildings=city)
    else:
        feed = CueFeed(rng, enabled=sc.cues)
    loop.lost_alt_m = sc.lost_alt_m
    loop.vision_only = sc.vision_only
    loop.visual_last_known = sc.visual_last_known
    loop.corner_search = sc.corner_search

    ticks = int(seconds * RATE)
    n_view = n_lock = n_false = n_follow = 0
    first_lock = None
    ranges = []
    hits, inside = 0, False
    hidden_events, recovered = 0, 0
    hidden_since = None
    was_visible = False
    last_cue = None
    for k in range(ticks):
        t = k / RATE
        clock[0] = t
        target.step(1 / RATE)
        bird.step(1 / RATE)
        feed.step(t, target)
        due = list(feed.due(t))
        link.inbox.extend(due)
        if due:
            last_cue = (*offset_m(*ORIGIN, due[-1]["lat"], due[-1]["lon"]), due[-1]["alt_m"])

        tp = cam.project(fc, target.pos, 0.35)
        occluded = blocked(fc.pos, target.pos, city)
        visible = tp is not None and not occluded and tp[1] >= 2
        if k % int(RATE / FPS) == 0:
            dets = []
            window = loop.predict_box(cam.width, cam.height) if sc.crop else None
            for name, mover, size, conf in (("target", target, 0.35, 0.85), ("bird", bird, 0.3, 0.45)):
                p = cam.project(fc, mover.pos, size)
                if p is not None and not blocked(fc.pos, mover.pos, city):
                    inside = window is not None and math.hypot((p[0][0] + p[0][2]) / 2 - window[0],
                                                               (p[0][1] + p[0][3]) / 2 - window[1]) <= 320
                    d = yolo.detect(name, p, t, conf, crop=inside)
                    if d:
                        dets.append(d)
            vlm.update(dets, t)
            locked = lock.update(dets, t, cue_match=lambda d: loop.cue_match(d, cam.width, cam.height))
            obs = None
            if locked is not None:
                x1, y1, x2, y2 = locked["box"]
                obs = TrackObservation(x1, y1, x2, y2, cam.width, cam.height, locked["conf"], locked["id"])
            loop.offer(obs, locked, t)
        loop.tick(t)
        fc.step(1 / RATE)

        following = loop.mode is FlightMode.AUTONOMOUS and loop.reason in ("tracking", "following_cue",
                                                                           "lost_track_hold")
        cur = None if lock.locked_id is None else next(
            (n for n, (i, _) in yolo.ids.items() if i == lock.locked_id), None)
        n_view += visible
        n_follow += following
        if cur == "target":
            n_lock += 1
            first_lock = t if first_lock is None else first_lock
            ranges.append(math.dist(fc.pos, target.pos))
        elif cur == "bird":
            n_false += 1
        if first_lock is not None:  # occlusion episodes once the chase is on
            if was_visible and not visible and occluded and following:
                hidden_events, hidden_since = hidden_events + 1, t
            if hidden_since is not None and visible:
                recovered += (t - hidden_since) <= 10.0
                hidden_since = None
        was_visible = visible
        now_inside = any(b.contains(fc.pos) for b in city)
        hits += now_inside and not inside
        inside = now_inside
        if record is not None and k % int(RATE / 10) == 0:
            st = fc.pose()
            est = loop.pursuit.estimate()
            record.append({
                "t": round(t, 2),
                "chaser": [round(fc.pos[0], 2), round(fc.pos[1], 2), round(fc.pos[2], 2), round(fc.heading, 1),
                           round(st.pitch_deg, 2), round(st.roll_deg, 2)],
                "target": [round(v, 2) for v in target.pos], "bird": [round(v, 2) for v in bird.pos],
                "visible": bool(visible), "lock": cur, "lock_by": getattr(lock, "reason", None),
                "mode": loop.mode.value, "reason": loop.reason,
                "range_est": est.get("range_m") if cur else None,
                "speed": round(math.hypot(*fc.vel), 1), "inside": now_inside,
                "routing": loop.routing, "source": est.get("source"),
                "cue": [round(v, 1) for v in last_cue] if last_cue else None,
            })
    return {
        "in view": n_view / ticks, "locked": n_lock / ticks, "false lock": n_false / ticks,
        "following": n_follow / ticks, "first lock s": first_lock,
        "hidden": hidden_events, "recovered <10 s": recovered,
        "range m": statistics.median(ranges) if ranges else None, "wall hits": hits,
        "learned size m": loop.pursuit.learned_span_m,
        "cue gaps": getattr(feed, "gaps", 0) / max(1, getattr(feed, "scans", 1)),
        "handovers": lock.handovers,
    }


def write_view(path: str, sc: Scenario, frames: list, metrics: dict, seed: int = 1) -> None:
    """A self-contained replay page: top-down map plus what the chaser's camera sees."""
    import json
    from pathlib import Path
    city = street_grid(seed=seed)
    data = {
        "title": f"Chaser sim: {sc.name}",
        "subtitle": (f"seed {seed} · {frames[-1]['t']:.0f} s · locked {100 * metrics['locked']:.0f}% · "
                     f"wall hits {metrics['wall hits']}"),
        "frame_dt": 0.1,
        "world": {"buildings": [[b.x0, b.y0, b.x1, b.y1, b.h] for b in city], "hfov_deg": 78.0,
                  "tilt_deg": sc.camera_tilt_deg, "target_size": 0.35},
        "frames": frames,
    }
    page = (Path(__file__).with_name("viewer.html")).read_text()
    Path(path).write_text(page.replace("__DATA__", json.dumps(data, separators=(",", ":"))))


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=180.0)
    ap.add_argument("--seeds", type=int, default=3, help="runs per scenario (different cities and noise)")
    ap.add_argument("--view", metavar="HTML", help="write a replay page of one run instead of the table")
    ap.add_argument("--scenario", type=int, default=4, help="which scenario --view records (1-%d)" % len(SCENARIOS))
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    if a.view:
        sc = SCENARIOS[a.scenario - 1]
        frames: list = []
        m = run(sc, a.seconds, a.seed, record=frames)
        write_view(a.view, sc, frames, m, a.seed)
        print(f"wrote {a.view}: {sc.name}, {len(frames)} frames; locked {100 * m['locked']:.0f}%, "
              f"wall hits {m['wall hits']}")
        return
    keys = ["in view", "locked", "false lock", "following", "first lock s", "hidden", "recovered <10 s",
            "range m", "wall hits"]
    print(f"{'scenario':42s} " + " ".join(f"{k:>11s}" for k in keys))
    for sc in SCENARIOS:
        runs = [run(sc, a.seconds, seed) for seed in range(1, a.seeds + 1)]
        row = []
        for k in keys:
            vals = [r[k] for r in runs if r[k] is not None]
            if not vals:
                row.append(f"{'—':>11s}")
            elif k in ("hidden", "recovered <10 s", "wall hits"):
                row.append(f"{sum(vals):>11d}")
            elif k in ("first lock s", "range m"):
                row.append(f"{statistics.median(vals):>11.1f}")
            else:
                row.append(f"{100 * statistics.mean(vals):>10.0f}%")
        print(f"{sc.name:42s} " + " ".join(row))


if __name__ == "__main__":
    main()
