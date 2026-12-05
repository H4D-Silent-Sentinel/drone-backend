"""A small city for closed-loop tests: buildings, a target drone weaving through the
streets, a decoy bird, the pursuer's dynamics and camera, YOLO / VLM stand-ins, and
ROAREE cues from ground sensors.

Units: meters, local east/north/up from the site origin. Everything is deterministic
for a given seed.
"""

from __future__ import annotations

import collections
import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path

from on_drone.fc_interface.base import FlightController, StickCommand
from on_drone.fc_interface.mavlink import MavlinkConfig, velocity_setpoint
from on_drone.geo import DroneState, move

ORIGIN = (40.8075, -73.9626)  # site origin (lat, lon); any point works


@dataclass
class Building:
    x0: float
    y0: float
    x1: float
    y1: float
    h: float

    def contains(self, p) -> bool:
        return self.x0 <= p[0] <= self.x1 and self.y0 <= p[1] <= self.y1 and 0 <= p[2] <= self.h


def street_grid(blocks: int = 5, block_m: float = 60.0, street_m: float = 20.0,
                heights=(30.0, 70.0), seed: int = 1) -> list[Building]:
    rng = random.Random(seed)
    pitch = block_m + street_m
    return [Building(i * pitch + street_m, j * pitch + street_m, i * pitch + pitch, j * pitch + pitch,
                     rng.uniform(*heights)) for i in range(blocks) for j in range(blocks)]


def blocked(p, q, buildings: list[Building]) -> bool:
    """Whether the straight line p -> q passes through a building (slab test)."""
    for b in buildings:
        t0, t1 = 0.0, 1.0
        for lo, hi, a, d in ((b.x0, b.x1, p[0], q[0] - p[0]), (b.y0, b.y1, p[1], q[1] - p[1]),
                             (0.0, b.h, p[2], q[2] - p[2])):
            if abs(d) < 1e-9:
                if a < lo or a > hi:
                    break
                continue
            ta, tb = (lo - a) / d, (hi - a) / d
            if ta > tb:
                ta, tb = tb, ta
            t0, t1 = max(t0, ta), min(t1, tb)
            if t0 > t1:
                break
        else:
            return True
    return False


class Mover:
    """Follows a list of waypoints at a fixed speed: looped, or once and then stops (`loop=False`)."""

    def __init__(self, waypoints, speed_mps: float, loop: bool = True):
        self.wp, self.speed, self.loop = [tuple(w) for w in waypoints], speed_mps, loop
        self.i, self.pos = 1, list(self.wp[0])
        self.vel = (0.0, 0.0, 0.0)

    @property
    def done(self) -> bool:
        return not self.loop and self.i >= len(self.wp)

    def step(self, dt: float) -> None:
        left = self.speed * dt
        while left > 1e-9:
            if self.done:
                self.vel = (0.0, 0.0, 0.0)
                return
            tgt = self.wp[self.i % len(self.wp)]
            d = [tgt[k] - self.pos[k] for k in range(3)]
            dist = math.sqrt(sum(x * x for x in d))
            if dist <= left:
                self.pos, left, self.i = list(tgt), left - dist, self.i + 1
                continue
            self.vel = tuple(self.speed * x / dist for x in d)
            self.pos = [self.pos[k] + d[k] * left / dist for k in range(3)]
            left = 0.0


def street_route(blocks: int = 5, block_m: float = 60.0, street_m: float = 20.0, alt_m: float = 25.0):
    """A route along street centerlines that turns corners, so buildings hide it from a chaser."""
    c = lambda k: k * (block_m + street_m) + street_m / 2  # noqa: E731
    pts = [(c(0), c(1)), (c(3), c(1)), (c(3), c(3)), (c(1), c(3)), (c(1), c(5)), (c(5), c(5)),
           (c(5), c(2)), (c(2), c(2)), (c(2), c(0)), (c(0), c(0))]
    return [(x, y, alt_m) for x, y in pts]


class SimFC(FlightController):
    """The pursuer: responds to GUIDED body-frame velocity setpoints like a multirotor would."""

    name = "sim"

    def __init__(self, pos, heading_deg: float = 0.0, cfg: MavlinkConfig | None = None, tau_s: float = 0.5,
                 yaw_tau_s: float = 0.15, tilt_deg_per_mps: float = 2.0):
        self.cfg = cfg or MavlinkConfig()
        self.pos = list(pos)
        self.heading = heading_deg
        self.vel = [0.0, 0.0, 0.0]  # world e, n, u
        self.yaw_rate = 0.0  # deg/s
        self.sp = (0.0, 0.0, 0.0, 0.0)  # body fwd, right, up, yaw deg/s
        self.sp_t = -1e9
        self.tau, self.yaw_tau, self.tilt = tau_s, yaw_tau_s, tilt_deg_per_mps
        self.t = 0.0

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def healthy(self) -> bool:
        return True

    def send_sticks(self, cmd: StickCommand) -> None:
        vx, vy, vz, yr = velocity_setpoint(cmd, self.cfg)
        self.sp, self.sp_t = (vx, vy, -vz, math.degrees(yr)), self.t

    def stop(self) -> None:
        self.send_sticks(StickCommand())

    def body_velocity(self) -> tuple[float, float]:
        h = math.radians(self.heading)
        fwd = self.vel[0] * math.sin(h) + self.vel[1] * math.cos(h)
        right = self.vel[0] * math.cos(h) - self.vel[1] * math.sin(h)
        return fwd, right

    def step(self, dt: float) -> None:
        self.t += dt
        fwd, right, up, yr = self.sp if self.t - self.sp_t < 0.5 else (0.0, 0.0, 0.0, 0.0)  # no stream: hover
        h = math.radians(self.heading)
        target = (fwd * math.sin(h) + right * math.cos(h), fwd * math.cos(h) - right * math.sin(h), up)
        a = min(1.0, dt / self.tau)
        old = self.vel
        self.vel = [v + (tv - v) * a for v, tv in zip(self.vel, target)]
        acc = [(nv - ov) / max(dt, 1e-3) for nv, ov in zip(self.vel, old)]
        self.acc_body = (acc[0] * math.sin(h) + acc[1] * math.cos(h), acc[0] * math.cos(h) - acc[1] * math.sin(h))
        self.yaw_rate += (yr - self.yaw_rate) * min(1.0, dt / self.yaw_tau)
        self.heading = (self.heading + self.yaw_rate * dt) % 360.0
        self.pos = [p + v * dt for p, v in zip(self.pos, self.vel)]

    def pose(self) -> DroneState:
        fwd, right = self.body_velocity()
        lat, lon = move(*ORIGIN, self.pos[0], self.pos[1])
        # a multirotor leans to hold speed against drag and, more, to accelerate (ArduPilot leans
        # 30-45° when it sprints); the camera on the airframe leans with it
        af, ar = getattr(self, "acc_body", (0.0, 0.0))
        lean = lambda v, acc: max(-45.0, min(45.0, self.tilt * v + math.degrees(math.atan2(acc, 9.81))))  # noqa: E731
        return DroneState(lat=lat, lon=lon, alt_m=self.pos[2], heading_deg=self.heading,
                          pitch_deg=-lean(fwd, af), roll_deg=lean(right, ar), t=self.t)


@dataclass
class CameraSim:
    width: int = 1280
    height: int = 720
    hfov_deg: float = 78.0
    tilt_deg: float = 0.0
    gimbal_pitch: bool = False  # pitch-stabilised mount: the airframe's pitch does not tilt the view

    @property
    def focal(self) -> float:
        return (self.width / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    def project(self, fc: SimFC, point, size_m: float):
        """Pixel box of a target of size_m at point, or None if outside the frame."""
        d = [point[k] - fc.pos[k] for k in range(3)]
        dist = math.sqrt(sum(x * x for x in d))
        st = fc.pose()
        h = math.radians(st.heading_deg)
        fwd = d[0] * math.sin(h) + d[1] * math.cos(h)
        right = d[0] * math.cos(h) - d[1] * math.sin(h)
        a = math.radians(self.tilt_deg + (0.0 if self.gimbal_pitch else st.pitch_deg))  # camera axis elevation
        z = fwd * math.cos(a) + d[2] * math.sin(a)
        y = -fwd * math.sin(a) + d[2] * math.cos(a)
        r = math.radians(st.roll_deg)  # the image rolls with the airframe
        x, y = right * math.cos(r) - y * math.sin(r), right * math.sin(r) + y * math.cos(r)
        if z < 0.5:
            return None
        f = self.focal
        cx, cy = self.width / 2 + f * x / z, self.height / 2 - f * y / z
        span = f * size_m / max(dist, 0.1)
        if not (0 <= cx < self.width and 0 <= cy < self.height):
            return None
        return (cx - span / 2, cy - span / 2, cx + span / 2, cy + span / 2), span, dist


def measured_curve(path, gap: int = 3) -> dict:
    """Turn scripts/evaluate/size_curve.py output into YoloSim's curve: per size bin (model-input px)
    the hit rate, the hit rate right after a hit and right after a miss (consecutive frames at most
    `gap` apart, about one 15 fps camera frame of Det-Fly's footage), and the confidences of hits."""
    rows = sorted(json.loads(Path(path).expanduser().read_text())["rows"], key=lambda r: r["id"])
    edges = [0, 4, 8, 16, 32, 64, float("inf")]
    bins = []
    for lo, hi in zip(edges, edges[1:]):
        rs = [r for r in rows if lo <= r["span"] < hi]
        pairs = [(a, b) for a, b in zip(rows, rows[1:]) if 0 < b["id"] - a["id"] <= gap and lo <= a["span"] < hi
                 and 0.67 <= b["span"] / max(a["span"], 1e-6) <= 1.5]  # same drone, next frame
        rate = lambda xs, d: sum(xs) / len(xs) if xs else d  # noqa: E731
        p = rate([r["hit"] for r in rs], 0.0)
        bins.append({"lo": lo, "hi": hi, "n": len(rs), "p": p,
                     "p_after_hit": rate([b["hit"] for a, b in pairs if a["hit"]], p),
                     "p_after_miss": rate([b["hit"] for a, b in pairs if not a["hit"]], p),
                     "confs": [r["conf"] for r in rs if r["hit"]]})
    return {"source": str(path), "bins": bins}


class YoloSim:
    """Detections with ByteTrack-like IDs: same ID through gaps under `buffer_s`."""

    def __init__(self, rng: random.Random, buffer_s: float = 1.0, curve: dict | None = None,
                 imgsz: int = 640, frame_px: int = 1280):
        """curve: a real model's measured behaviour (measured_curve()) for the target drone instead of
        the idealised one: hit rate by size, misses that persist, its confidences."""
        self.rng, self.buffer_s, self.curve = rng, buffer_s, curve
        self.scale = imgsz / frame_px  # model-input pixels per camera pixel (imgsz 640 on 1280 px: half)
        self.ids: dict[str, tuple[int, float]] = {}  # object -> (id, last seen)
        self.next_id = 1
        self.last_hit: dict[str, bool] = {}

    def _measured(self, name: str, model_span: float):
        """(found?, conf) from the measured curve; model_span is in the model's input pixels."""
        b = next(b for b in self.curve["bins"] if b["lo"] <= model_span < b["hi"])
        prev = self.last_hit.get(name)
        p = b["p"] if prev is None else (b["p_after_hit"] if prev else b["p_after_miss"])
        hit = self.rng.random() < p
        self.last_hit[name] = hit
        return hit, (self.rng.choice(b["confs"]) if hit and b["confs"] else 0.0)

    def detect(self, name: str, box_span, t: float, base_conf: float, crop: bool = False):
        """crop: the object is inside a full-resolution crop pass (the model sees it at native size,
        twice what it gets from the 1280 px frame scaled to its 640 px input)."""
        if box_span is None:
            return None
        box, span, _ = box_span
        span_eff = span * 2.0 if crop else span
        measured_conf = None
        if self.curve is not None and name == "target":
            # full frame at `imgsz` (640 on a 1280 px frame: half size); a crop is at native size
            hit, measured_conf = self._measured(name, span if crop else span * self.scale)
            if not hit:
                return None
        else:
            p = 0.95 if span_eff >= 6 else (0.6 if span_eff >= 3 else 0.0)
            if self.rng.random() > p:
                return None
        tid, seen = self.ids.get(name, (None, -1e9))
        if tid is None or t - seen > self.buffer_s:
            tid, self.next_id = self.next_id, self.next_id + 1
        self.ids[name] = (tid, t)
        n = lambda: self.rng.gauss(0, 0.5)  # noqa: E731
        conf = measured_conf if measured_conf is not None else max(
            0.05, min(0.99, base_conf * (1.0 if span_eff >= 8 else 0.7) + self.rng.gauss(0, 0.05)))
        return {"id": tid, "conf": conf, "label": "drone", "box": [box[0] + n(), box[1] + n(), box[2] + n(), box[3] + n()],
                "_truth": name, "_span": span}


class VlmSim:
    """Like DroneVerifier: first review 0.5 s after a track appears (boxes >= 12 px only), an answer
    `latency_s` later; drones get a wrong "not a drone" with `false_reject` probability; rejected
    tracks YOLO still rates >= 0.6 are reviewed again every 4 s; recheck() asks at once."""

    def __init__(self, rng: random.Random, latency_s: float = 1.0, false_reject: float = 0.15):
        self.rng, self.latency, self.false_reject = rng, latency_s, false_reject
        self.tracks: dict[int, dict] = {}
        self.forced: set[int] = set()

    def recheck(self, tid: int) -> None:
        self.forced.add(tid)

    def update(self, targets: list[dict], t: float) -> None:
        for tg in targets:
            s = self.tracks.setdefault(tg["id"], {"first": t, "verdict": "pending", "due": None, "reviewed": None})
            if s["due"] is not None and t >= s["due"]:
                truth_drone = tg["_truth"] == "target"
                s["verdict"] = "confirmed" if truth_drone and self.rng.random() > self.false_reject else "rejected"
                s["due"] = None
            if tg["_span"] < 12 and s["verdict"] == "pending":
                tg["verification"] = {"status": "unverified"}
                continue
            first = s["reviewed"] is None and t - s["first"] >= 0.5
            again = s["reviewed"] is not None and (tg["id"] in self.forced or (
                s["verdict"] == "rejected" and tg["conf"] >= 0.6 and t - s["reviewed"] >= 4.0))
            if s["due"] is None and tg["_span"] >= 12 and (first or again):
                s["due"], s["reviewed"], s["verdict"] = t + self.latency, t, "pending"
                self.forced.discard(tg["id"])
            tg["verification"] = {"status": s["verdict"]}


@dataclass
class CueFeed:
    """ROAREE cues for the target from ground sensors: every `period_s`, `latency_s` late, with noise."""

    rng: random.Random
    period_s: float = 0.5
    latency_s: float = 0.4
    noise_m: float = 4.0
    sigma_m: float = 6.0
    enabled: bool = True
    queue: collections.deque = field(default_factory=collections.deque)
    next_t: float = 0.0

    def step(self, t: float, target: Mover, track_id: int = 41) -> None:
        if not self.enabled or t < self.next_t:
            return
        self.next_t = t + self.period_s
        e = target.pos[0] + self.rng.gauss(0, self.noise_m)
        n = target.pos[1] + self.rng.gauss(0, self.noise_m)
        lat, lon = move(*ORIGIN, e, n)
        msg = {"v": 1, "type": "cue", "track_id": track_id, "lat": lat, "lon": lon,
               "alt_m": target.pos[2] + self.rng.gauss(0, 2.0), "sigma_m": self.sigma_m,
               "vel_e": target.vel[0], "vel_n": target.vel[1], "confirmed": True,
               "radar_age_s": 0.1, "visual_age_s": None}
        self.queue.append((t + self.latency_s, msg))

    def due(self, t: float):
        while self.queue and self.queue[0][0] <= t:
            yield self.queue.popleft()[1]


@dataclass
class SensorCueFeed(CueFeed):
    """Cues the way the base's real sensors would give them in a city (the full demo's layout):
    radar on the HQ roof and the camera post need a clear line of sight; the acoustic nodes hear
    through buildings with a loss per building, and place the drone roughly (loudness only).
    When nothing senses it, no cue: the gaps at street corners the full demo shows."""

    world: dict = field(default_factory=dict)
    buildings: list = field(default_factory=list)
    building_db: float = 6.0
    acoustic_noise_m: float = 15.0
    gaps: int = 0  # scans with no sensor on the target (for the scores)
    scans: int = 0

    def sensed(self, p) -> tuple[str | None, float]:
        """('radar' | 'post' | 'acoustic' | None, position noise in m) for a target at p."""
        w = self.world
        r = w["radar"]
        if not blocked((r["e"], r["n"], r["height_m"]), p, self.buildings):
            return "radar", self.noise_m
        q = (w["post"]["e"], w["post"]["n"], w["post"]["height_m"])
        if math.hypot(p[0] - q[0], p[1] - q[1]) <= 150 and not blocked(q, p, self.buildings):
            return "post", self.noise_m
        heard = 0
        for nd in w["nodes"]:
            q = (nd["e"], nd["n"], nd["height_m"])
            dist = max(1.0, math.dist(p, q))
            walls = sum(blocked(q, p, [b]) for b in self.buildings)
            heard += 85 - 20 * math.log10(dist) - 0.005 * dist - self.building_db * walls > 43
        if heard >= 2:
            return "acoustic", self.acoustic_noise_m
        return None, 0.0

    def step(self, t: float, target: Mover, track_id: int = 41) -> None:
        if not self.enabled or t < self.next_t:
            return
        self.next_t = t + self.period_s
        self.scans += 1
        how, noise = self.sensed(target.pos) if target.pos[2] > 1.0 else (None, 0.0)
        if how is None:
            self.gaps += 1
            return
        e = target.pos[0] + self.rng.gauss(0, noise)
        n = target.pos[1] + self.rng.gauss(0, noise)
        lat, lon = move(*ORIGIN, e, n)
        acoustic = how == "acoustic"
        msg = {"v": 1, "type": "cue", "track_id": track_id, "lat": lat, "lon": lon,
               "alt_m": target.pos[2] + self.rng.gauss(0, 2.0), "sigma_m": noise * 1.5,
               "vel_e": target.vel[0] + self.rng.gauss(0, 2.0 if acoustic else 0.3),
               "vel_n": target.vel[1] + self.rng.gauss(0, 2.0 if acoustic else 0.3), "confirmed": True,
               "radar_age_s": None if acoustic else 0.1, "visual_age_s": None,
               "acoustic_age_s": 0.2 if acoustic else None}
        self.queue.append((t + self.latency_s, msg))
