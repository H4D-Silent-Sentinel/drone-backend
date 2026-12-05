"""Turn a tracked bbox into stick commands that follow the target at a set distance.

Everything is worked in physical units, then scaled to sticks with the same limits
the flight controller backend uses (MavlinkConfig: max speed, climb and yaw rate):

  bearing    angle of the target left/right of the camera axis (deg)
  elevation  angle above/below it, plus the camera's mount tilt (deg)
  range      distance to the target (m), from its apparent size:

                 range = span_m * focal_px / span_px

             This is the mil relation (range = size x 1000 / mils, with
             mils = span_px x 1000 / focal_px) for a pinhole camera.

A target too small to range (a few pixels) is treated as far: the pursuer closes at
`far_speed_frac` of max speed until its size gives a range.

Control laws (each limited, then rate-limited so commands don't jerk):

  yaw rate   turns toward the bearing, plus a lead term for how fast the target is
             moving across the view (its angular rate around us), so we don't lag it.
  forward    holds `standoff_m`: closes when too far, backs off when too close, and
             feeds forward how fast the range is opening. Never closes inside
             `min_range_m`, and slows on a braking curve as it gets near it: the
             pursuer follows, it does not ram. Forward speed is only allowed once the
             target is roughly ahead (turn first, then go) and is scaled down when
             detection confidence is low.
  climb      matches the target's height (range x sin(elevation)) plus an optional
             offset, so the pursuer stays level with (or above) it.

Measurements come from the camera (a box) or from a ROAREE cue (the fused
radar/acoustic position, turned into bearing/elevation/range from the drone's own
GPS and heading). Camera angles are corrected for the drone's pitch and roll, since
the camera is fixed to the airframe and tilts with it. While following a cue (the
target is hidden, or not yet seen) the same control laws fly on the cue.

When the target's size is unknown the range uses `target_span_m`; whenever a camera
box and a cue range are both available the controller learns the real size of this
target, so the camera range stays right after the cue goes away.

When every measurement drops out (a drone ducking behind a building) the estimates keep
predicting for `coast_s`: the pursuer keeps turning toward where the target was
heading, holds position instead of flying blind, and picks the track back up
with the same filters if it reappears.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from on_drone.fc_interface.base import StickCommand
from on_drone.geo import DroneState, Relative


@dataclass
class TrackObservation:
    """BBox in pixels; origin top-left."""

    x1: float
    y1: float
    x2: float
    y2: float
    frame_w: float
    frame_h: float
    conf: float = 1.0
    track_id: int | None = None

    @property
    def cx(self) -> float:
        return 0.5 * (self.x1 + self.x2)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y1 + self.y2)

    @property
    def area(self) -> float:
        return max(0.0, self.x2 - self.x1) * max(0.0, self.y2 - self.y1)

    @property
    def span_px(self) -> float:
        return max(self.x2 - self.x1, self.y2 - self.y1)

    def clipped(self, margin: float = 2.0) -> bool:
        """True when the box touches the frame edge: its size understates the target."""
        return (self.x1 <= margin or self.y1 <= margin
                or self.x2 >= self.frame_w - margin or self.y2 >= self.frame_h - margin)


@dataclass
class Measurement:
    """Where the target is from the drone, in the drone's level heading frame."""

    bearing_deg: float  # + = right of the nose
    elevation_deg: float  # + = above the horizon
    range_m: float | None
    conf: float = 1.0
    source: str = "visual"  # "visual" or "cue"
    track_id: int | None = None
    far: bool = False  # camera box too small to range: target is far away


@dataclass
class CameraModel:
    hfov_deg: float = 78.0  # horizontal field of view of the chaser camera
    tilt_deg: float = 0.0  # camera pitched up (+) or down (-) from the airframe's forward axis
    gimbal_pitch: bool = False  # on a pitch-stabilised mount: tilt is from the horizon, not the airframe

    def focal_px(self, frame_w: float) -> float:
        return (frame_w / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)


@dataclass
class PursuitConfig:
    camera: CameraModel = field(default_factory=CameraModel)
    target_span_m: float = 0.35  # tip-to-tip size of the target (typical Group 1 quad)
    min_span_px: float = 4.0  # smaller boxes give no usable range
    standoff_m: float = 15.0  # distance to hold from the target
    min_range_m: float = 6.0  # never close inside this
    height_offset_m: float = 0.0  # hold this far above the target (+) to keep it against the sky
    # limits; keep in step with the FC backend (MavlinkConfig) so 1.0 on a stick means the same thing
    max_speed_mps: float = 5.0
    max_climb_mps: float = 2.0
    max_yaw_rate_dps: float = 60.0
    # gains
    yaw_gain: float = 1.8  # deg/s of turn per deg of bearing
    yaw_lead: float = 0.5  # share of the target's angular rate fed forward
    range_gain: float = 0.6  # m/s per m of range error (0.35 trailed a 7 m/s target by ~31 m in the sim; 0.6 ~23 m)
    range_lead: float = 0.5  # share of the target's opening speed fed forward
    height_gain: float = 0.6  # m/s of climb per m of height error
    brake_accel_mps2: float = 2.0  # braking curve toward min_range_m
    turn_full_deg: float = 10.0  # full forward speed while the target is within this bearing
    turn_stop_deg: float = 35.0  # no closing speed beyond this bearing: turn first
    far_speed_frac: float = 0.5  # share of max speed when the target is too small to range (far away)
    full_conf: float = 0.6  # detection confidence at which forward speed is not scaled down
    coast_s: float = 2.0  # keep predicting this long after the track drops out
    coast_decay: float = 0.7  # per second, how fast predicted motion fades while coasting
    # stick rate limits, full scale per second (moves toward zero are allowed 3x faster)
    slew_yaw: float = 4.0
    slew_pitch: float = 1.5
    slew_throttle: float = 1.5


class AlphaBeta:
    """Position + rate estimate from noisy measurements (alpha-beta filter)."""

    def __init__(self, alpha: float, beta: float) -> None:
        self.alpha, self.beta = alpha, beta
        self.x: float | None = None
        self.v = 0.0

    def reset(self) -> None:
        self.x, self.v = None, 0.0

    def predict(self, dt: float, decay: float = 1.0) -> None:
        if self.x is not None:
            self.x += self.v * dt
            self.v *= decay

    def update(self, z: float, dt: float, trust: float = 1.0) -> None:
        """trust < 1 for noisier sources (a cue): smaller corrections."""
        if self.x is None:
            self.x, self.v = z, 0.0
            return
        r = z - self.x
        self.x += self.alpha * trust * r
        self.v += self.beta * trust * r / max(dt, 1e-3)


def estimate_range(obs: TrackObservation, cfg: PursuitConfig, span_m: float | None = None) -> float | None:
    """Range in meters from box size, or None when the box is too small or cut off by the frame."""
    if obs.span_px < cfg.min_span_px or obs.clipped():
        return None
    return (span_m or cfg.target_span_m) * cfg.camera.focal_px(obs.frame_w) / obs.span_px


def angles(obs: TrackObservation, cfg: PursuitConfig, attitude: DroneState | None = None) -> tuple[float, float]:
    """(bearing, elevation) in degrees in the level heading frame: bearing > 0 = right of the nose,
    elevation > 0 = above the horizon. With the drone's attitude, the image is un-rolled and the
    body pitch added, because the camera tilts with the airframe."""
    f = cfg.camera.focal_px(obs.frame_w)
    u = obs.cx - obs.frame_w / 2.0
    v = obs.frame_h / 2.0 - obs.cy  # up = +
    pitch = roll = 0.0
    if attitude is not None:
        pitch, roll = attitude.pitch_deg, attitude.roll_deg
        if cfg.camera.gimbal_pitch:
            pitch = 0.0  # the mount already takes the airframe's pitch out
        r = math.radians(roll)
        u, v = u * math.cos(r) + v * math.sin(r), -u * math.sin(r) + v * math.cos(r)
    bearing = math.degrees(math.atan2(u, f))
    elevation = math.degrees(math.atan2(v, math.hypot(f, u))) + cfg.camera.tilt_deg + pitch
    return bearing, elevation


def project(bearing_deg: float, elevation_deg: float, cfg: PursuitConfig, attitude: DroneState | None,
            frame_w: float, frame_h: float) -> tuple[float, float] | None:
    """Where a direction (level frame: bearing from the nose, elevation from the horizon) lands in the
    image: the inverse of angles(). None if it is behind the camera."""
    if abs(bearing_deg) >= 89.0:
        return None
    f = cfg.camera.focal_px(frame_w)
    pitch = roll = 0.0
    if attitude is not None:
        pitch, roll = attitude.pitch_deg, attitude.roll_deg
        if cfg.camera.gimbal_pitch:
            pitch = 0.0
    e_cam = elevation_deg - cfg.camera.tilt_deg - pitch
    if abs(e_cam) >= 89.0:
        return None
    u1 = f * math.tan(math.radians(bearing_deg))
    v1 = math.tan(math.radians(e_cam)) * math.hypot(f, u1)
    r = math.radians(roll)
    u, v = u1 * math.cos(r) - v1 * math.sin(r), u1 * math.sin(r) + v1 * math.cos(r)
    return frame_w / 2.0 + u, frame_h / 2.0 - v


def measure(obs: TrackObservation, cfg: PursuitConfig, attitude: DroneState | None = None,
            span_m: float | None = None) -> Measurement:
    bearing, elevation = angles(obs, cfg, attitude)
    rng = estimate_range(obs, cfg, span_m)
    far = rng is None and obs.span_px < cfg.min_span_px and not obs.clipped()
    return Measurement(bearing, elevation, rng, obs.conf, "visual", obs.track_id, far)


def from_cue(rel: Relative, track_id: int | None = None, conf: float = 0.7) -> Measurement:
    return Measurement(rel.bearing_deg, rel.elevation_deg, rel.range_m, conf, "cue", track_id)


def _slew(prev: float, target: float, rate: float, dt: float) -> float:
    toward_zero = abs(target) < abs(prev) and target * prev >= 0
    step = rate * dt * (3.0 if toward_zero else 1.0)
    return prev + max(-step, min(step, target - prev))


def _clip(v: float, lim: float = 1.0) -> float:
    return max(-lim, min(lim, v))


class PursuitController:
    """Follow the target at `standoff_m`, centered in the camera."""

    def __init__(self, config: PursuitConfig | None = None) -> None:
        self.cfg = config or PursuitConfig()
        self.bearing = AlphaBeta(0.6, 0.15)
        self.elevation = AlphaBeta(0.6, 0.15)
        self.range = AlphaBeta(0.35, 0.05)
        self.track_id: int | None = None
        self.lost_s = 0.0
        self.conf = 0.0
        self.out = StickCommand()
        self.last_yaw_dps = 0.0
        self.last_fwd_mps = 0.0
        self.target_rate_dps = 0.0  # the target's angular rate around us
        self.yaw_by: str | None = None  # in yaw assist: "assist" or "pilot"
        self.source: str | None = None  # what the last update flew on: "visual" or "cue"
        self.learned_span_m: float | None = None  # this target's size, learned from cue range

    @property
    def standoff_m(self) -> float:
        return self.cfg.standoff_m

    def set_standoff(self, meters: float | None) -> None:
        """The pilot's distance setting (from the Tango); never inside the safety minimum."""
        if meters is not None and math.isfinite(meters):
            self.cfg.standoff_m = max(self.cfg.min_range_m + 1.0, float(meters))

    def reset(self) -> None:
        for f in (self.bearing, self.elevation, self.range):
            f.reset()
        self.track_id, self.lost_s, self.conf = None, 0.0, 0.0
        self.source, self.learned_span_m = None, None
        self.out = StickCommand()
        self.last_yaw_dps = self.last_fwd_mps = self.target_rate_dps = 0.0

    def observe(self, track, dt: float, attitude: DroneState | None = None) -> None:
        """Track the target without flying (pilot in control): estimates stay current,
        and the stick output stays at neutral so autonomy starts smoothly from hover."""
        self.step(track, dt, attitude)
        self.out = StickCommand()
        self.last_yaw_dps = self.last_fwd_mps = 0.0

    def hold(self) -> StickCommand:
        """Neutral sticks: hover in place."""
        return StickCommand()

    def estimate(self) -> dict:
        """What the pursuer believes about the target, for status and telemetry."""
        r = self.range.x
        return {
            "range_m": None if r is None else round(r, 1),
            "bearing_deg": None if self.bearing.x is None else round(self.bearing.x, 1),
            "elevation_deg": None if self.elevation.x is None else round(self.elevation.x, 1),
            "standoff_m": round(self.cfg.standoff_m, 1),
            "coasting": self.lost_s > 0.0 and self.bearing.x is not None,
            "yaw_by": self.yaw_by,
            "source": self.source,
            "target_size_m": None if self.learned_span_m is None else round(self.learned_span_m, 2),
        }

    @property
    def span_m(self) -> float:
        return self.learned_span_m or self.cfg.target_span_m

    def learn_size(self, obs: TrackObservation, cue_range_m: float, cue_sigma_m: float) -> None:
        """A camera box and an independent range at the same moment give the target's real size."""
        if obs.clipped() or obs.span_px < self.cfg.min_span_px or cue_range_m <= 0 \
                or cue_sigma_m > 0.3 * cue_range_m:
            return
        size = cue_range_m * obs.span_px / self.cfg.camera.focal_px(obs.frame_w)
        if not 0.1 <= size <= 5.0:
            return
        prev = self.learned_span_m
        self.learned_span_m = size if prev is None else math.exp(0.9 * math.log(prev) + 0.1 * math.log(size))

    def step(self, track: TrackObservation | Measurement | None, dt: float,
             attitude: DroneState | None = None) -> StickCommand:
        cfg = self.cfg
        dt = max(1e-3, min(0.5, dt))
        if isinstance(track, TrackObservation):
            track = None if track.frame_w <= 0 or track.frame_h <= 0 else measure(track, cfg, attitude, self.span_m)
        if track is not None and track.source == "visual" and track.track_id is not None \
                and self.track_id is not None and track.track_id != self.track_id and self.source == "visual":
            self.reset()  # a different drone: don't carry the old one's motion (or size) over

        if track is None:
            self.lost_s += dt
            if self.bearing.x is None or self.lost_s > cfg.coast_s:
                for f in (self.bearing, self.elevation, self.range):
                    f.reset()  # gone too long: forget it, don't report a stale range
                self.track_id = None
                self.last_yaw_dps = self.last_fwd_mps = self.target_rate_dps = 0.0
                self.out = self._limit(StickCommand(), dt)
                return self.out
            decay = cfg.coast_decay ** dt
            for f in (self.elevation, self.range):
                f.predict(dt, decay)
            # the target keeps moving around us at its last angular rate (fading); our own
            # turning moves it the other way in the camera
            self.target_rate_dps *= decay
            self.bearing.x += (self.target_rate_dps - self.last_yaw_dps) * dt
            self.bearing.v = self.target_rate_dps - self.last_yaw_dps
            yaw = cfg.yaw_gain * self.bearing.x + cfg.yaw_lead * self.target_rate_dps
            self.last_yaw_dps = _clip(yaw, cfg.max_yaw_rate_dps)
            self.last_fwd_mps = 0.0
            self.out = self._limit(StickCommand(yaw=self.last_yaw_dps / cfg.max_yaw_rate_dps), dt)
            return self.out

        self.lost_s = 0.0
        if track.source == "visual":
            self.track_id = track.track_id
        self.conf = track.conf
        self.source = track.source
        trust = 1.0 if track.source == "visual" else 0.5
        rng = track.range_m
        for f in (self.bearing, self.elevation, self.range):
            f.predict(dt)
        self.bearing.update(track.bearing_deg, dt, trust)
        self.elevation.update(track.elevation_deg, dt, trust)
        if rng is not None:
            self.range.update(rng, dt, trust)

        b = self.bearing.x
        # target's own angular rate around us = what we see + how fast we were turning
        self.target_rate_dps = self.bearing.v + self.last_yaw_dps
        lead = cfg.yaw_lead if track.source == "visual" else 0.0  # a cue's rate is mostly its noise
        yaw_dps = _clip(cfg.yaw_gain * b + lead * self.target_rate_dps, cfg.max_yaw_rate_dps)

        fwd = 0.0
        climb = 0.0
        e = math.radians(self.elevation.x)
        r = self.range.x
        if r is not None:
            opening = self.range.v + self.last_fwd_mps  # target's own speed away from us
            if track.source != "visual":
                opening *= 0.5
            fwd = cfg.range_gain * (r - cfg.standoff_m) + cfg.range_lead * opening
            if fwd > 0:
                fwd *= self._turn_factor(b) * min(1.0, max(0.3, self.conf / cfg.full_conf))
                room = max(0.0, r - cfg.min_range_m)
                fwd = min(fwd, math.sqrt(2.0 * cfg.brake_accel_mps2 * room))
            if r < cfg.min_range_m:
                fwd = min(fwd, -cfg.range_gain * (cfg.min_range_m - r) - 0.5)
            climb = cfg.height_gain * (r * math.sin(e) + cfg.height_offset_m)
        else:  # no usable size yet: still match height by angle
            climb = cfg.height_gain * 10.0 * math.sin(e)
            if track.far:
                # too small to range means far beyond standoff: approach at a cautious speed
                fwd = (cfg.far_speed_frac * cfg.max_speed_mps * self._turn_factor(b)
                       * min(1.0, max(0.3, self.conf / cfg.full_conf)))
        fwd = _clip(fwd, cfg.max_speed_mps)
        climb = _clip(climb, cfg.max_climb_mps)
        self.last_yaw_dps, self.last_fwd_mps = yaw_dps, fwd
        self.out = self._limit(StickCommand(
            pitch=fwd / cfg.max_speed_mps,
            yaw=yaw_dps / cfg.max_yaw_rate_dps,
            throttle=climb / cfg.max_climb_mps,
        ), dt)
        return self.out

    def _turn_factor(self, bearing_deg: float) -> float:
        cfg = self.cfg
        b = abs(bearing_deg)
        if b <= cfg.turn_full_deg:
            return 1.0
        if b >= cfg.turn_stop_deg:
            return 0.0
        return 1.0 - (b - cfg.turn_full_deg) / (cfg.turn_stop_deg - cfg.turn_full_deg)

    def _limit(self, cmd: StickCommand, dt: float) -> StickCommand:
        cfg, prev = self.cfg, self.out
        return StickCommand(
            roll=0.0,
            pitch=_slew(prev.pitch, _clip(cmd.pitch), cfg.slew_pitch, dt),
            yaw=_slew(prev.yaw, _clip(cmd.yaw), cfg.slew_yaw, dt),
            throttle=_slew(prev.throttle, _clip(cmd.throttle), cfg.slew_throttle, dt),
        )
