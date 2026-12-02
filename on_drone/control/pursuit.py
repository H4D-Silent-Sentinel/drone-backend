"""Map a tracked bbox into normalized stick commands."""

from __future__ import annotations

from dataclasses import dataclass

from on_drone.control.pid import PID, PIDGains
from on_drone.fc_interface.base import StickCommand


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


@dataclass
class PursuitGains:
    yaw: PIDGains | None = None
    pitch: PIDGains | None = None
    throttle: PIDGains | None = None
    forward: PIDGains | None = None
    desired_area_frac: float = 0.02  # target box area / frame area
    use_roll_for_x: bool = False  # False → yaw for lateral error


class PursuitController:
    """Image-plane pursuit: keep target centered and at a desired size."""

    def __init__(self, gains: PursuitGains | None = None) -> None:
        g = gains or PursuitGains()
        self.gains = g
        self.yaw = PID(g.yaw or PIDGains(kp=0.7, kd=0.05))
        self.pitch = PID(g.pitch or PIDGains(kp=0.5, kd=0.04))
        self.throttle = PID(g.throttle or PIDGains(kp=0.4, kd=0.03, out_limit=0.6))
        self.forward = PID(g.forward or PIDGains(kp=0.5, kd=0.05, out_limit=0.7))

    def reset(self) -> None:
        self.yaw.reset()
        self.pitch.reset()
        self.throttle.reset()
        self.forward.reset()

    def hold(self) -> StickCommand:
        """Neutral sticks for brief lost-track coast."""
        return StickCommand()

    def step(self, track: TrackObservation | None, dt: float) -> StickCommand:
        if track is None or track.frame_w <= 0 or track.frame_h <= 0:
            return self.hold()

        error_x = (track.cx - track.frame_w / 2.0) / (track.frame_w / 2.0)
        error_y = (track.cy - track.frame_h / 2.0) / (track.frame_h / 2.0)
        frame_area = track.frame_w * track.frame_h
        area_frac = track.area / frame_area if frame_area else 0.0
        error_z = (self.gains.desired_area_frac - area_frac) / max(
            self.gains.desired_area_frac, 1e-6
        )

        yaw = self.yaw.step(error_x, dt)
        # Positive error_y (target below center) → pitch down / reduce throttle depending on airframe.
        pitch = self.pitch.step(error_y, dt)
        throttle = self.throttle.step(-error_y, dt)
        forward = self.forward.step(error_z, dt)

        if self.gains.use_roll_for_x:
            return StickCommand(roll=yaw, pitch=forward, yaw=0.0, throttle=throttle)
        return StickCommand(roll=0.0, pitch=forward, yaw=yaw, throttle=throttle)
