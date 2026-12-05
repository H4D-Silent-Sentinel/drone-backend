"""ROAREE cues on the drone: where the base's fused sensors (radar, acoustic, fixed
cameras) say each confirmed drone is.

ROAREE sends a `cue` per confirmed track to every tracker it has heard from (UDP
47011): lat, lon, alt_m, sigma_m, vel_e, vel_n, and how old its newest radar, camera
and acoustic data were (radar_age_s, visual_age_s, acoustic_age_s). A cue is fresh while
(time since it arrived + how old its data already was) <= stale_s. Positions are
projected forward by the cue's velocity for that age (at most 2 s).
"""

from __future__ import annotations

import time
from dataclasses import dataclass

from on_drone.geo import move


@dataclass
class Cue:
    track_id: int
    lat: float
    lon: float
    alt_m: float
    sigma_m: float
    vel_e: float
    vel_n: float
    selected: bool  # the operator picked this drone in ROAREE
    rx_t: float  # when it arrived (local monotonic)
    data_age_s: float  # how old its sensor data already was when sent

    def age(self, now: float) -> float:
        return max(0.0, now - self.rx_t) + self.data_age_s

    def position(self, now: float) -> tuple[float, float, float]:
        """(lat, lon, alt) projected to `now` along the cue's velocity."""
        dt = min(self.age(now), 2.0)
        lat, lon = move(self.lat, self.lon, self.vel_e * dt, self.vel_n * dt)
        return lat, lon, self.alt_m


def parse_cue(msg: dict, rx_t: float) -> Cue | None:
    if not isinstance(msg, dict) or msg.get("type") != "cue" or msg.get("track_id") is None:
        return None
    try:
        ages = [float(msg[k]) for k in ("radar_age_s", "visual_age_s", "acoustic_age_s")
                if msg.get(k) is not None]
        return Cue(track_id=int(msg["track_id"]), lat=float(msg["lat"]), lon=float(msg["lon"]),
                   alt_m=float(msg.get("alt_m") or 0.0), sigma_m=float(msg.get("sigma_m") or 10.0),
                   vel_e=float(msg.get("vel_e") or 0.0), vel_n=float(msg.get("vel_n") or 0.0),
                   selected=bool(msg.get("selected", False)), rx_t=rx_t, data_age_s=min(ages) if ages else 0.0)
    except (KeyError, TypeError, ValueError):
        return None


class CueBook:
    def __init__(self, stale_s: float = 3.0, clock=time.monotonic) -> None:
        self.stale_s = stale_s
        self.clock = clock
        self.cues: dict[int, Cue] = {}

    def add(self, msg: dict, rx_t: float | None = None) -> Cue | None:
        cue = parse_cue(msg, self.clock() if rx_t is None else rx_t)
        if cue is not None:
            self.cues[cue.track_id] = cue
        return cue

    def poll(self, link) -> int:
        """Drain every cue waiting on the ROAREE link."""
        n = 0
        while True:
            msg = link.poll_cue()
            if msg is None:
                return n
            n += self.add(msg) is not None

    def fresh(self, now: float | None = None) -> list[Cue]:
        now = self.clock() if now is None else now
        for tid in [t for t, c in self.cues.items() if c.age(now) > 4 * self.stale_s]:
            del self.cues[tid]
        return [c for c in self.cues.values() if c.age(now) <= self.stale_s]

    def last_known(self, track_id: int | None, within_s: float, now: float | None = None) -> Cue | None:
        """The last cue for a track even after it went stale, if no older than within_s: where
        the base's sensors last had the drone, when they have since lost it."""
        if track_id is None:
            return None
        now = self.clock() if now is None else now
        c = self.cues.get(track_id)
        return c if c is not None and c.age(now) <= within_s else None

    def get(self, track_id: int | None, now: float | None = None) -> Cue | None:
        if track_id is None:
            return None
        now = self.clock() if now is None else now
        c = self.cues.get(track_id)
        return c if c is not None and c.age(now) <= self.stale_s else None
