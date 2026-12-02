"""A locked target moving across a fixed camera frame.

Used on the bench so the pursuit loop can command the mock flight controller
without a camera. The box orbits the center; the sticks chase it back.
"""

from __future__ import annotations

import math

from on_drone.vision.tracker import VisionTrack

FRAME_W = 640.0
FRAME_H = 480.0


def simulated_track(t: float, track_id: int = 7) -> VisionTrack:
    cx = FRAME_W / 2 + math.sin(t * 0.8) * 160
    cy = FRAME_H / 2 + math.cos(t * 0.55) * 110
    half = 22.0
    return VisionTrack(
        track_id=track_id,
        x1=cx - half,
        y1=cy - half,
        x2=cx + half,
        y2=cy + half,
        conf=0.9,
        label="drone",
    )
