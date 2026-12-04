"""UDP JSON bridge to ROAREE / sentinel (ports 47010 / 47011).

Matches sentinel/docs/jetson-interface.md so the pursuer shows up as a
moving camera (`src: chaser-1`) on the operator dashboard.
"""

from __future__ import annotations

import json
import socket
import time
from dataclasses import dataclass
from typing import Any


@dataclass
class RoareeEndpoints:
    visual_host: str = "255.255.255.255"
    visual_port: int = 47010
    cue_bind: str = "0.0.0.0"
    cue_port: int = 47011


def sticks_payload(cmd) -> dict[str, float]:
    """Sticks as flown. Throttle is the signed climb command (-1 sink .. 1 climb) that
    the pursuit and the MAVLink backend use, so a descent is not shown as 0."""
    clamped = cmd.clamped()
    return {
        "roll": round(clamped.roll, 4),
        "pitch": round(clamped.pitch, 4),
        "yaw": round(clamped.yaw, 4),
        "throttle": round(max(-1.0, min(1.0, cmd.throttle)), 4),
    }


def track_payload(track, frame_w: float = 640.0, frame_h: float = 480.0,
                  range_m: float | None = None) -> dict[str, Any]:
    width = max(frame_w, 1.0)
    height = max(frame_h, 1.0)
    out = {
        "id": track.track_id,
        "bbox": [
            round(track.x1 / width, 4),
            round(track.y1 / height, 4),
            round((track.x2 - track.x1) / width, 4),
            round((track.y2 - track.y1) / height, 4),
        ],
        "conf": round(track.conf, 3),
        "class": getattr(track, "label", "drone"),
    }
    if range_m is not None:
        out["range_m"] = round(range_m, 1)
    return out


def build_visual(
    src: str,
    seq: int,
    tracks: list[dict[str, Any]] | None = None,
    sensor: dict[str, Any] | None = None,
    mode: str | None = None,
    mode_reason: str | None = None,
    sticks: dict[str, float] | None = None,
    now: float | None = None,
) -> dict[str, Any]:
    msg: dict[str, Any] = {
        "v": 1,
        "type": "visual",
        "src": src,
        "t": time.time() if now is None else now,
        "seq": seq,
        "tracks": tracks or [],
    }
    if sensor:
        msg["sensor"] = sensor
    pursuer: dict[str, Any] = {}
    if mode is not None:
        pursuer["mode"] = mode
        pursuer["reason"] = mode_reason
    if sticks is not None:
        pursuer["sticks"] = sticks
    if pursuer:
        msg["pursuer"] = pursuer
    return msg


class RoareeLink:
    def __init__(
        self,
        src: str = "chaser-1",
        endpoints: RoareeEndpoints | None = None,
        listen: bool = True,
    ) -> None:
        self.src = src
        self.endpoints = endpoints or RoareeEndpoints()
        self._seq = 0
        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self._rx = None
        if listen:
            self._rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._rx.bind((self.endpoints.cue_bind, self.endpoints.cue_port))
            self._rx.settimeout(0.0)

    def close(self) -> None:
        self._tx.close()
        if self._rx is not None:
            self._rx.close()

    def send_visual(
        self,
        tracks: list[dict[str, Any]] | None = None,
        sensor: dict[str, Any] | None = None,
        mode: str | None = None,
        mode_reason: str | None = None,
        sticks: dict[str, float] | None = None,
    ) -> None:
        self._seq += 1
        msg = build_visual(
            self.src, self._seq, tracks, sensor, mode, mode_reason, sticks,
        )
        payload = json.dumps(msg, separators=(",", ":")).encode()
        self._tx.sendto(payload, (self.endpoints.visual_host, self.endpoints.visual_port))

    def poll_cue(self) -> dict[str, Any] | None:
        if self._rx is None:
            return None
        try:
            data, _addr = self._rx.recvfrom(65535)
        except BlockingIOError:
            return None
        except OSError:
            return None
        try:
            msg = json.loads(data.decode())
        except (UnicodeDecodeError, json.JSONDecodeError):
            return None
        if not isinstance(msg, dict):
            return None
        return msg
