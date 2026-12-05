"""Which YOLO detection the pursuer is allowed to fly on.

Starting a lock needs a steady YOLO track plus ONE independent check:
  * the VLM verifier marked it `confirmed`, or
  * it sits where a ROAREE cue says a drone is (radar / acoustic, which a bird
    or kite does not fool the way it fools a camera): `cue_frames` frames in a
    row at `cue_conf` or better, inside the cue's bearing gate. This is for drones
    too small for the VLM to review (under 12 px): boxes the VLM can review wait
    for its verdict, because up close a cue's bearing gate is wide enough to take
    in a bird flying near the drone.
  * verify off (bench, no VLM): `min_frames` frames in a row at `min_conf` or
    better. On the v4 weights, drone tracks sit at 0.75-0.90 confidence and
    close seagulls at 0.30-0.40 with rare spikes past 0.5; at 5 frames >= 0.5 a
    gull still got locked, so the gate is 8 >= 0.65. Fly with the VLM on.

Keeping a lock is lenient, because losing a real drone is the costlier mistake:
  * the same track ID is kept while visible, through VLM re-reviews (`pending`);
  * one VLM rejection does not drop it: the verifier is asked to look again at
    once, and only a second rejection in a row drops it. A rejection while a
    ROAREE cue still puts a drone on that track does not count;
  * out of view for `lose_s` drops it. While the locked drone is briefly hidden,
    nothing else is picked.
"""

from __future__ import annotations

import math
import time

CONFIRMED, REJECTED = "confirmed", "rejected"


class TargetLock:
    def __init__(self, require_verified: bool = True, min_frames: int = 8, min_conf: float = 0.65,
                 lose_s: float = 1.0, cue_frames: int = 4, cue_conf: float = 0.4, rejections_to_drop: int = 2,
                 clock=time.monotonic) -> None:
        self.require_verified = require_verified
        self.min_frames, self.min_conf, self.lose_s = min_frames, min_conf, lose_s
        self.cue_frames, self.cue_conf = cue_frames, cue_conf
        self.rejections_to_drop = rejections_to_drop
        self.clock = clock
        self.locked_id: int | None = None
        self.reason: str | None = None  # why the current lock started: "vlm", "cue" or "yolo"
        self.rejections = 0
        self.recheck = None  # optional callback(track_id): ask the verifier to look again now
        # optional callback() -> (cx, cy, gate_px, span_px) | None: where the locked drone should be in this
        # frame (FlightLoop.predict_box). With it, a new YOLO ID there takes over the lock (handover_s).
        self.predict = None
        self.handover_s = 2.0
        self.handover_conf = 0.55  # v4 rates drones 0.75-0.90 and gulls 0.30-0.40: a handover needs a drone-like score
        self.handovers = 0
        self._last_status: str | None = None
        self._last_seen = 0.0
        self._streak: dict[int, int] = {}
        self._cue_streak: dict[int, int] = {}

    def reset(self) -> None:
        self.locked_id, self.reason, self.rejections, self._last_status = None, None, 0, None
        self._streak, self._cue_streak = {}, {}

    @staticmethod
    def _status(t: dict) -> str | None:
        return (t.get("verification") or {}).get("status")

    def _confirmation(self, t: dict) -> str | None:
        tid = t.get("id")
        if self._status(t) == CONFIRMED:
            return "vlm"
        # the cue vouches only for what the VLM can't review (too small); bigger boxes wait for the VLM
        if self._cue_streak.get(tid, 0) >= self.cue_frames and (
                not self.require_verified or self._status(t) in (None, "unverified", "error")):
            return "cue"
        if not self.require_verified and self._streak.get(tid, 0) >= self.min_frames:
            return "yolo"
        return None

    def update(self, targets: list[dict], now: float | None = None, cue_match=None) -> dict | None:
        """The detection to fly on this frame, or None (nothing confirmed, or the lock is out of view).

        cue_match(target) -> bool: whether a fresh ROAREE cue puts a drone on this detection."""
        now = self.clock() if now is None else now
        matched = {t.get("id") for t in targets if cue_match is not None and t.get("id") is not None
                   and cue_match(t)}
        self._streak = self._count(targets, self._streak, self.min_conf)
        self._cue_streak = self._count([t for t in targets if t.get("id") in matched], self._cue_streak,
                                       self.cue_conf)

        if self.locked_id is not None:
            mine = next((t for t in targets if t.get("id") == self.locked_id), None)
            if mine is not None:
                status = self._status(mine)
                if status == CONFIRMED:
                    self.rejections = 0
                elif status == REJECTED and self._last_status != REJECTED and self.locked_id not in matched:
                    self.rejections += 1  # a new rejection verdict
                    if self.rejections < self.rejections_to_drop and self.recheck is not None:
                        self.recheck(self.locked_id)
                self._last_status = status
                if self.rejections < self.rejections_to_drop:
                    self._last_seen = now
                    return mine
                self.locked_id = None  # rejected twice in a row: not a drone
            else:
                took = self._handover(targets, now)
                if took is not None:
                    return took
                window = self.lose_s + (self.handover_s if self.predict is not None else 0.0)
                if now - self._last_seen <= window:
                    return None  # briefly out of view: the pursuer coasts, nothing else is picked
                self.locked_id = None  # gone too long: a new lock needs confirming
            self.reason, self.rejections, self._last_status = None, 0, None

        candidates = [(t, self._confirmation(t)) for t in targets if t.get("id") is not None]
        candidates = [(t, why) for t, why in candidates if why is not None and self._status(t) != REJECTED]
        if not candidates:
            return None
        best, why = max(candidates, key=lambda c: (c[1] == "vlm" or c[1] == "cue", float(c[0].get("conf") or 0)))
        self.locked_id, self.reason, self._last_seen = best["id"], why, now
        self.rejections, self._last_status = 0, self._status(best)
        return best

    def _handover(self, targets: list[dict], now: float) -> dict | None:
        """The locked track vanished: YOLO's tracker often gives the same drone a new ID after a miss
        or a hard turn. A detection where the drone should be (from our own motion and its last fix),
        of about its size, not rejected by the VLM, carries the lock on."""
        if self.predict is None or now - self._last_seen > self.lose_s + self.handover_s:
            return None
        p = self.predict()
        if p is None:
            return None
        cx, cy, gate, span = p
        best, best_d = None, None
        for t in targets:
            if t.get("id") is None or t.get("id") == self.locked_id or self._status(t) == REJECTED \
                    or float(t.get("conf") or 0) < self.handover_conf:
                continue
            x1, y1, x2, y2 = t["box"]
            d = math.hypot((x1 + x2) / 2 - cx, (y1 + y2) / 2 - cy)
            size = max(x2 - x1, y2 - y1)
            if d <= gate and (span <= 0 or 0.5 <= size / max(span, 1.0) <= 2.0) and (best_d is None or d < best_d):
                best, best_d = t, d
        if best is None:
            return None
        self.locked_id, self._last_seen, self._last_status = best["id"], now, self._status(best)
        self.handovers += 1
        return best

    @staticmethod
    def _count(targets: list[dict], streak: dict[int, int], min_conf: float) -> dict[int, int]:
        ok = {t.get("id") for t in targets if t.get("id") is not None and float(t.get("conf") or 0) >= min_conf}
        return {tid: streak.get(tid, 0) + 1 for tid in ok}
