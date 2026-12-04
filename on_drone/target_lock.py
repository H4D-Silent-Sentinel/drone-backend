"""Which YOLO detection the pursuer is allowed to fly on.

A lock starts only on a target that is confirmed:
  * verify on (default): the VLM verifier marked it `confirmed`;
  * verify off (bench, no VLM): YOLO has tracked the same ID for `min_frames`
    frames in a row at `min_conf` or better. On the v4 weights, drone tracks sit
    at 0.75-0.90 confidence and close seagulls at 0.30-0.40 with rare spikes past
    0.5; at 5 frames >= 0.5 a gull still got locked, so the gate is 8 >= 0.65.
    This is a bench convenience: fly with the VLM check on.

Once locked, the same track ID is kept while it is visible, even while the
verifier re-reviews it (`pending` after the box grows as the chaser closes in),
until it is `rejected` or has been out of view for `lose_s`. A lost lock is
never handed to another detection without that one being confirmed first.
"""

from __future__ import annotations

import time

CONFIRMED, REJECTED = "confirmed", "rejected"


class TargetLock:
    def __init__(self, require_verified: bool = True, min_frames: int = 8, min_conf: float = 0.65,
                 lose_s: float = 1.0, clock=time.monotonic) -> None:
        self.require_verified = require_verified
        self.min_frames, self.min_conf, self.lose_s = min_frames, min_conf, lose_s
        self.clock = clock
        self.locked_id: int | None = None
        self._last_seen = 0.0
        self._streak: dict[int, int] = {}

    def reset(self) -> None:
        self.locked_id, self._streak = None, {}

    def _confirmed(self, t: dict) -> bool:
        if self.require_verified:
            return (t.get("verification") or {}).get("status") == CONFIRMED
        return self._streak.get(t.get("id"), 0) >= self.min_frames

    def update(self, targets: list[dict], now: float | None = None) -> dict | None:
        """The detection to fly on this frame, or None (nothing confirmed, or the lock is out of view)."""
        now = self.clock() if now is None else now
        ids = {t.get("id") for t in targets if t.get("id") is not None}
        self._streak = {tid: self._streak.get(tid, 0) + 1 for tid in ids
                        if any(t.get("id") == tid and float(t.get("conf") or 0) >= self.min_conf for t in targets)}

        if self.locked_id is not None:
            mine = next((t for t in targets if t.get("id") == self.locked_id), None)
            if mine is not None and (mine.get("verification") or {}).get("status") != REJECTED:
                self._last_seen = now
                return mine
            if mine is not None or now - self._last_seen > self.lose_s:
                self.locked_id = None  # rejected, or gone too long: a new lock needs confirming
            else:
                return None  # briefly out of view: the pursuer coasts, nothing else is picked

        confirmed = [t for t in targets if t.get("id") is not None and self._confirmed(t)]
        if not confirmed:
            return None
        best = max(confirmed, key=lambda t: float(t.get("conf") or 0))
        self.locked_id, self._last_seen = best["id"], now
        return best
