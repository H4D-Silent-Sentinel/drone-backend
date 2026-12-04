"""Manual vs autonomous arbitration.

Manual override is a hardware property of the Crossfire RX → FC path.
This module only decides whether the companion computer is allowed to
inject stick commands. It never gates the radio.

Takeover rules (the pilot always wins):
  * roll, pitch or yaw at or past `stick_breakout`, or the throttle stick moved
    by `stick_breakout` (on the -1..1 stick scale) from where it was when
    autonomy engaged, forces MANUAL;
  * after a breakout autonomy stays off ("breakout_latched") until the pilot
    re-arms on purpose: the mode switch seen low, or the FC seen out of GUIDED
    (hand_back puts it in LOITER; flipping back to GUIDED is the pilot's act).
    A stick correction is never followed by a surprise re-engage;
  * on the bench path, losing tango fly latches the same way.

A fresh ROAREE cue counts like a track ("following_cue"): the pursuer flies to where
the base sensors put the drone, and keeps after it while it is hidden from the camera.

Yaw assist (ASSIST): with the mode switch at autonomous (GUIDED) and the assist
switch on, the pilot flies forward, sideways and climb through the companion
while it keeps the camera turned onto the target. Roll, pitch and throttle are
the pilot's in this mode, so they are not breakouts; the pilot takes yaw back on
that axis alone by pushing the yaw stick (see on_drone/control/assist.py). No
track is needed. Turning assist off hands the aircraft back like a breakout
("assist_off"): reaching full autonomy from assist takes a switch cycle, while
handing more control to the pilot is always immediate.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from time import monotonic


class FlightMode(str, Enum):
    MANUAL = "manual"
    AUTONOMOUS = "autonomous"
    ASSIST = "assist"  # pilot flies, companion holds yaw on the target


@dataclass
class ModeInputs:
    """Signals sampled each control tick."""

    switch_autonomous: bool = False
    radio_lq: float = 100.0  # 0–100, Crossfire link quality
    stick_deflection: float = 0.0  # max |axis| on roll/pitch/yaw, 0–1
    has_track: bool = False
    fc_healthy: bool = True
    # The FC's own mode: True = GUIDED (the pilot put it there with the Tango switch),
    # False = any other mode, None = this backend can't tell (null bench backend).
    fc_guided: bool | None = None
    throttle: float | None = None  # pilot's throttle stick 0 (idle) .. 1 (full), None if unknown
    link_lost: bool = False  # bench path: tango fly not heard (unplugged, stale, or never started)
    assist: bool = False  # the pilot's assist switch is on
    has_cue: bool = False  # a fresh ROAREE cue to fly on (target not in the camera)


@dataclass
class ModeConfig:
    min_lq: float = 50.0
    stick_breakout: float = 0.25
    lost_track_hold_s: float = 2.0  # coast toward where the target went before handing back


class ModeManager:
    """Decide whether companion injection is allowed."""

    def __init__(self, config: ModeConfig | None = None, clock=monotonic) -> None:
        self.config = config or ModeConfig()
        self.clock = clock
        self.mode = FlightMode.MANUAL
        self._lost_track_since: float | None = None
        self._latched = False
        self._engaged_throttle: float | None = None
        self._had_track = False  # a target was seen since autonomy engaged
        self.reason = "boot_manual"

    def update(self, inputs: ModeInputs) -> FlightMode:
        cfg = self.config

        if not inputs.fc_healthy:
            return self._manual("fc_unhealthy")
        if inputs.fc_guided is False:  # the pilot (or a failsafe) has the aircraft
            self._latched = False  # re-entering GUIDED is the pilot's deliberate re-arm
            return self._manual("fc_not_guided")
        if inputs.radio_lq < cfg.min_lq:
            return self._manual("radio_lq_low")
        if inputs.link_lost:
            self._latched = True  # when it comes back, the pilot re-arms with the switch
            return self._manual("tango_link_lost")
        if inputs.assist and inputs.switch_autonomous:
            self._lost_track_since = None
            self._engaged_throttle = None
            return self._set(FlightMode.ASSIST, "assist")
        if self.mode is FlightMode.ASSIST:  # assist switched off (or mode switch dropped): pilot's aircraft
            self._latched = inputs.switch_autonomous
            return self._manual("assist_off" if inputs.switch_autonomous else "switch_manual")
        if self._breakout(inputs):
            self._latched = True
            return self._manual("stick_breakout")
        if not inputs.switch_autonomous:
            self._latched = False
            return self._manual("switch_manual")
        if self._latched:
            return self._manual("breakout_latched")

        if self._engaged_throttle is None and inputs.throttle is not None:
            self._engaged_throttle = inputs.throttle
        if inputs.has_track:
            self._lost_track_since = None
            self._had_track = True
            return self._set(FlightMode.AUTONOMOUS, "tracking")
        if inputs.has_cue:  # base sensors know where it is: fly there / keep after it while hidden
            self._lost_track_since = None
            self._had_track = True
            return self._set(FlightMode.AUTONOMOUS, "following_cue")
        if not self._had_track:  # nothing to follow yet: don't take the aircraft just to hover
            return self._manual("lost_track" if self.reason == "lost_track" else "no_track")

        now = self.clock()
        if self._lost_track_since is None:
            self._lost_track_since = now
        if now - self._lost_track_since > cfg.lost_track_hold_s:
            return self._manual("lost_track")
        # Brief coast: stay autonomous; the pursuit controller steers toward where the target went.
        return self._set(FlightMode.AUTONOMOUS, "lost_track_hold")

    def throttle_moved(self, inputs: ModeInputs) -> float:
        """How far the throttle stick moved since autonomy engaged, on the -1..1 stick scale."""
        if self._engaged_throttle is None or inputs.throttle is None:
            return 0.0
        return abs(inputs.throttle - self._engaged_throttle) * 2.0

    def companion_may_command(self) -> bool:
        return self.mode in (FlightMode.AUTONOMOUS, FlightMode.ASSIST)

    def _breakout(self, inputs: ModeInputs) -> bool:
        limit = self.config.stick_breakout
        return inputs.stick_deflection >= limit or self.throttle_moved(inputs) >= limit

    def _manual(self, reason: str) -> FlightMode:
        self._engaged_throttle = None
        self._had_track = False
        if reason != "lost_track":
            self._lost_track_since = None
        return self._set(FlightMode.MANUAL, reason)

    def _set(self, mode: FlightMode, reason: str) -> FlightMode:
        self.mode = mode
        self.reason = reason
        return mode
