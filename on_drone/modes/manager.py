"""Manual vs autonomous arbitration.

Manual override is a hardware property of the Crossfire RX → FC path.
This module only decides whether the companion computer is allowed to
inject stick commands. It never gates the radio.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from time import monotonic


class FlightMode(str, Enum):
    MANUAL = "manual"
    AUTONOMOUS = "autonomous"


@dataclass
class ModeInputs:
    """Signals sampled each control tick."""

    switch_autonomous: bool = False
    radio_lq: float = 100.0  # 0–100, Crossfire link quality
    stick_deflection: float = 0.0  # max |axis| on roll/pitch/yaw/throttle, 0–1
    has_track: bool = False
    fc_healthy: bool = True
    # The FC's own mode: True = GUIDED (the pilot put it there with the Tango switch),
    # False = any other mode, None = this backend can't tell (null bench backend).
    fc_guided: bool | None = None


@dataclass
class ModeConfig:
    min_lq: float = 50.0
    stick_breakout: float = 0.25
    lost_track_hold_s: float = 1.0


class ModeManager:
    """Decide whether companion injection is allowed."""

    def __init__(self, config: ModeConfig | None = None) -> None:
        self.config = config or ModeConfig()
        self.mode = FlightMode.MANUAL
        self._lost_track_since: float | None = None
        self.reason = "boot_manual"

    def update(self, inputs: ModeInputs) -> FlightMode:
        cfg = self.config

        if not inputs.fc_healthy:
            return self._set(FlightMode.MANUAL, "fc_unhealthy")
        if inputs.fc_guided is False:  # the pilot (or a failsafe) has the aircraft
            return self._set(FlightMode.MANUAL, "fc_not_guided")
        if inputs.radio_lq < cfg.min_lq:
            return self._set(FlightMode.MANUAL, "radio_lq_low")
        if inputs.stick_deflection >= cfg.stick_breakout:
            return self._set(FlightMode.MANUAL, "stick_breakout")
        if not inputs.switch_autonomous:
            return self._set(FlightMode.MANUAL, "switch_manual")

        if inputs.has_track:
            self._lost_track_since = None
            return self._set(FlightMode.AUTONOMOUS, "tracking")

        now = monotonic()
        if self._lost_track_since is None:
            self._lost_track_since = now
        if now - self._lost_track_since > cfg.lost_track_hold_s:
            return self._set(FlightMode.MANUAL, "lost_track")
        # Brief coast: stay autonomous but caller should send hold sticks.
        return self._set(FlightMode.AUTONOMOUS, "lost_track_hold")

    def companion_may_command(self) -> bool:
        return self.mode is FlightMode.AUTONOMOUS

    def _set(self, mode: FlightMode, reason: str) -> FlightMode:
        self.mode = mode
        self.reason = reason
        return mode
