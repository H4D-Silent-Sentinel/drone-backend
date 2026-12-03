"""RC channel decoding for mode arbitration.

Pure functions from radio PWM microseconds. The Crossfire RX still feeds
the flight controller directly; this layer only reports whether the
companion is allowed to command.
"""

from __future__ import annotations

from dataclasses import dataclass

from on_drone.modes.manager import ModeInputs

PWM_MIN_US = 1000
PWM_MAX_US = 2000
PWM_CENTER_US = 1500
STICK_FULL_US = 500


@dataclass
class RcChannels:
    roll: int = 1500
    pitch: int = 1500
    yaw: int = 1500
    throttle: int = 1000
    mode_switch: int = 1000  # low = manual, high = autonomous
    lq: float = 100.0  # 0-100 if known


def _clamp_pwm(us: int) -> int:
    return max(PWM_MIN_US, min(PWM_MAX_US, us))


def stick_deflection(rc: RcChannels) -> float:
    """Max absolute deflection of roll/pitch/yaw from 1500, normalized 0-1 over 500us. Throttle excluded."""
    axes = (_clamp_pwm(rc.roll), _clamp_pwm(rc.pitch), _clamp_pwm(rc.yaw))
    deflection = max(abs(axis - PWM_CENTER_US) / STICK_FULL_US for axis in axes)
    return max(0.0, min(1.0, deflection))


def switch_is_autonomous(rc: RcChannels, threshold_us: int = 1700) -> bool:
    """True when mode_switch >= threshold."""
    return rc.mode_switch >= threshold_us


def to_mode_inputs(
    rc: RcChannels,
    *,
    has_track: bool,
    fc_healthy: bool = True,
    threshold_us: int = 1700,
    fc_guided: bool | None = None,
) -> ModeInputs:
    """Build ModeInputs for ModeManager.update."""
    return ModeInputs(
        switch_autonomous=switch_is_autonomous(rc, threshold_us),
        radio_lq=rc.lq,
        stick_deflection=stick_deflection(rc),
        has_track=has_track,
        fc_healthy=fc_healthy,
        fc_guided=fc_guided,
    )
