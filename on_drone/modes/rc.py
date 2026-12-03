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
    standoff: int | None = None  # optional knob/slider channel for the follow distance


def _clamp_pwm(us: int) -> int:
    return max(PWM_MIN_US, min(PWM_MAX_US, us))


def stick_deflection(rc: RcChannels) -> float:
    """Max absolute deflection of roll/pitch/yaw from 1500, normalized 0-1 over 500us. Throttle excluded."""
    axes = (_clamp_pwm(rc.roll), _clamp_pwm(rc.pitch), _clamp_pwm(rc.yaw))
    deflection = max(abs(axis - PWM_CENTER_US) / STICK_FULL_US for axis in axes)
    return max(0.0, min(1.0, deflection))


def throttle_position(rc: RcChannels) -> float:
    """Throttle stick 0 (1000 us, idle) .. 1 (2000 us, full)."""
    return (_clamp_pwm(rc.throttle) - PWM_MIN_US) / (PWM_MAX_US - PWM_MIN_US)


def standoff_from_rc(rc: RcChannels, min_m: float, max_m: float) -> float | None:
    """The standoff knob (1000..2000 us) mapped onto min_m..max_m, or None if not mapped."""
    if rc.standoff is None:
        return None
    return min_m + (_clamp_pwm(rc.standoff) - PWM_MIN_US) / (PWM_MAX_US - PWM_MIN_US) * (max_m - min_m)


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
        throttle=throttle_position(rc),
    )
