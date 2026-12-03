"""Yaw assist: the pilot flies, the companion keeps the camera on the target.

In ASSIST the flight controller is in GUIDED, so it ignores the radio sticks and
flies the companion's setpoints. The companion builds those from the pilot's own
sticks (as the FC hears them over Crossfire, or from tango fly on the bench):

  pitch, roll   pilot's sticks -> forward / sideways speed (deadzone, else straight through)
  throttle      centered stick holds height; above/below center climbs/sinks
  yaw           the pursuit controller's yaw, turning onto the target, while the
                pilot's yaw stick stays under `yaw_override`. Push the yaw stick past it
                and the pilot's yaw goes straight through; let go and the assist takes
                yaw back smoothly from where the pilot left it. With no target (or after
                the coast window) the pilot's yaw stick is used.

To leave assist entirely: assist switch off (hands back to LOITER) or mode switch
out of GUIDED (the FC stops listening at once).
"""

from __future__ import annotations

from dataclasses import dataclass

from on_drone.control.pursuit import PursuitController, TrackObservation
from on_drone.fc_interface.base import StickCommand


@dataclass
class PilotSticks:
    roll: float = 0.0  # -1..1, > 0 = right
    pitch: float = 0.0  # -1..1, > 0 = forward
    yaw: float = 0.0  # -1..1, > 0 = turn right
    throttle: float = 0.5  # 0..1, 0.5 = hold height


@dataclass
class AssistConfig:
    deadzone: float = 0.05
    throttle_deadzone: float = 0.1  # around center, so a resting throttle holds height
    yaw_override: float = 0.25  # pilot's yaw stick past this takes yaw back


def deadzone(value: float, dz: float) -> float:
    mag = abs(value)
    if mag <= dz:
        return 0.0
    mag = min(1.0, (mag - dz) / (1.0 - dz))
    return mag if value > 0 else -mag


def assist_command(pilot: PilotSticks, pursuit: PursuitController, track: TrackObservation | None,
                   dt: float, cfg: AssistConfig | None = None) -> StickCommand:
    """One tick of yaw assist. Sets `pursuit.yaw_by` to "assist" or "pilot"."""
    cfg = cfg or AssistConfig()
    pc = pursuit.cfg
    pitch = deadzone(pilot.pitch, cfg.deadzone)
    roll = deadzone(pilot.roll, cfg.deadzone)
    climb = deadzone((pilot.throttle - 0.5) * 2.0, cfg.throttle_deadzone)
    pilot_yaw = deadzone(pilot.yaw, cfg.deadzone)

    pursuit.last_fwd_mps = pitch * pc.max_speed_mps  # our real forward speed, for its range-rate estimate
    pursuit.step(track, dt)  # keeps bearing / range estimates and its own yaw demand current
    has_target = pursuit.bearing.x is not None
    if abs(pilot.yaw) >= cfg.yaw_override or not has_target:
        yaw, pursuit.yaw_by = pilot_yaw, "pilot"
        pursuit.last_yaw_dps = yaw * pc.max_yaw_rate_dps  # we really turn at the pilot's rate
    else:
        yaw, pursuit.yaw_by = pursuit.out.yaw, "assist"
    pursuit.out = StickCommand(yaw=yaw)  # the assist resumes from the yaw actually flown
    return StickCommand(roll=roll, pitch=pitch, yaw=yaw, throttle=climb)
