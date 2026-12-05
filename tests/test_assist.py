import math

from on_drone.control.assist import AssistConfig, PilotSticks, assist_command, deadzone
from on_drone.control.pursuit import CameraModel, PursuitConfig, PursuitController, TrackObservation
from on_drone.modes.manager import FlightMode, ModeInputs, ModeManager
from on_drone.modes.rc import RcChannels, pilot_sticks, to_mode_inputs

W, H, DT = 640.0, 480.0, 0.033


def box(bearing_deg, range_m=15.0):
    c = PursuitConfig(camera=CameraModel(hfov_deg=78.0))
    f = c.camera.focal_px(W)
    span = c.target_span_m * f / range_m
    cx = W / 2 + f * math.tan(math.radians(bearing_deg))
    return TrackObservation(cx - span / 2, H / 2 - span / 2, cx + span / 2, H / 2 + span / 2, W, H, 0.9, 1)


def test_pilot_flies_translation_and_assist_turns_onto_the_target():
    pursuit = PursuitController()
    pilot = PilotSticks(pitch=0.5, roll=-0.3, throttle=0.5)
    for _ in range(30):
        cmd = assist_command(pilot, pursuit, box(20), DT)
    assert cmd.pitch == deadzone(0.5, 0.05) and cmd.roll == deadzone(-0.3, 0.05)
    assert cmd.throttle == 0.0  # centered throttle holds height
    assert cmd.yaw > 0.2 and pursuit.yaw_by == "assist"


def test_pilot_yaw_past_override_wins_then_assist_resumes_smoothly():
    pursuit = PursuitController()
    for _ in range(30):
        assist_command(PilotSticks(), pursuit, box(20), DT)
    taken = assist_command(PilotSticks(yaw=-0.8), pursuit, box(20), DT)
    assert taken.yaw < -0.7 and pursuit.yaw_by == "pilot"
    back = assist_command(PilotSticks(), pursuit, box(20), DT)
    assert pursuit.yaw_by == "assist"
    assert back.yaw - taken.yaw <= pursuit.cfg.slew_yaw * DT * 3 + 1e-9  # ramps back from the pilot's yaw


def test_no_target_means_pilot_yaw():
    pursuit = PursuitController()
    cmd = assist_command(PilotSticks(yaw=0.15), pursuit, None, DT)
    assert pursuit.yaw_by == "pilot" and cmd.yaw > 0.1


def test_throttle_above_center_climbs():
    cmd = assist_command(PilotSticks(throttle=0.9), PursuitController(), None, DT)
    assert cmd.throttle > 0.5


def test_assist_mode_rules():
    m = ModeManager()
    on = dict(switch_autonomous=True, radio_lq=90)
    assert m.update(ModeInputs(**on, assist=True, stick_deflection=0.9, throttle=0.9)) is FlightMode.ASSIST
    assert m.companion_may_command()  # no track needed, sticks are not a breakout
    assert m.update(ModeInputs(**on, has_track=True)) is FlightMode.MANUAL and m.reason == "assist_off"
    assert m.update(ModeInputs(**on, has_track=True)) is FlightMode.MANUAL and m.reason == "breakout_latched"
    m.update(ModeInputs(radio_lq=90))  # switch low
    assert m.update(ModeInputs(**on, has_track=True)) is FlightMode.AUTONOMOUS


def test_full_auto_to_assist_is_immediate_and_fc_out_of_guided_wins():
    m = ModeManager()
    on = dict(switch_autonomous=True, radio_lq=90, has_track=True)
    assert m.update(ModeInputs(**on)) is FlightMode.AUTONOMOUS
    assert m.update(ModeInputs(**on, assist=True)) is FlightMode.ASSIST
    assert m.update(ModeInputs(**on, assist=True, fc_guided=False)) is FlightMode.MANUAL


def test_rc_pilot_sticks_follow_ardupilot_conventions():
    s = pilot_sticks(RcChannels(roll=2000, pitch=1000, yaw=1250, throttle=1500))
    assert s.roll == 1.0 and s.pitch == 1.0 and s.yaw == -0.5 and s.throttle == 0.5  # pitch forward = low PWM
    assert to_mode_inputs(RcChannels(mode_switch=1800, assist=1900), has_track=False).assist
    assert not to_mode_inputs(RcChannels(mode_switch=1800), has_track=False).assist
