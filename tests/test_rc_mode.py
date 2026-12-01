from on_drone.modes.rc import (
    RcChannels,
    stick_deflection,
    switch_is_autonomous,
    to_mode_inputs,
)


def test_centered_sticks_switch_low():
    rc = RcChannels()
    assert stick_deflection(rc) == 0.0
    assert switch_is_autonomous(rc) is False


def test_switch_high_is_autonomous():
    rc = RcChannels(mode_switch=1800)
    assert switch_is_autonomous(rc) is True


def test_full_roll_high_is_full_deflection():
    rc = RcChannels(roll=2000)
    assert stick_deflection(rc) == 1.0


def test_full_roll_low_is_full_deflection():
    rc = RcChannels(roll=1000)
    assert stick_deflection(rc) == 1.0


def test_to_mode_inputs_passes_track_and_lq():
    rc = RcChannels(lq=72.5, mode_switch=1800)
    inputs = to_mode_inputs(rc, has_track=True, fc_healthy=False)
    assert inputs.has_track is True
    assert inputs.radio_lq == 72.5
    assert inputs.switch_autonomous is True
    assert inputs.fc_healthy is False
    assert inputs.stick_deflection == 0.0


def test_extreme_pwm_clamps_to_full_deflection():
    rc = RcChannels(roll=2500)
    assert stick_deflection(rc) == 1.0
    assert stick_deflection(rc) <= 1.0
