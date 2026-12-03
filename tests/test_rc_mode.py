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


def test_throttle_position_and_standoff_knob():
    from on_drone.modes.rc import standoff_from_rc, throttle_position
    assert throttle_position(RcChannels(throttle=1000)) == 0.0
    assert throttle_position(RcChannels(throttle=1500)) == 0.5
    assert to_mode_inputs(RcChannels(throttle=2000), has_track=True).throttle == 1.0
    assert standoff_from_rc(RcChannels(), 8, 40) is None
    assert standoff_from_rc(RcChannels(standoff=1500), 8, 40) == 24.0
