from on_drone.modes.manager import FlightMode, ModeInputs, ModeManager


def test_boot_is_manual():
    m = ModeManager()
    assert m.mode is FlightMode.MANUAL
    assert not m.companion_may_command()


def test_autonomous_requires_switch_and_track():
    m = ModeManager()
    mode = m.update(
        ModeInputs(
            switch_autonomous=True,
            has_track=True,
            radio_lq=90,
            fc_healthy=True,
            stick_deflection=0.0,
        )
    )
    assert mode is FlightMode.AUTONOMOUS
    assert m.companion_may_command()


def test_stick_breakout_forces_manual():
    m = ModeManager()
    m.update(ModeInputs(switch_autonomous=True, has_track=True, radio_lq=90))
    mode = m.update(
        ModeInputs(
            switch_autonomous=True,
            has_track=True,
            radio_lq=90,
            stick_deflection=0.5,
        )
    )
    assert mode is FlightMode.MANUAL
    assert m.reason == "stick_breakout"


def test_low_lq_forces_manual():
    m = ModeManager()
    mode = m.update(
        ModeInputs(switch_autonomous=True, has_track=True, radio_lq=10)
    )
    assert mode is FlightMode.MANUAL
    assert m.reason == "radio_lq_low"
