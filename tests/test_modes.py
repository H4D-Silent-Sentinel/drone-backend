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


def _on(**kw):
    base = dict(switch_autonomous=True, has_track=True, radio_lq=90)
    base.update(kw)
    return ModeInputs(**base)


def test_breakout_stays_manual_until_switch_cycled():
    m = ModeManager()
    assert m.update(_on()) is FlightMode.AUTONOMOUS
    m.update(_on(stick_deflection=0.6))
    assert m.update(_on(stick_deflection=0.0)) is FlightMode.MANUAL  # sticks released: no surprise re-engage
    assert m.reason == "breakout_latched"
    m.update(_on(switch_autonomous=False))
    assert m.update(_on()) is FlightMode.AUTONOMOUS


def test_fc_leaving_guided_clears_the_latch():
    m = ModeManager()
    m.update(_on(fc_guided=True))
    m.update(_on(fc_guided=True, stick_deflection=0.6))
    assert m.update(_on(fc_guided=False)) is FlightMode.MANUAL  # hand_back put it in LOITER
    assert m.update(_on(fc_guided=True)) is FlightMode.AUTONOMOUS  # pilot flipped back to GUIDED


def test_throttle_position_at_engage_is_not_a_breakout_but_moving_it_is():
    m = ModeManager()
    assert m.update(_on(throttle=0.0)) is FlightMode.AUTONOMOUS  # wherever it sits when armed
    assert m.update(_on(throttle=0.05)) is FlightMode.AUTONOMOUS  # noise / small bump
    assert m.update(_on(throttle=0.3)) is FlightMode.MANUAL
    assert m.reason == "stick_breakout"


def test_lost_track_coasts_then_hands_back():
    t = [0.0]
    m = ModeManager(clock=lambda: t[0])
    m.update(_on())
    assert m.update(_on(has_track=False)) is FlightMode.AUTONOMOUS and m.reason == "lost_track_hold"
    t[0] = 2.5
    assert m.update(_on(has_track=False)) is FlightMode.MANUAL and m.reason == "lost_track"
    assert m.update(_on()) is FlightMode.AUTONOMOUS  # reacquired with the switch still high


def test_lost_tango_link_latches_until_switch_cycled():
    m = ModeManager()
    assert m.update(_on(link_lost=True)) is FlightMode.MANUAL and m.reason == "tango_link_lost"
    assert m.update(_on()) is FlightMode.MANUAL and m.reason == "breakout_latched"
    m.update(_on(switch_autonomous=False))
    assert m.update(_on()) is FlightMode.AUTONOMOUS
