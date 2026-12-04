from on_drone.fc_interface.base import StickCommand, create_backend


def test_null_backend_stores_command():
    fc = create_backend("null")
    fc.connect()
    fc.send_sticks(StickCommand(roll=0.5, pitch=-0.25, yaw=0.1, throttle=0.4))
    assert fc.last is not None
    assert fc.last.roll == 0.5
    assert fc.healthy()
    fc.close()
    assert not fc.healthy()


def test_unknown_backend_raises():
    try:
        create_backend("weird")
        assert False, "expected ValueError"
    except ValueError as exc:
        assert "unknown FC backend" in str(exc)


def test_unbuilt_backends_refuse_instead_of_pretending():
    import pytest
    from on_drone.fc_interface.base import create_backend
    for name in ("msp", "crsf"):
        fc = create_backend(name)
        with pytest.raises(NotImplementedError):
            fc.connect()
        assert fc.healthy() is False
