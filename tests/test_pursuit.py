from on_drone.control.pursuit import PursuitController, TrackObservation


def test_centered_target_near_neutral():
    ctrl = PursuitController()
    track = TrackObservation(x1=300, y1=220, x2=340, y2=260, frame_w=640, frame_h=480)
    cmd = ctrl.step(track, dt=0.033)
    assert abs(cmd.yaw) < 0.2
    assert abs(cmd.roll) < 0.2


def test_target_right_commands_positive_yaw():
    ctrl = PursuitController()
    track = TrackObservation(x1=500, y1=220, x2=560, y2=280, frame_w=640, frame_h=480)
    cmd = ctrl.step(track, dt=0.033)
    assert cmd.yaw > 0


def test_none_track_is_hold():
    ctrl = PursuitController()
    cmd = ctrl.step(None, dt=0.033)
    assert cmd.roll == 0 and cmd.pitch == 0 and cmd.yaw == 0
