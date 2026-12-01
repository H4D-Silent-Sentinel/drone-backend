import json
import socket

from on_drone.control.pursuit import PursuitController, TrackObservation
from on_drone.sim_track import FRAME_H, FRAME_W, simulated_track
from on_drone.telemetry.roaree_link import (
    RoareeEndpoints,
    RoareeLink,
    build_visual,
    sticks_payload,
    track_payload,
)


def test_right_of_center_commands_positive_yaw():
    track = TrackObservation(
        x1=420, y1=200, x2=500, y2=280, frame_w=640, frame_h=480
    )
    assert track.cx > 640 / 2
    cmd = PursuitController().step(track, dt=0.033)
    assert cmd.yaw > 0


def test_simulated_track_stays_inside_frame():
    track = simulated_track(0.4)
    assert 0 <= track.x1 < track.x2 <= FRAME_W
    assert 0 <= track.y1 < track.y2 <= FRAME_H


def test_build_visual_includes_sticks_and_bbox():
    track = simulated_track(1.1)
    obs = TrackObservation(
        x1=track.x1,
        y1=track.y1,
        x2=track.x2,
        y2=track.y2,
        frame_w=FRAME_W,
        frame_h=FRAME_H,
        conf=track.conf,
        track_id=track.track_id,
    )
    cmd = PursuitController().step(obs, dt=0.033)
    msg = build_visual(
        "chaser-1",
        1,
        sticks=sticks_payload(cmd),
        tracks=[track_payload(track)],
    )
    assert msg["type"] == "visual"
    assert "yaw" in msg["pursuer"]["sticks"]
    assert msg["tracks"][0]["bbox"]


def test_send_visual_does_not_bind_cue_port():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    host, port = rx.getsockname()
    assert port not in (47010, 47011)
    link = RoareeLink(
        listen=False,
        endpoints=RoareeEndpoints(
            visual_host=host,
            visual_port=port,
            cue_bind="127.0.0.1",
            cue_port=0,
        ),
    )
    try:
        assert link._rx is None
        track = simulated_track(0.7)
        link.send_visual(tracks=[track_payload(track)])
        data, _addr = rx.recvfrom(65535)
        msg = json.loads(data.decode())
        assert msg["type"] == "visual"
        assert msg["tracks"][0]["bbox"]
    finally:
        link.close()
        rx.close()
