from on_drone.control.pursuit import PursuitController
from on_drone.feed import pick_confirmed, sticks_for


def test_unconfirmed_detection_holds_sticks():
    seen = [{"id": 1, "conf": 0.9, "box": [400, 200, 480, 280], "verification": {"status": "pending"}}]
    assert pick_confirmed(seen) is None
    state = sticks_for(PursuitController(), None, 640, 480)
    assert state["mode"] == "manual"
    assert state["sticks"]["yaw"] == 0


def test_confirmed_box_right_of_center_yaws_right():
    seen = [{"id": 3, "conf": 0.8, "box": [420, 200, 500, 280], "verification": {"status": "confirmed"}}]
    chosen = pick_confirmed(seen)
    state = sticks_for(PursuitController(), chosen, 640, 480, dt=0.033)
    assert chosen["id"] == 3
    assert state["mode"] == "autonomous"
    assert state["sticks"]["yaw"] > 0
    assert state["bbox"]
