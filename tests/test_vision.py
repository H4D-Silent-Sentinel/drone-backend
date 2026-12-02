import os
import subprocess
import sys
from pathlib import Path

from on_drone.vision import VisionTrack, VisionTracker, boxes_to_tracks, iter_yolo


def test_empty_boxes():
    assert boxes_to_tracks([], {}) == []
    assert boxes_to_tracks([], None) == []
    assert VisionTracker().pick_target([]) is None


def test_preferred_track_id_wins():
    tracks = [
        VisionTrack(1, 0, 0, 10, 10, 0.95, "drone"),
        VisionTrack(2, 1, 1, 8, 8, 0.20, "bird"),
    ]
    chosen = VisionTracker().pick_target(tracks, preferred_id=2)
    assert chosen is not None
    assert chosen.track_id == 2
    assert chosen.conf == 0.20


def test_missing_preferred_id_falls_back_to_highest_conf():
    tracks = [
        VisionTrack(1, 0, 0, 10, 10, 0.30),
        VisionTrack(2, 0, 0, 10, 10, 0.80),
    ]
    chosen = VisionTracker().pick_target(tracks, preferred_id=99)
    assert chosen is not None
    assert chosen.track_id == 2


def test_highest_conf_wins_when_no_preferred_id():
    tracks = [
        VisionTrack(1, 0, 0, 10, 10, 0.40),
        VisionTrack(2, 0, 0, 10, 10, 0.91),
        VisionTrack(3, 0, 0, 10, 10, 0.50),
    ]
    chosen = VisionTracker().pick_target(tracks)
    assert chosen is not None
    assert chosen.track_id == 2


def test_boxes_to_tracks_maps_fields_and_skips_missing_ids():
    # Missing or None ids are skipped. They are not assigned -1.
    boxes = [
        {"xyxy": [10, 20, 110, 80], "conf": 0.42, "id": 7, "cls": 2},
        {"xyxy": [0, 0, 4, 4], "conf": 0.99, "cls": 2},
        {"xyxy": [1, 1, 2, 2], "conf": 0.11, "id": None, "cls": 0},
        {"xyxy": (5, 6, 7, 8), "conf": 0.3, "id": 0, "cls": 5},
        {"xyxy": [[9, 9, 12, 14]], "conf": "0.15", "id": "4", "cls": "2"},
    ]
    tracks = boxes_to_tracks(boxes, {0: "bird", 2: "drone"})
    assert [track.track_id for track in tracks] == [7, 0, 4]
    assert tracks[0] == VisionTrack(7, 10.0, 20.0, 110.0, 80.0, 0.42, "drone")
    assert tracks[1].label == "object"
    assert tracks[1].track_id == 0
    assert tracks[2].label == "drone"
    assert tracks[2].conf == 0.15


def test_iter_yolo_maps_results_without_torch():
    class _Tensor:
        def __init__(self, value):
            self._value = value

        def tolist(self):
            return self._value

    class _Box:
        def __init__(self, xyxy, conf, track_id, cls):
            self.xyxy = _Tensor(xyxy)
            self.conf = _Tensor(conf)
            self.id = None if track_id is None else _Tensor(track_id)
            self.cls = _Tensor(cls)

    class _Result:
        orig_shape = (480, 640)
        names = {0: "drone"}
        boxes = [
            _Box([[10, 20, 30, 40]], [0.6], [4], [0]),
            _Box([[0, 0, 1, 1]], [0.99], None, [0]),
        ]

    class _Model:
        def __init__(self):
            self.kwargs = None

        def track(self, **kwargs):
            self.kwargs = kwargs
            yield _Result()

    model = _Model()
    frames = list(
        iter_yolo(model, source=1, conf=0.3, imgsz=320, device="cpu", classes=[0])
    )
    assert model.kwargs == {
        "source": 1,
        "stream": True,
        "persist": True,
        "conf": 0.3,
        "imgsz": 320,
        "device": "cpu",
        "tracker": "bytetrack.yaml",
        "verbose": False,
        "classes": [0],
    }
    assert frames == [(640, 480, [VisionTrack(4, 10.0, 20.0, 30.0, 40.0, 0.6, "drone")])]


def test_vision_tracker_imports_without_ultralytics():
    root = Path(__file__).resolve().parents[1]
    script = """
import sys
sys.modules["ultralytics"] = None
from on_drone.vision import VisionTrack, VisionTracker, boxes_to_tracks, iter_yolo
tracker = VisionTracker()
assert isinstance(tracker, VisionTracker)
assert tracker.pick_target([]) is None
assert boxes_to_tracks([], {}) == []
assert callable(iter_yolo)
assert VisionTrack(1, 0, 0, 1, 1, 0.5).label == "object"
try:
    tracker.frames()
except RuntimeError as exc:
    assert "vision extra" in str(exc)
else:
    raise SystemExit("frames() did not raise RuntimeError")
"""
    env = os.environ.copy()
    env["PYTHONPATH"] = str(root) + os.pathsep + env.get("PYTHONPATH", "")
    proc = subprocess.run(
        [sys.executable, "-c", script],
        cwd=root,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, proc.stderr or proc.stdout
