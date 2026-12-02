"""Vision tracker adapter.

Pure helpers (`VisionTrack`, `boxes_to_tracks`, `VisionTracker.pick_target`)
do not import Ultralytics, torch, or OpenCV. The live path is `frames()` /
`iter_yolo`, which talks to YOLO11 + ByteTrack the same way
`visual_tracker.track` does. Ultralytics is imported only when `frames()`
runs, and that call raises RuntimeError if the `vision` extra is missing.
"""

from __future__ import annotations

import os
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

_VISION_EXTRA_ERROR = (
    "Ultralytics is not installed, so the YOLO11 + ByteTrack backend cannot run. "
    "Install the vision extra: pip install 'pursuer[vision]'"
)


@dataclass
class VisionTrack:
    track_id: int
    x1: float
    y1: float
    x2: float
    y2: float
    conf: float
    label: str = "object"


def boxes_to_tracks(
    boxes: list[Mapping[str, Any]] | tuple[Mapping[str, Any], ...],
    names: Mapping[Any, Any] | None = None,
) -> list[VisionTrack]:
    """Convert plain detection dicts into tracks.

    Each box is a mapping with:

    - ``xyxy``: four numbers ``(x1, y1, x2, y2)``. A single nested row
      ``[[x1, y1, x2, y2]]`` is accepted.
    - ``conf``: detection confidence.
    - ``id``: ByteTrack id. Missing or ``None`` ids are skipped, not stored
      as ``-1``. Pursuit locks onto an id, so an unassigned detection is not
      a track yet. Non-numeric ids are skipped the same way.
    - ``cls``: optional class index. Looked up in ``names``; unknown or
      missing classes use the label ``"object"``.

    ``names`` maps class id (int or str) to a label. No camera and no torch.
    """
    catalog = {} if names is None else names
    tracks: list[VisionTrack] = []
    for box in boxes:
        track_id = _track_id(box)
        if track_id is None:
            continue
        x1, y1, x2, y2 = _xyxy(box["xyxy"])
        tracks.append(
            VisionTrack(
                track_id=track_id,
                x1=x1,
                y1=y1,
                x2=x2,
                y2=y2,
                conf=float(box["conf"]),
                label=_label_for(box.get("cls"), catalog),
            )
        )
    return tracks


def iter_yolo(
    model: Any,
    source: str | int = 0,
    *,
    conf: float = 0.25,
    imgsz: int = 640,
    device: str | None = None,
    tracker: str = "bytetrack.yaml",
    classes: list[int] | None = None,
) -> Iterator[tuple[int, int, list[VisionTrack]]]:
    """Yield ``(frame_w, frame_h, tracks)`` from a YOLO ``track`` stream.

    ``model`` is an already-built Ultralytics YOLO (or a test double with a
    compatible ``track`` method). This function does not import Ultralytics.
    ``VisionTracker.frames`` is what imports it.

    ``device=None`` lets Ultralytics choose cuda, mps, or cpu. ``classes``
    is omitted when ``None`` so every class is kept. ``persist=True`` is
    required for ByteTrack ids to stay stable across frames.
    """
    kwargs: dict[str, Any] = {
        "source": source,
        "stream": True,
        "persist": True,
        "conf": conf,
        "imgsz": imgsz,
        "device": device,
        "tracker": tracker,
        "verbose": False,
    }
    if classes is not None:
        kwargs["classes"] = classes
    results = model.track(**kwargs)
    try:
        for result in results:
            yield _tracks_from_result(result)
    finally:
        close = getattr(results, "close", None)
        if callable(close):
            close()


class VisionTracker:
    """YOLO11 + ByteTrack source for the pursuit loop.

    Construction does not import Ultralytics. ``frames()`` does, and raises
    RuntimeError telling the caller to install the vision extra when it is
    missing.
    """

    def __init__(
        self,
        source: str | int = 0,
        model: str | Path | Any = "yolo11n.pt",
        *,
        conf: float = 0.25,
        imgsz: int = 640,
        device: str | None = None,
        tracker: str = "bytetrack.yaml",
        classes: list[int] | None = None,
    ) -> None:
        self.source = source
        self.model = model
        self.conf = conf
        self.imgsz = imgsz
        self.device = device
        self.tracker = tracker
        self.classes = classes

    def frames(self) -> Iterator[tuple[int, int, list[VisionTrack]]]:
        """Yield ``(frame_w, frame_h, tracks)`` from the configured source.

        Raises RuntimeError if Ultralytics is not installed.
        """
        yolo_cls = _require_yolo_class()
        model = self.model
        if isinstance(model, (str, Path)):
            model = yolo_cls(os.fspath(model))
        return iter_yolo(
            model,
            self.source,
            conf=self.conf,
            imgsz=self.imgsz,
            device=self.device,
            tracker=self.tracker,
            classes=self.classes,
        )

    def annotated_frames(
        self,
    ) -> Iterator[tuple[int, int, list[VisionTrack], bytes]]:
        """Yield ``(frame_w, frame_h, tracks, jpeg)`` from the camera.

        The JPEG is the annotated frame so the operator page can show the
        same picture the tracker is using. An empty JPEG means the frame
        could not be encoded.
        """
        yolo_cls = _require_yolo_class()
        model = self.model
        if isinstance(model, (str, Path)):
            model = yolo_cls(os.fspath(model))
        kwargs: dict[str, Any] = {
            "source": self.source,
            "stream": True,
            "persist": True,
            "conf": self.conf,
            "imgsz": self.imgsz,
            "device": self.device,
            "tracker": self.tracker,
            "verbose": False,
        }
        if self.classes is not None:
            kwargs["classes"] = self.classes
        results = model.track(**kwargs)
        try:
            for result in results:
                frame_w, frame_h, tracks = _tracks_from_result(result)
                yield frame_w, frame_h, tracks, _jpeg_of(result)
        finally:
            close = getattr(results, "close", None)
            if callable(close):
                close()

    def pick_target(
        self, tracks: list[VisionTrack], preferred_id: int | None = None
    ) -> VisionTrack | None:
        """Prefer ``preferred_id`` when it is present, otherwise highest conf."""
        if not tracks:
            return None
        if preferred_id is not None:
            for track in tracks:
                if track.track_id == preferred_id:
                    return track
        return max(tracks, key=lambda track: track.conf)


def _require_yolo_class() -> Any:
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise RuntimeError(_VISION_EXTRA_ERROR) from exc
    return YOLO


def _track_id(box: Mapping[str, Any]) -> int | None:
    if "id" not in box or box["id"] is None:
        return None
    try:
        return int(box["id"])
    except (TypeError, ValueError):
        return None


def _xyxy(raw: Any) -> tuple[float, float, float, float]:
    if (
        isinstance(raw, (list, tuple))
        and len(raw) == 1
        and isinstance(raw[0], (list, tuple))
    ):
        raw = raw[0]
    if not isinstance(raw, (list, tuple)) or len(raw) != 4:
        raise ValueError(f"xyxy must have four numbers, got {raw!r}")
    return float(raw[0]), float(raw[1]), float(raw[2]), float(raw[3])


def _label_for(cls_id: Any, names: Mapping[Any, Any]) -> str:
    if cls_id is None or not names:
        return "object"
    keys: list[Any] = [cls_id]
    try:
        as_int = int(cls_id)
    except (TypeError, ValueError):
        as_int = None
    if as_int is not None:
        keys.append(as_int)
        keys.append(str(as_int))
    for key in keys:
        if key in names:
            return str(names[key])
    return "object"


def _jpeg_of(result: Any) -> bytes:
    image = result.plot() if hasattr(result, "plot") else getattr(result, "orig_img", None)
    if image is None:
        return b""
    try:
        import cv2
    except ImportError:
        return b""
    ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
    if not ok:
        return b""
    return buf.tobytes()


def _tracks_from_result(result: Any) -> tuple[int, int, list[VisionTrack]]:
    frame_w, frame_h = _frame_size(result)
    names = _coerce_names(getattr(result, "names", None))
    detections = [_box_dict(box) for box in _iter_boxes(getattr(result, "boxes", None))]
    return frame_w, frame_h, boxes_to_tracks(detections, names)


def _frame_size(result: Any) -> tuple[int, int]:
    """Return ``(width, height)``. YOLO ``orig_shape`` is ``(height, width)``."""
    shape = getattr(result, "orig_shape", None)
    if shape is None:
        image = getattr(result, "orig_img", None)
        if image is None:
            raise RuntimeError("YOLO result is missing orig_shape")
        shape = image.shape
    return int(shape[1]), int(shape[0])


def _coerce_names(names: Any) -> dict[Any, Any]:
    if names is None:
        return {}
    if isinstance(names, Mapping):
        return dict(names)
    if isinstance(names, (list, tuple)):
        return {index: name for index, name in enumerate(names)}
    return {}


def _iter_boxes(boxes: Any) -> Iterator[Any]:
    if boxes is None:
        return
    yield from boxes


def _box_dict(box: Any) -> dict[str, Any]:
    if isinstance(box, Mapping):
        return dict(box)
    return {
        "xyxy": _coerce_xyxy(box.xyxy),
        "conf": _coerce_float(box.conf),
        "id": _coerce_optional_int(getattr(box, "id", None)),
        "cls": _coerce_optional_int(getattr(box, "cls", None)),
    }


def _to_python(raw: Any) -> Any:
    if hasattr(raw, "detach"):
        raw = raw.detach()
    if hasattr(raw, "cpu"):
        raw = raw.cpu()
    if hasattr(raw, "tolist"):
        return raw.tolist()
    return raw


def _coerce_xyxy(raw: Any) -> list[float]:
    x1, y1, x2, y2 = _xyxy(_to_python(raw))
    return [x1, y1, x2, y2]


def _coerce_float(raw: Any) -> float:
    raw = _to_python(raw)
    if isinstance(raw, (list, tuple)):
        if len(raw) != 1:
            raise ValueError(f"expected one confidence, got {raw!r}")
        raw = raw[0]
    return float(raw)


def _coerce_optional_int(raw: Any) -> int | None:
    if raw is None:
        return None
    raw = _to_python(raw)
    if isinstance(raw, (list, tuple)):
        if len(raw) == 0:
            return None
        if len(raw) != 1:
            raise ValueError(f"expected one id, got {raw!r}")
        raw = raw[0]
    if raw is None:
        return None
    try:
        return int(raw)
    except (TypeError, ValueError):
        return None
