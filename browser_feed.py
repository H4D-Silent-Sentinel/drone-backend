"""Local browser webcam frames, deliberately separate from the phone/GPS feed."""
import secrets
import threading
import time
from urllib.parse import urlsplit

import cv2
import numpy as np

SOURCE = "browser"
FPS = 15.0
MAX_FRAME = 2 * 1024 * 1024
MAX_AGE = 2.0


def same_local_origin(origin, host):
    """Require the dashboard's exact loopback origin (also blocks DNS rebinding)."""
    try:
        parsed = urlsplit(origin or "")
        return (parsed.scheme == "http" and parsed.netloc == host
                and parsed.hostname in ("localhost", "127.0.0.1", "::1")
                and not parsed.username and not parsed.password and not parsed.path
                and not parsed.query and not parsed.fragment)
    except ValueError:
        return False


class BrowserFeed:
    def __init__(self):
        self.cond = threading.Condition()
        self.token = None
        self.frame = None
        self.seq = 0
        self.updated = 0.0

    def start(self):
        with self.cond:
            self.token = secrets.token_urlsafe(24)
            self.frame = None
            self.cond.notify_all()
            return self.token

    def stop(self, token):
        with self.cond:
            if not token or token != self.token:
                return False
            self.token = None
            self.frame = None
            self.cond.notify_all()
            return True

    def put(self, jpeg, token):
        with self.cond:
            if not token or token != self.token:
                raise PermissionError("Camera session ended; start the camera again.")
        if not 0 < len(jpeg) <= MAX_FRAME or not jpeg.startswith(b"\xff\xd8"):
            raise ValueError("Expected a JPEG frame under 2 MiB.")
        # Inspect JPEG dimensions before decoding, so a tiny compressed image cannot
        # request a huge allocation. Browser canvas produces baseline/progressive JPEG.
        pos, dimensions = 2, None
        while pos + 4 <= len(jpeg):
            if jpeg[pos] != 0xff:
                break
            marker = jpeg[pos + 1]
            length = int.from_bytes(jpeg[pos + 2:pos + 4], "big")
            if length < 2 or pos + 2 + length > len(jpeg):
                break
            if marker in (0xc0, 0xc1, 0xc2) and length >= 8:
                dimensions = (int.from_bytes(jpeg[pos + 5:pos + 7], "big"),
                              int.from_bytes(jpeg[pos + 7:pos + 9], "big"))
                break
            pos += length + 2
        if not dimensions or not all(0 < d <= 1920 for d in dimensions):
            raise ValueError("Invalid JPEG or frame dimensions exceed 1920 pixels.")
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("Invalid JPEG frame.")
        with self.cond:
            if token != self.token:
                raise PermissionError("Camera session ended.")
            self.frame, self.updated = frame, time.monotonic()
            self.seq += 1
            self.cond.notify_all()

    def read(self, after, timeout=0.5):
        with self.cond:
            self.cond.wait_for(lambda: self.seq > after and self.frame is not None, timeout)
            fresh = self.frame is not None and self.seq > after and time.monotonic() - self.updated <= MAX_AGE
            return self.seq, self.frame.copy() if fresh else None


class BrowserCapture:
    def __init__(self, feed):
        self.feed, self.last, self.open = feed, 0, True

    def read(self):
        if not self.open:
            return False, None
        self.last, frame = self.feed.read(self.last)
        return frame is not None, frame

    def isOpened(self):
        return self.open

    def get(self, prop):
        return FPS if prop == cv2.CAP_PROP_FPS else float(self.last)

    def set(self, *args):
        return False

    def release(self):
        self.open = False


FEED = BrowserFeed()
