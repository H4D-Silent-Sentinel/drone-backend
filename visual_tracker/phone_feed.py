"""Receive phone camera frames over HTTPS for the Live dashboard."""
from __future__ import annotations

import json
import os
import socket
import ssl
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# the operator dashboard moved to its own repo (H4D-Silent-Sentinel/operator), cloned next to this one
PAGE = next((p for p in (ROOT / "dashboard" / "phone.html", ROOT.parent / "operator" / "dashboard" / "phone.html")
             if p.exists()), ROOT / "dashboard" / "phone.html")
CERT_DIR = ROOT / ".venv" / "phone-cert"
PHONE_PORT = int(os.environ.get("VT_PHONE_PORT", "8443"))
MAX_FRAME = 4 * 1024 * 1024


def lan_ip() -> str:
    """This machine's address on the local network (no traffic is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def ensure_cert(cert_dir: Path = CERT_DIR) -> tuple[Path, Path]:
    cert_dir.mkdir(parents=True, exist_ok=True)
    cert, key = cert_dir / "cert.pem", cert_dir / "key.pem"
    if not (cert.exists() and key.exists()):
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "825",
                        "-subj", "/CN=Visual-Tracker phone link", "-keyout", str(key), "-out", str(cert)],
                       check=True, capture_output=True)
    return cert, key


class PhoneFeed:
    """Latest camera frame from the phone. One per process (see feed())."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg: bytes | None = None
        self.seq = 0
        self.frame_t = 0.0
        self.server = None
        self.error: str | None = None
        self.url: str | None = None

    # -- input (from the phone) --------------------------------------------------------------
    def put(self, jpeg: bytes, now: float | None = None):
        now = time.time() if now is None else now
        with self.cond:
            self.jpeg, self.seq, self.frame_t = jpeg, self.seq + 1, now
            self.cond.notify_all()

    # -- output (to the Live engine) ---------------------------------------------------------
    def wait_frame(self, after_seq: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        with self.cond:
            self.cond.wait_for(lambda: self.seq > after_seq, timeout)
            return self.seq, (self.jpeg if self.seq > after_seq else None)

    def status(self, now: float | None = None) -> dict:
        now = time.time() if now is None else now
        with self.cond:
            frames, frame_time = self.seq, self.frame_t
        return {"url": self.url, "error": self.error, "frames": frames,
                "frame_age_s": None if not frame_time else round(now - frame_time, 1)}

    # -- server ------------------------------------------------------------------------------
    def start(self, port: int = PHONE_PORT, cert_dir: Path = CERT_DIR, host: str = "0.0.0.0") -> str | None:
        """Start the https server (idempotent). Returns the URL to open on the phone, or None on error."""
        if self.server is not None:
            return self.url
        try:
            cert, key = ensure_cert(cert_dir)
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(cert, key)
            srv = ThreadingHTTPServer((host, port), _handler(self))
            srv.socket = ctx.wrap_socket(srv.socket, server_side=True)
        except Exception as e:  # port busy, no openssl, ...
            self.error = f"Phone link not started: {e}"
            return None
        self.server = srv
        threading.Thread(target=srv.serve_forever, daemon=True, name="phone-feed").start()
        self.url = f"https://{lan_ip()}:{srv.server_address[1]}"
        return self.url

    def stop(self):
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()
            self.server = None


def _handler(feed: PhoneFeed):
    class H(BaseHTTPRequestHandler):
        def _send(self, code: int, body: bytes, ctype: str = "application/json"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            if self.path == "/status":
                return self._send(200, json.dumps(feed.status()).encode())
            self.send_error(404)

        def do_POST(self):
            if self.path != "/frame":
                return self.send_error(404)
            n = int(self.headers.get("Content-Length") or 0)
            if not 0 < n <= MAX_FRAME:
                return self.send_error(413)
            jpeg = self.rfile.read(n)
            feed.put(jpeg)
            self._send(200, json.dumps(feed.status()).encode())

        def log_message(self, *a):
            pass

    return H


class PhoneCapture:
    """cv2.VideoCapture look-alike for the Live engine: frames from the phone."""

    def __init__(self, feed: PhoneFeed):
        self.feed, self.last = feed, 0

    def read(self):
        import cv2
        import numpy as np
        seq, jpeg = self.feed.wait_frame(self.last, timeout=1.0)
        if jpeg is None:
            return False, None
        self.last = seq
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        return (img is not None), img

    def isOpened(self):
        return True

    def get(self, prop):
        return float(self.last)

    def set(self, *a):
        return False

    def release(self):
        pass


_FEED: PhoneFeed | None = None


def feed() -> PhoneFeed:
    global _FEED
    if _FEED is None:
        _FEED = PhoneFeed()
    return _FEED
