"""HTTPS upload and retrieval of phone camera frames."""
import json
import ssl
import tempfile
import unittest
import urllib.request
from pathlib import Path

from visual_tracker import phone_feed


def post(url, body):
    ctx = ssl.create_default_context()
    ctx.check_hostname, ctx.verify_mode = False, ssl.CERT_NONE  # self-signed, as on the phone after "visit anyway"
    req = urllib.request.Request(url + "/frame", data=body, method="POST",
                                 headers={"Content-Type": "image/jpeg"})
    return json.loads(urllib.request.urlopen(req, context=ctx, timeout=5).read())


class PhoneFeedTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.feed = phone_feed.PhoneFeed()
        self.url = self.feed.start(port=0, cert_dir=Path(self.tmp.name), host="127.0.0.1")
        self.assertIsNotNone(self.url, self.feed.error)
        self.url = "https://127.0.0.1:" + self.url.rsplit(":", 1)[1]

    def tearDown(self):
        self.feed.stop()
        self.tmp.cleanup()

    def test_page_and_frames_over_https(self):
        ctx = ssl.create_default_context()
        ctx.check_hostname, ctx.verify_mode = False, ssl.CERT_NONE
        page = urllib.request.urlopen(self.url + "/", context=ctx, timeout=5).read()
        self.assertIn(b"Phone camera", page)
        st = post(self.url, b"\xff\xd8jpeg")
        self.assertEqual(set(st), {"url", "error", "frames", "frame_age_s"})
        self.assertEqual(st["frames"], 1)
        seq, jpeg = self.feed.wait_frame(0, timeout=1)
        self.assertEqual((seq, jpeg), (1, b"\xff\xd8jpeg"))

    def test_status_before_any_frame(self):
        self.assertEqual(self.feed.status()["frames"], 0)
        self.assertIsNone(self.feed.status()["frame_age_s"])

    def test_status_reports_frame_age(self):
        self.feed.put(b"x", now=1000.0)
        self.assertEqual(self.feed.status(now=1001.5)["frame_age_s"], 1.5)
