"""No camera hardware or model required: bounded local browser transport."""
import io
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from visual_tracker import browser_feed as bf
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "operator"))
from dashboard.app import Handler


class FeedTests(unittest.TestCase):
    def setUp(self):
        self.feed = bf.BrowserFeed()
        self.token = self.feed.start()
        self.jpeg = cv2.imencode('.jpg', np.zeros((24, 32, 3), np.uint8))[1].tobytes()

    def test_latest_only_independent_readers_and_stop(self):
        self.feed.put(self.jpeg, self.token)
        self.feed.put(self.jpeg, self.token)
        for _ in range(2):
            capture = bf.BrowserCapture(self.feed)
            ok, frame = capture.read()
            self.assertTrue(ok)
            self.assertEqual(frame.shape, (24, 32, 3))
            self.assertEqual(capture.last, 2)
            self.assertIsNone(self.feed.read(2, timeout=0)[1])
        self.assertTrue(self.feed.stop(self.token))
        self.assertIsNone(self.feed.read(0, timeout=0)[1])
        with self.assertRaises(PermissionError):
            self.feed.put(self.jpeg, self.token)

    def test_restart_rejects_old_token_and_stale_frame(self):
        token = self.feed.start()
        self.assertFalse(self.feed.stop(self.token))
        with self.assertRaises(PermissionError):
            self.feed.put(self.jpeg, self.token)
        self.feed.put(self.jpeg, token)
        with patch('visual_tracker.browser_feed.time.monotonic', return_value=self.feed.updated + bf.MAX_AGE + 1):
            self.assertIsNone(self.feed.read(0, timeout=0)[1])

    def test_invalid_and_oversized_jpeg(self):
        for payload in (b'', b'not jpeg', b'\xff\xd8junk', b'x' * (bf.MAX_FRAME + 1)):
            with self.assertRaises(ValueError):
                self.feed.put(payload, self.token)
        huge = bytearray(self.jpeg)
        marker = huge.index(b'\xff\xc0')
        huge[marker + 5:marker + 7] = (30000).to_bytes(2, 'big')
        with patch('visual_tracker.browser_feed.cv2.imdecode') as decode:
            with self.assertRaises(ValueError):
                self.feed.put(bytes(huge), self.token)
            decode.assert_not_called()

    def test_origins(self):
        self.assertTrue(bf.same_local_origin('http://localhost:8000', 'localhost:8000'))
        for origin, host in [('http://evil.test', 'evil.test'), ('http://localhost:9000', 'localhost:8000'),
                             ('https://localhost:8000', 'localhost:8000'), (None, 'localhost:8000'),
                             ('http://user@localhost:8000', 'user@localhost:8000')]:
            self.assertFalse(bf.same_local_origin(origin, host))

    def request(self, path, body=b'', **headers):
        # Exercise the actual handler without requiring network sandbox privileges.
        handler = object.__new__(Handler)
        handler.headers = {'Host': 'localhost:8000', 'Origin': 'http://localhost:8000',
                           'Content-Length': str(len(body)), **headers}
        handler.rfile = io.BytesIO(body)
        handler.connection = type('Connection', (), {'settimeout': lambda *args: None})()
        handler.send_json = lambda data, code=200: (code, data)
        with patch('dashboard.app.browser_feed.FEED', self.feed):
            return handler.browser_camera('/api/browser-camera/' + path)

    def test_handler_start_upload_stop_and_validation(self):
        code, result = self.request('start')
        self.assertEqual(code, 200)
        headers = {'X-Browser-Camera': result['token'], 'Content-Type': 'image/jpeg'}
        self.assertEqual(self.request('frame', self.jpeg, **headers)[0], 200)
        self.assertEqual(self.request('frame', self.jpeg, **{**headers, 'Origin': 'http://evil.test'})[0], 403)
        self.assertEqual(self.request('frame', self.jpeg, **{**headers, 'Content-Length': 'oops'})[0], 400)
        self.assertEqual(self.request('frame', self.jpeg, **{**headers, 'Content-Length': str(bf.MAX_FRAME + 1)})[0], 413)
        self.assertEqual(self.request('frame', self.jpeg, **{**headers, 'Content-Type': 'text/plain'})[0], 415)
        self.assertEqual(self.request('stop', **{'X-Browser-Camera': result['token']})[0], 200)
        self.assertEqual(self.request('frame', self.jpeg, **headers)[0], 409)


if __name__ == '__main__':
    unittest.main()
