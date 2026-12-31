"""Exercise the real HTTP bridge without importing Isaac Sim or touching hardware."""
from functools import partial
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import sys
from threading import Thread
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "demo"))
from server import Handler
from worker import APIHandler, Exchange


class HTTPBridgeTest(unittest.TestCase):
    def setUp(self):
        self.exchange = Exchange()
        self.backend = ThreadingHTTPServer(("127.0.0.1", 0), partial(APIHandler, exchange=self.exchange))
        self.frontend = ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler,
            directory=str(Path(__file__).resolve().parents[1]),
            backend=f"http://127.0.0.1:{self.backend.server_port}"))
        for server in (self.backend, self.frontend):
            Thread(target=server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.frontend.server_port}"

    def tearDown(self):
        for server in (self.frontend, self.backend):
            server.shutdown()
            server.server_close()

    def request(self, path, value=None, origin=None):
        headers = {"Content-Type": "application/json"}
        if origin:
            headers["Origin"] = origin
        request = Request(self.url + path, data=json.dumps(value).encode() if value is not None else None,
                          headers=headers)
        try:
            response = urlopen(request, timeout=5)
        except HTTPError as exc:
            response = exc
        with response:
            return response.status, response.read(), response.headers.get_content_type()

    def test_static_page_and_live_snapshot(self):
        code, homepage, kind = self.request("/")
        self.assertEqual((code, kind), (200, "text/html"))
        self.assertIn(b'data-src="demo/index.html"', homepage)
        self.assertIn(b'demoFrame.srcdoc', homepage)
        self.assertIn(b'autoplay muted loop playsinline', homepage)
        for name in ('tabletop_hero_1920.mp4', 'tabletop_hero_1536.webm'):
            path = '/materials/' + name
            self.assertIn(path[1:].encode(), homepage)
            self.assertEqual(self.request(path)[0], 200)
        self.assertEqual(self.request("/demo/packed/manifest.js")[0], 200)
        self.assertEqual(self.request("/demo/portable.js")[0], 200)
        self.assertLess(homepage.index(b'id="demonstrations"'), homepage.index(b'id="interactive"'))
        self.assertLess(homepage.index(b'id="interactive"'), homepage.index(b'id="overview"'))
        self.assertIn(b'src="demo/submit_video.mp4"', homepage)
        self.assertEqual(self.request("/materials/submit_video_poster.jpg")[0], 200)
        self.assertIn(b'id="viewport"', self.request("/demo/index.html")[1])
        self.assertIn(b'/api/frame', self.request("/demo/app.js")[1])
        self.assertEqual(self.request("/demo/")[0], 200)
        self.exchange.publish(dict(phase="tracking", holding=True), b"jpeg snapshot")
        code, body, _ = self.request("/api/state")
        self.assertEqual(code, 200)
        self.assertTrue(json.loads(body)["holding"])
        self.assertEqual(self.request("/api/frame"), (200, b"jpeg snapshot", "image/jpeg"))

    def test_commands_are_queued_and_invalid_or_cross_origin_commands_rejected(self):
        self.assertEqual(self.request("/api/command", {"command": "next"}, self.url)[0], 202)
        self.assertEqual(self.exchange.commands.get_nowait(), "next")
        for command in ("move_joint", None, [], {}):
            self.assertEqual(self.request("/api/command", {"command": command})[0], 400)
        self.assertEqual(self.request("/api/command", {"command": "reset"}, "https://example.com")[0], 403)
        self.assertTrue(self.exchange.commands.empty())

    def test_backend_unavailable_and_queue_backpressure(self):
        for _ in range(16):
            self.exchange.commands.put_nowait("next")
        self.assertEqual(self.request("/api/command", {"command": "next"})[0], 429)
        self.backend.shutdown()
        self.backend.server_close()
        self.assertEqual(self.request("/api/state")[0], 503)

    def test_pose_controls_preserve_subject_axis_and_direction(self):
        for action in ("setup", "randomize_object", "start", "axes"):
            self.assertEqual(self.request("/api/command", {"command": action})[0], 202)
            self.assertEqual(self.exchange.commands.get_nowait(), action)
        for subject, axis, direction in (("object", "pitch", -1), ("goal", "z", 1)):
            payload = dict(command="adjust", subject=subject, axis=axis, direction=direction)
            self.assertEqual(self.request("/api/command", payload)[0], 202)
            self.assertEqual(self.exchange.commands.get_nowait(), (subject, axis, direction))
        for invalid in (dict(subject="object", axis="z"), dict(subject="robot"),
                        dict(axis="unknown"), dict(direction=0), dict(direction=True)):
            payload = dict(command="adjust", subject="goal", axis="x", direction=1)
            payload.update(invalid)
            self.assertEqual(self.request("/api/command", payload)[0], 400)
        self.assertTrue(self.exchange.commands.empty())


if __name__ == "__main__":
    unittest.main()
