"""The camera stream and the code that reads it, with made-up pictures."""

import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(REPO / "GameFramework"), str(REPO / "Cameras")]

import cv2
import numpy as np

import multiplecamreader
from vision.feed_relay import FeedRelay


def test_stream_has_no_drawing_on_it(monkeypatch):
    """The game reads tags from the stream, so nothing may be drawn over them."""
    tags = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    picture = np.full((480, 640, 3), 255, np.uint8)
    picture[200:260, 200:260] = cv2.cvtColor(
        cv2.aruco.generateImageMarker(tags, 3, 60), cv2.COLOR_GRAY2BGR)

    class Camera:
        reads = 0

        def read(self):
            self.reads += 1
            if self.reads > 2:
                raise KeyboardInterrupt     # how the program is stopped
            return True, picture.copy()

        def release(self):
            pass

    sent = {}
    monkeypatch.setattr(multiplecamreader, "open_camera", lambda *a: Camera())
    monkeypatch.setattr(multiplecamreader, "start_server", lambda **k: None)
    monkeypatch.setattr(multiplecamreader, "publish", sent.__setitem__)
    monkeypatch.setattr(multiplecamreader.cv2, "destroyAllWindows", lambda: None)
    monkeypatch.setattr(sys, "argv", ["multiplecamreader.py", "--stream", "--headless", "--cams", "0"])
    multiplecamreader.main()

    assert np.array_equal(sent["cam/0"], picture)
    assert not np.array_equal(sent["dashboard"][:480, :640], picture)   # people still see outlines


class Stream(BaseHTTPRequestHandler):
    """A camera stream whose picture keeps changing, until `on` is cleared."""

    on = threading.Event()

    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        shade = 0
        while self.on.is_set():
            shade = (shade + 10) % 250
            jpg = cv2.imencode(".jpg", np.full((120, 160, 3), shade, np.uint8))[1].tobytes()
            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                             b"Content-Length: %d\r\n\r\n" % len(jpg) + jpg + b"\r\n")
            time.sleep(0.03)

    def log_message(self, *args):
        pass


def changes_within(feed, seconds):
    feed.update_image()
    before = feed.frame
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        time.sleep(0.05)
        feed.update_image()
        if not np.array_equal(feed.frame, before):
            return True
    return False


def test_feed_comes_back_after_a_drop():
    Stream.on.set()
    server = ThreadingHTTPServer(("127.0.0.1", 0), Stream)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    feed = FeedRelay(f"http://127.0.0.1:{server.server_port}/cam/0.mjpg")
    try:
        end = time.monotonic() + 10
        while feed._latest is None and time.monotonic() < end:
            time.sleep(0.05)
        assert changes_within(feed, 5)

        for seconds_off in (2.0, 1.1):
            Stream.on.clear()           # the camera program stops
            time.sleep(0.5)
            assert not changes_within(feed, seconds_off - 0.5)
            Stream.on.set()             # and is started again
            assert changes_within(feed, 10)
    finally:
        feed._running = False
        Stream.on.clear()
        server.shutdown()
