"""Camera server and the GUI's MJPEG client, with a fake capture program instead of rpicam-vid."""

import http.client
import io
import shutil
import sys
import threading
import time

import pytest

from robot_pi import camera as cam
from robot_pi.camera import Camera, CameraError, CameraServer, JpegSplitter
from robot_pi.gui.video import FpsMeter, VideoLink, read_part, video_url

FAKE = r"""
import sys, time
n = 0
while True:
    n += 1
    body = b"\x00\xff\x00" + str(n).encode() * 50
    sys.stdout.buffer.write(b"\xff\xd8" + body + b"\xff\xd9")
    sys.stdout.buffer.flush()
    time.sleep(0.01)
"""


def script(code):
    return [sys.executable, "-c", code]


def wait_for(cond, timeout=8.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def serve():
    opened = []

    def start(command, port=0, **kwargs):
        opts = {"linger": 0.2, "restart_delay": 0.2} | kwargs.pop("camera", {})
        server = CameraServer(Camera(command, **opts), "127.0.0.1", port, **kwargs)
        thread = threading.Thread(target=server.serve_forever, args=(0.05,), daemon=True)
        thread.start()
        opened.append(server)
        return server

    yield start
    for server in opened:
        server.shutdown()
        server.camera.close()
        server.server_close()


def get(server, path):
    conn = http.client.HTTPConnection(*server.server_address[:2], timeout=8)
    conn.request("GET", path)
    return conn, conn.getresponse()


def test_splitter_any_chunking():
    frames = [b"\xff\xd8" + bytes([i]) * 9 + b"\xff\x00\xff\xd9" for i in range(1, 4)]
    stream = b"junk\xff" + b"".join(frames) + b"\xff\xd8tail"
    for size in (1, 2, 3, 7, len(stream)):
        s = JpegSplitter()
        got = [f for i in range(0, len(stream), size) for f in s.feed(stream[i : i + size])]
        assert got == frames


def test_stream_and_camera_only_runs_while_watched(serve):
    server = serve(script(FAKE))
    assert not server.camera.running
    conn, resp = get(server, "/stream.mjpg")
    assert resp.status == 200
    assert resp.getheader("Content-Type").startswith("multipart/x-mixed-replace")
    a, b = read_part(resp), read_part(resp)
    assert a.startswith(b"\xff\xd8") and a.endswith(b"\xff\xd9") and a != b
    assert server.camera.running
    resp.close()
    conn.close()
    assert wait_for(lambda: not server.camera.running)

    conn, resp = get(server, "/snapshot.jpg")  # and it starts again
    assert resp.status == 200 and resp.read().startswith(b"\xff\xd8")
    conn.close()


def test_late_reader_gets_the_newest_frame():
    camera = Camera(script(FAKE), linger=0)
    frames = camera.frames()
    try:
        first = int(next(frames)[5:-2][:1])
        time.sleep(0.5)
        body = next(frames)[5:-2]
        number = int(body[: len(body) // 50])
        assert number > first + 5  # skipped, not queued
    finally:
        frames.close()
        camera.close()


def test_camera_failure_is_an_http_error_with_the_reason(serve):
    code = "import sys; sys.exit('ERROR: *** no cameras available ***')"
    conn, resp = get(serve(script(code)), "/stream.mjpg")
    assert resp.status == 503
    assert resp.read() == b"ERROR: no cameras available\n"
    conn.close()

    conn, resp = get(serve(["/nonexistent/rpicam-vid"]), "/stream.mjpg")
    assert resp.status == 503 and b"cannot start" in resp.read()
    conn.close()


def test_hung_camera_program_is_restarted():
    camera = Camera(script("import time; time.sleep(60)"), linger=0, stall_timeout=0.3)
    frames = camera.frames()
    try:
        with pytest.raises(CameraError, match="no picture"):
            next(frames)
    finally:
        camera.close()


def test_viewer_limit_and_unknown_path(serve):
    server = serve(script(FAKE), max_viewers=1)
    conn, resp = get(server, "/stream.mjpg")
    read_part(resp)
    conn2, resp2 = get(server, "/snapshot.jpg")
    assert resp2.status == 503 and b"too many" in resp2.read()
    conn3, resp3 = get(server, "/etc/passwd")
    assert resp3.status == 404
    for c in (conn, conn2, conn3):
        c.close()


def test_rpicam_command(monkeypatch):
    seen = []
    monkeypatch.setattr(shutil, "which", lambda p: p if p == "libcamera-vid" else None)
    monkeypatch.setattr(cam, "Camera", lambda command: seen.append(command))
    monkeypatch.setattr(cam, "CameraServer", lambda *a: (_ for _ in ()).throw(OSError("busy")))
    assert cam.main(["--rotate", "180", "--extra=--awb indoor"]) == 1
    cmd = " ".join(seen[0])
    assert cmd.startswith("libcamera-vid ") and cmd.endswith("--awb indoor --output -")
    assert "--rotation 180" in cmd and "--codec mjpeg" in cmd


def test_video_link_plays_reconnects_and_stops(serve):
    server = serve(script(FAKE))
    port = server.server_address[1]
    states, frames = [], []
    link = VideoLink(retry_delay=0.05)
    link.on_state = lambda s, d: states.append(s)
    link.on_frame = lambda: frames.append(link.take_frame())
    link.start(f"http://127.0.0.1:{port}/stream.mjpg")
    try:
        assert wait_for(lambda: len(frames) > 5)
        assert all(f.startswith(b"\xff\xd8") for f in frames)
        server.shutdown()
        server.server_close()
        server.camera.close()
        assert wait_for(lambda: "error" in states)
        seen = len(frames)
        serve(script(FAKE), port=port)
        assert wait_for(lambda: len(frames) > seen + 5)
        assert states[:2] == ["connecting", "playing"] and states[-1] == "playing"
    finally:
        link.stop()
        link.join(5)
    assert not link.running and link.take_frame() is None


def test_read_part_errors():
    with pytest.raises(EOFError):
        read_part(io.BytesIO(b""))
    with pytest.raises(EOFError):
        read_part(io.BytesIO(b"--b\r\nContent-Length: 10\r\n\r\nshort"))
    with pytest.raises(ValueError):
        read_part(io.BytesIO(b"--b\r\nContent-Length: 999999999999\r\n\r\n"))


@pytest.mark.parametrize(
    "typed, tank, url",
    [
        ("", "tcp://192.168.1.50:5555", "http://192.168.1.50:5556/stream.mjpg"),
        ("", "wall-e.local", "http://wall-e.local:5556/stream.mjpg"),
        ("", "tcp://[fe80::1]:5555", "http://[fe80::1]:5556/stream.mjpg"),
        ("", "/dev/cu.usbserial-1", ""),
        ("", "sim://tank", ""),
        ("wall-e.local", "sim://tank", "http://wall-e.local:5556/stream.mjpg"),
        ("10.0.0.2:8000", "", "http://10.0.0.2:8000/stream.mjpg"),
        ("http://cam:80/?action=stream", "", "http://cam:80/stream.mjpg?action=stream"),
        ("http://cam:8080/video", "", "http://cam:8080/video"),
    ],
)
def test_video_url(typed, tank, url):
    assert video_url(typed, tank) == url


@pytest.mark.parametrize("typed", ["rtsp://cam/1", "http://", "cam:notaport"])
def test_video_url_rejects(typed):
    with pytest.raises(ValueError):
        video_url(typed, "")


def test_fps_meter():
    m = FpsMeter(window=2)
    for i in range(41):
        m.tick(i * 0.1)
    assert m.value(4.0) == pytest.approx(10, abs=0.6)
    assert m.value(10.0) == 0
