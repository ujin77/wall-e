"""Live video from the Pi's CSI camera over HTTP (MJPEG), for the desktop GUI or a browser.

    rpicam-vid (MJPEG on stdout) --> latest frame --> HTTP clients

* /stream.mjpg    multipart/x-mixed-replace stream
* /snapshot.jpg   one frame
* /               a page that shows the stream

The camera runs only while somebody is watching. A slow client skips frames instead of
queueing them: for driving, a fresh picture matters more than a complete one.

Standard library only; the camera itself is the rpicam-vid program from Raspberry Pi OS.
"""

from __future__ import annotations

import argparse
import logging
import os
import select
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from collections.abc import Iterator
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_CAMERA_PORT = 5556
STREAM_PATH = "/stream.mjpg"
BOUNDARY = "wall-e-frame"

SOI, EOI = b"\xff\xd8", b"\xff\xd9"
MAX_FRAME = 8 * 1024 * 1024

log = logging.getLogger("camera")


class JpegSplitter:
    """Cuts a stream of concatenated JPEGs into frames.

    Inside the compressed data a 0xFF byte is always stuffed or a restart marker, so the first
    EOI after SOI ends the frame (rpicam-vid writes no embedded thumbnails into MJPEG).
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self._scan = 0  # everything before this offset has no EOI

    def feed(self, data: bytes) -> list[bytes]:
        buf = self._buf
        buf += data
        frames = []
        while True:
            if not buf.startswith(SOI):
                start = buf.find(SOI)
                if start < 0:
                    del buf[:-1]  # the last byte may be the first half of SOI
                    self._scan = 0
                    break
                del buf[:start]
                self._scan = 0
            end = buf.find(EOI, max(self._scan, 2))
            if end < 0:
                self._scan = len(buf) - 1
                if len(buf) > MAX_FRAME:
                    buf.clear()
                    self._scan = 0
                break
            frames.append(bytes(buf[: end + 2]))
            del buf[: end + 2]
            self._scan = 0
        return frames


class CameraError(Exception):
    """The camera gives no picture; the text says why."""


class Camera:
    """Runs the capture command while there are viewers and keeps only the latest frame."""

    def __init__(
        self,
        command: list[str],
        *,
        linger: float = 5.0,
        restart_delay: float = 2.0,
        stall_timeout: float = 5.0,
    ):
        self.command = command
        self.linger = linger  # keep running this long after the last viewer left
        self.restart_delay = restart_delay
        self.stall_timeout = stall_timeout  # no frame for this long: restart the program
        self._cond = threading.Condition()
        self._frame = b""
        self._seq = 0
        self._error = ""
        self._viewers = 0
        self._idle_since = 0.0
        self._thread: threading.Thread | None = None
        self._closed = False

    @property
    def running(self) -> bool:
        with self._cond:
            return self._thread is not None

    @property
    def viewers(self) -> int:
        with self._cond:
            return self._viewers

    def frames(self, timeout: float = 10.0) -> Iterator[bytes]:
        """Fresh frames, always the newest one. CameraError when none comes within `timeout`."""
        with self._cond:
            if self._closed:
                raise CameraError("server is shutting down")
            self._viewers += 1
            seq = self._seq  # skip whatever is left from an earlier viewer
            if self._thread is None:
                self._error = ""
                self._thread = threading.Thread(target=self._run, name="camera", daemon=True)
                self._thread.start()
        try:
            while True:
                with self._cond:
                    self._cond.wait_for(
                        lambda seq=seq: self._seq != seq or self._error or self._closed, timeout
                    )
                    if self._seq == seq:
                        raise CameraError(self._error or "no picture from the camera")
                    seq, frame = self._seq, self._frame
                yield frame
        finally:
            with self._cond:
                self._viewers -= 1
                self._idle_since = time.monotonic()

    def close(self) -> None:
        with self._cond:
            self._closed = True
            self._cond.notify_all()
            thread = self._thread
        if thread is not None:
            thread.join(5)

    # -- capture thread ------------------------------------------------------

    def _wanted(self) -> bool:
        with self._cond:
            if self._closed:
                return False
            return self._viewers > 0 or time.monotonic() - self._idle_since < self.linger

    def _finish(self) -> bool:
        """Drop the thread unless a viewer came in since _wanted() said no."""
        with self._cond:
            if self._viewers > 0 and not self._closed:
                return False
            self._thread = None
            return True

    def _fail(self, text: str) -> None:
        log.error("%s", text)
        with self._cond:
            self._error = text
            self._cond.notify_all()

    def _run(self) -> None:
        while True:
            if not self._wanted():
                if self._finish():
                    return
                continue
            error = self._capture()
            if error:
                self._fail(error)
                end = time.monotonic() + self.restart_delay
                while time.monotonic() < end and self._wanted():
                    time.sleep(0.05)

    def _capture(self) -> str:
        """One run of the capture program; returns why it failed, or "" if nobody is watching."""
        log.info("starting: %s", shlex.join(self.command))
        try:
            proc = subprocess.Popen(
                self.command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
            )
        except OSError as e:
            return f"cannot start {self.command[0]}: {e.strerror or e}"
        errors: deque[str] = deque(maxlen=20)
        drain = threading.Thread(target=_drain, args=(proc.stderr, errors), daemon=True)
        drain.start()
        splitter = JpegSplitter()
        last = time.monotonic()
        stalled = False
        try:
            while self._wanted():
                if select.select([proc.stdout], [], [], 0.2)[0]:
                    data = os.read(proc.stdout.fileno(), 1 << 18)
                    if not data:
                        break
                    if frames := splitter.feed(data):
                        last = time.monotonic()
                        self._publish(frames[-1])
                if time.monotonic() - last > self.stall_timeout:
                    stalled = True
                    break
            else:
                log.info("no viewers, camera off")
                return ""
        finally:
            _stop_process(proc)
            drain.join(1)
            proc.stdout.close()
        if stalled:
            return f"no picture from the camera for {self.stall_timeout:g} s"
        return _explain(errors) or f"{self.command[0]} exited with code {proc.returncode}"

    def _publish(self, frame: bytes) -> None:
        with self._cond:
            self._frame = frame
            self._seq += 1
            self._error = ""
            self._cond.notify_all()


def _drain(pipe, lines: deque[str]) -> None:
    with pipe:
        for raw in pipe:
            if line := raw.decode("utf-8", errors="replace").strip():
                lines.append(line)
                log.debug("%s", line)


def _stop_process(proc: subprocess.Popen) -> None:
    if proc.poll() is None:
        proc.terminate()
    try:
        proc.wait(3)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def _explain(lines: deque[str]) -> str:
    """The most telling line of rpicam-vid's output."""
    for line in reversed(lines):
        if "error" in line.lower() or "no cameras" in line.lower():
            return " ".join(line.replace("*", " ").split())
    return lines[-1] if lines else ""


# -- HTTP ----------------------------------------------------------------------

PAGE = f"""<!DOCTYPE html>
<html lang="uk"><meta charset="utf-8"><title>wall-e</title>
<meta name="viewport" content="width=device-width">
<style>body{{margin:0;background:#111}}img{{display:block;margin:auto;max-width:100%;height:100vh;
object-fit:contain}}</style>
<img src="{STREAM_PATH}" alt="Відео з камери танка"></html>
""".encode()


class _Handler(BaseHTTPRequestHandler):
    server: CameraServer
    server_version = "wall-e-camera"
    timeout = 10  # a client that stopped reading must not hold a thread (and the camera) forever

    def do_GET(self) -> None:  # noqa: N802 (http.server API)
        path = self.path.split("?", 1)[0]
        if path == "/":
            self._reply(200, "text/html; charset=utf-8", PAGE)
        elif path == STREAM_PATH:
            self._with_frames(self._stream)
        elif path == "/snapshot.jpg":
            self._with_frames(lambda frames, first: self._reply(200, "image/jpeg", first))
        else:
            self._reply(404, "text/plain; charset=utf-8", b"not found\n")

    def _with_frames(self, send) -> None:
        if not self.server.slots.acquire(blocking=False):
            self._reply(503, "text/plain; charset=utf-8", b"too many viewers\n")
            return
        frames = self.server.camera.frames(self.server.frame_timeout)
        try:
            # Wait for a frame before the headers, so a dead camera is an HTTP error with a reason
            try:
                first = next(frames)
            except CameraError as e:
                self._reply(503, "text/plain; charset=utf-8", f"{e}\n".encode())
                return
            send(frames, first)
        except (CameraError, OSError) as e:  # OSError: the client left or stopped reading
            log.info("%s: stream ended: %s", self.address_string(), e)
        finally:
            frames.close()
            self.server.slots.release()

    def _stream(self, frames: Iterator[bytes], frame: bytes) -> None:
        self.close_connection = True
        # A small send buffer keeps stale frames from piling up in the kernel on slow Wi-Fi
        self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 64 * 1024)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.send_response(200)
        self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        while True:
            head = (
                f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(frame)}\r\n\r\n"
            )
            self.wfile.write(head.encode() + frame + b"\r\n")
            frame = next(frames)

    def _reply(self, code: int, ctype: str, body: bytes) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt: str, *args) -> None:
        log.info("%s: %s", self.address_string(), fmt % args)


class CameraServer(ThreadingHTTPServer):
    daemon_threads = True
    block_on_close = False

    def __init__(
        self,
        camera: Camera,
        host: str = "0.0.0.0",
        port: int = DEFAULT_CAMERA_PORT,
        *,
        max_viewers: int = 4,
        frame_timeout: float = 10.0,
    ):
        self.camera = camera
        self.frame_timeout = frame_timeout
        self.slots = threading.BoundedSemaphore(max_viewers)
        if ":" in host:
            self.address_family = socket.AF_INET6
        super().__init__((host, port), _Handler)

    def handle_error(self, request, client_address) -> None:
        log.info("%s: %s", client_address[0], sys.exc_info()[1])  # a dropped connection


def rpicam_command(args: argparse.Namespace) -> list[str]:
    program = next((p for p in ("rpicam-vid", "libcamera-vid") if shutil.which(p)), "rpicam-vid")
    cmd = [program, "--nopreview", "--timeout", "0", "--codec", "mjpeg", "--flush"]
    cmd += ["--width", str(args.width), "--height", str(args.height)]
    cmd += ["--framerate", str(args.fps), "--quality", str(args.quality)]
    if args.rotate == 180:
        cmd += ["--rotation", "180"]
    return [*cmd, *shlex.split(args.extra), "--output", "-"]


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="robot-tank-camera", description=__doc__.splitlines()[0])
    p.add_argument("--host", default="0.0.0.0", help="address to listen on (default all)")
    p.add_argument("--port", type=int, default=DEFAULT_CAMERA_PORT, help="HTTP port")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=25)
    p.add_argument("--quality", type=int, default=60, help="JPEG quality 1..100 (default 60)")
    p.add_argument("--rotate", type=int, choices=(0, 180), default=0, help="upside-down camera")
    p.add_argument("--extra", default="", help="more rpicam-vid options, as one string")
    p.add_argument("--command", help="run this instead of rpicam-vid (MJPEG on its stdout)")
    p.add_argument("-v", "--verbose", action="store_true")
    args = p.parse_args(argv)

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s %(message)s",  # journald adds the time
    )
    camera = Camera(shlex.split(args.command) if args.command else rpicam_command(args))
    try:
        server = CameraServer(camera, args.host, args.port)
    except OSError as e:
        log.error("cannot listen on %s:%d: %s", args.host, args.port, e)
        return 1
    for sig in (signal.SIGTERM, signal.SIGINT):
        # shutdown() waits for serve_forever(), which runs in this very thread
        signal.signal(sig, lambda *_: threading.Thread(target=server.shutdown).start())
    log.info("camera on http://%s:%d/", args.host, args.port)
    try:
        server.serve_forever()
    finally:
        camera.close()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
