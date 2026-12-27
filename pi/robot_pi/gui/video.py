"""MJPEG client for the GUI (Qt-free): reads robot-tank-camera in a background thread."""

from __future__ import annotations

import http.client
import threading
import time
from collections.abc import Callable
from typing import Any
from urllib.parse import urlsplit

from ..camera import DEFAULT_CAMERA_PORT, MAX_FRAME, STREAM_PATH
from ..tank import normalize_port


def _noop(*_a: Any) -> None:
    pass


def video_url(typed: str, tank_port: str) -> str:
    """Stream URL: what the user typed, else the default one on the tank bridge's host.

    "" when there is nothing to go by (USB-UART, simulator). ValueError for a bad address.
    """
    typed = typed.strip()
    if not typed:
        try:
            url = normalize_port(tank_port)
        except ValueError:
            return ""
        if not url.startswith("socket://"):
            return ""
        host = urlsplit(url).hostname or ""
        host = f"[{host}]" if ":" in host else host
        return f"http://{host}:{DEFAULT_CAMERA_PORT}{STREAM_PATH}"
    if "://" not in typed:
        typed = f"http://{typed}"
    u = urlsplit(typed)
    if u.scheme != "http" or not u.hostname:
        raise ValueError(f"bad video address: {typed!r}")
    host = f"[{u.hostname}]" if ":" in u.hostname else u.hostname
    path = u.path if u.path not in ("", "/") else STREAM_PATH
    query = f"?{u.query}" if u.query else ""
    return f"http://{host}:{u.port or DEFAULT_CAMERA_PORT}{path}{query}"


def read_part(fp) -> bytes:
    """Next JPEG of a multipart/x-mixed-replace body. EOFError when the stream ends."""
    length = None
    while True:
        line = fp.readline(1024)
        if not line:
            raise EOFError("stream ended")
        line = line.strip()
        if not line:
            if length is None:
                continue  # the blank line after the previous part
            break
        name, _, value = line.partition(b":")
        if name.lower() == b"content-length":
            length = int(value)
            if not 0 < length <= MAX_FRAME:
                raise ValueError(f"bad frame length {length}")
    data = fp.read(length)
    if len(data) < length:
        raise EOFError("stream ended")
    return data


class VideoLink:
    """Keeps the stream open, reconnecting until stop().

    Callbacks (assign before start(); called from the worker thread):
        on_frame()          a new frame is ready: take_frame() returns the latest one
        on_state(state, detail)   state: connecting | playing | error
    """

    def __init__(
        self,
        *,
        connect_timeout: float = 12.0,
        frame_timeout: float = 3.0,
        retry_delay: float = 2.0,
    ):
        self.connect_timeout = connect_timeout  # the server waits for the camera to start
        self.frame_timeout = frame_timeout
        self.retry_delay = retry_delay
        self.on_frame: Callable[[], None] = _noop
        self.on_state: Callable[[str, str], None] = _noop
        self._lock = threading.Lock()
        self._frame: bytes | None = None
        self._quit = threading.Event()  # a fresh one for every start()
        self._thread: threading.Thread | None = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and not self._quit.is_set()

    def start(self, url: str) -> None:
        self.stop()
        self._quit = threading.Event()
        self._thread = threading.Thread(
            target=self._run, args=(url, self._quit), name="video-link", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        """Returns at once; the old thread ends by itself and reports nothing more."""
        self._quit.set()
        with self._lock:
            self._frame = None

    def join(self, timeout: float) -> None:
        if self._thread is not None:
            self._thread.join(timeout)

    def take_frame(self) -> bytes | None:
        """Latest frame not taken yet. Older ones are dropped, so the picture never lags."""
        with self._lock:
            frame, self._frame = self._frame, None
            return frame

    # -- worker ----------------------------------------------------------------

    def _run(self, url: str, quit_: threading.Event) -> None:
        def state(name: str, detail: str = "") -> None:
            if not quit_.is_set():
                self.on_state(name, detail)

        state("connecting", url)
        while not quit_.is_set():
            try:
                self._play(url, quit_, state)
            except (OSError, EOFError, ValueError, http.client.HTTPException) as e:
                state("error", str(e) or type(e).__name__)
            quit_.wait(self.retry_delay)

    def _play(self, url: str, quit_: threading.Event, state: Callable[..., None]) -> None:
        u = urlsplit(url)
        conn = http.client.HTTPConnection(u.hostname, u.port, timeout=self.connect_timeout)
        try:
            conn.connect()
            sock = conn.sock
            conn.request("GET", u.path + (f"?{u.query}" if u.query else ""))
            resp = conn.getresponse()
            if resp.status != 200:
                reason = resp.read(300).decode("utf-8", errors="replace").strip()
                raise OSError(reason or f"HTTP {resp.status}")
            sock.settimeout(self.frame_timeout)
            playing = False
            while not quit_.is_set():
                frame = read_part(resp)
                with self._lock:
                    if quit_.is_set():
                        return
                    pending, self._frame = self._frame, frame
                if not playing:
                    playing = True
                    state("playing", url)
                if pending is None:  # otherwise the GUI has not picked up the last signal yet
                    self.on_frame()
        finally:
            conn.close()


class FpsMeter:
    def __init__(self, window: float = 2.0):
        self.window = window
        self._times: list[float] = []

    def tick(self, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        self._times = [t for t in self._times if now - t <= self.window] + [now]

    def value(self, now: float | None = None) -> float:
        now = time.monotonic() if now is None else now
        return sum(now - t <= self.window for t in self._times) / self.window
