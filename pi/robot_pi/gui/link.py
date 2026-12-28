"""Background serial link for the GUI (Qt-free, so it can be tested with a fake transport).

One worker thread owns the Tank client. The GUI never blocks on serial I/O: it
queues commands, sets a drive setpoint and gets results through callbacks,
which are called from the worker thread.
"""

from __future__ import annotations

import queue
import threading
import time
from collections.abc import Callable
from typing import Any

from ..tank import DEFAULT_BAUD, Tank, TankError, TankTimeout, Transport, open_transport
from .commands import parse_fields
from .sim import SIM_PORT, SimulatedTank

Opener = Callable[[], Transport]


def _noop(*_a: Any, **_kw: Any) -> None:
    pass


class LoggingTransport:
    """Wraps a transport and reports every line sent/received.

    `quiet` marks routine traffic (polling, drive keepalive) so the GUI can hide it.
    Async events (EV ...) are never quiet.
    """

    def __init__(self, inner: Transport, log: Callable[[str, str, bool], None]):
        self.inner = inner
        self.log = log
        self.quiet = False

    def write(self, data: bytes) -> int | None:
        self.log("tx", data.decode("ascii", errors="replace").rstrip("\r\n"), self.quiet)
        return self.inner.write(data)

    def readline(self) -> bytes:
        raw = self.inner.readline()
        if raw:
            line = raw.decode("ascii", errors="replace").strip()
            if line:
                self.log("rx", line, self.quiet and not line.startswith("EV "))
        return raw

    def close(self) -> None:
        self.inner.close()


class TankLink:
    """Connection to the motor controller, run in a background thread.

    Callbacks (assign before connect(); all are called from the worker thread):
        on_state(state, detail)   state: connecting | connected | disconnected | error
        on_log(direction, line, quiet)   direction: tx | rx | info | error
        on_status(fields)         ints from ST (5, or more on newer firmware)
        on_battery(mv)            filtered mV, or None (ERR NODATA)
        on_current(cur)           (filtered mA, over range), or None (no data / old firmware)
        on_heading(deg)           compass 0..359, or None (no data / old firmware)
        on_result(tag, cmd, reply, error)   for commands queued with send()
    """

    def __init__(
        self,
        *,
        reply_timeout: float = 0.5,
        drive_keepalive: float = 0.15,
        drive_min_interval: float = 0.04,
        poll_interval: float = 0.25,
        battery_every: int = 8,
        heading_every: int = 2,
    ):
        self.reply_timeout = reply_timeout
        self.drive_keepalive = drive_keepalive
        self.drive_min_interval = drive_min_interval
        self.poll_interval = poll_interval
        self.battery_every = battery_every
        self.heading_every = heading_every
        self.polling = True

        self.on_state: Callable[[str, str], None] = _noop
        self.on_log: Callable[[str, str, bool], None] = _noop
        self.on_status: Callable[[list[int]], None] = _noop
        self.on_battery: Callable[[int | None], None] = _noop
        self.on_current: Callable[[tuple[int, bool] | None], None] = _noop
        self.on_heading: Callable[[int | None], None] = _noop
        self.on_result: Callable[[Any, str, str | None, str | None], None] = _noop

        self._jobs: queue.Queue = queue.Queue()
        self._urgent: str | None = None
        self._drive = (0, 0)
        self._drive_ver = 0
        self._lock = threading.Lock()
        self._quit = threading.Event()
        self._thread: threading.Thread | None = None
        self.firmware_version: str | None = None

    # -- public API (any thread) -----------------------------------------

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def connect(self, port: str, baud: int = DEFAULT_BAUD, opener: Opener | None = None) -> None:
        if self.running:
            raise RuntimeError("already connected")
        if opener is None and port == SIM_PORT:
            opener = SimulatedTank
        if opener is None:

            def opener() -> Transport:
                return open_transport(port, baud, timeout=0.05)

        self._quit.clear()
        self._jobs = queue.Queue()
        self._urgent = None
        self._drive, self._drive_ver = (0, 0), 0
        self._thread = threading.Thread(
            target=self._run, args=(port, opener), name="tank-link", daemon=True
        )
        self._thread.start()

    def disconnect(self, wait: float = 2.0) -> None:
        self._quit.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(wait)

    def send(self, cmd: str, tag: Any = None, *, check_len: bool = True) -> None:
        """Queue a raw command; the reply comes back through on_result."""
        self._jobs.put(("cmd", tag, cmd, check_len))

    def call(self, fn: Callable[[Callable[..., str]], None]) -> None:
        """Run fn(send) in the worker thread; send(cmd, check_len=True) -> reply."""
        self._jobs.put(("call", fn))

    def set_drive(self, left: int, right: int) -> None:
        with self._lock:
            if (left, right) != self._drive:
                self._drive = (int(left), int(right))
                self._drive_ver += 1

    def stop(self, emergency: bool = False) -> None:
        """Zero the drive setpoint and send S (or X) ahead of anything queued."""
        with self._lock:
            self._drive = (0, 0)
            self._drive_ver += 1
            self._urgent = "X" if emergency else (self._urgent or "S")

    # -- worker ------------------------------------------------------------

    def _log(self, direction: str, line: str, quiet: bool = False) -> None:
        self.on_log(direction, line, quiet)

    def _run(self, port: str, opener: Opener) -> None:
        self.on_state("connecting", port)
        try:
            transport = opener()
        except Exception as e:  # serial.SerialException, OSError, ...
            self._log("error", f"не вдалося відкрити {port}: {e}")
            self.on_state("error", str(e))
            return

        lt = LoggingTransport(transport, self._log)
        tank = Tank(lt, reply_timeout=self.reply_timeout)
        try:
            self._handshake(tank)
        except Exception as e:
            self._log("error", f"контролер не відповідає: {e}")
            self.on_state("error", str(e))
            lt.close()
            return

        self.on_state("connected", self.firmware_version or "?")
        reason = ""
        try:
            self._loop(tank, lt)
        except Exception as e:  # protocol errors are handled in the loop: this is a lost port
            reason = str(e)
            self._log("error", f"зв'язок втрачено: {e}")
        finally:
            if not reason:
                try:  # leave the tank stopped
                    tank.command("S")
                except Exception:
                    pass
            try:
                lt.close()
            except Exception:
                pass
        self.on_state("error" if reason else "disconnected", reason)

    def _handshake(self, tank: Tank) -> None:
        """Over UART EV BOOT comes at power-up only: ask V instead of waiting for it."""
        self.firmware_version = tank.handshake()

    def _guarded(self, tank: Tank, lt: LoggingTransport, cmd: str, quiet: bool) -> str | None:
        """Send a routine command; log protocol errors instead of raising them."""
        lt.quiet = quiet
        try:
            return tank.command(cmd)
        except TankError as e:
            self._log("error", f"{cmd} -> ERR {e.code}")
        except TankTimeout:
            self._log("error", f"{cmd}: немає відповіді")
        finally:
            lt.quiet = False
        return None

    def _loop(self, tank: Tank, lt: LoggingTransport) -> None:
        sent_ver = 0
        last_drive = last_poll = 0.0
        polls = 0
        while not self._quit.is_set():
            with self._lock:
                urgent, self._urgent = self._urgent, None
            if urgent:
                self._guarded(tank, lt, urgent, quiet=False)

            try:
                job = self._jobs.get(timeout=0.01)
            except queue.Empty:
                job = None
            if job is not None:
                self._do_job(tank, job)

            now = time.monotonic()
            with self._lock:
                (left, right), ver = self._drive, self._drive_ver
            changed = ver != sent_ver
            moving = (left, right) != (0, 0)
            if (changed and now - last_drive >= self.drive_min_interval) or (
                moving and now - last_drive >= self.drive_keepalive
            ):
                sent_ver = ver
                last_drive = now
                self._guarded(tank, lt, f"M {left} {right}", quiet=True)

            if self.polling and now - last_poll >= self.poll_interval:
                last_poll = now
                reply = self._guarded(tank, lt, "Q", quiet=True)
                fields = parse_fields(reply, "ST", 5) if reply else None
                if fields is not None:
                    self.on_status([int(p) for p in reply.split()[1:]])
                polls += 1
                if polls % self.battery_every == 1:
                    self._poll_battery(tank, lt)
                if polls % self.heading_every == 0:
                    self._poll_heading(tank, lt)

    def _poll_battery(self, tank: Tank, lt: LoggingTransport) -> None:
        lt.quiet = True
        try:
            reply = tank.command("B")
            fields = parse_fields(reply, "BAT", 2)
            if fields:
                self.on_battery(fields[0])
            fields = parse_fields(self._current_reply(tank), "CUR", 3)
            self.on_current((fields[0], bool(fields[2])) if fields else None)
        except TankError:
            self.on_battery(None)
        except TankTimeout:
            pass
        finally:
            lt.quiet = False

    def _poll_heading(self, tank: Tank, lt: LoggingTransport) -> None:
        lt.quiet = True
        try:
            fields = parse_fields(tank.command("H"), "HDG", 1)
        except (TankError, TankTimeout):  # no compass, or firmware before 0.6.0
            fields = None
        finally:
            lt.quiet = False
        self.on_heading(fields[0] if fields else None)

    @staticmethod
    def _current_reply(tank: Tank) -> str:
        try:
            return tank.command("I")
        except TankError:  # ERR CMD: firmware before 0.5.0 measures no current
            return ""

    def _do_job(self, tank: Tank, job: tuple) -> None:
        if job[0] == "cmd":
            _, tag, cmd, check_len = job
            try:
                reply = tank.command(cmd, check_len=check_len)
            except TankError as e:
                self.on_result(tag, cmd, None, f"ERR {e.code}")
            except (TankTimeout, ValueError) as e:
                self.on_result(tag, cmd, None, str(e))
            else:
                self.on_result(tag, cmd, reply, None)
        elif job[0] == "call":
            try:
                job[1](tank.command)
            except (TankError, TankTimeout, ValueError) as e:
                self._log("error", f"помилка: {e}")
