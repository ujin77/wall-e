"""TCP <-> UART bridge: lets a remote host (the desktop GUI on a Mac) drive the tank over Wi-Fi.

Runs on the Pi as `robot-tank-bridge` (systemd unit wall-e-bridge, see the ansible role).
Client bytes go to the UART unchanged, so any client that speaks docs/protocol.md works:
the GUI or `robot-tank --port tcp://wall-e.local`.

Rules:
* One client at a time. A new connection takes over from the old one: after a Wi-Fi drop
  the old TCP session may stay half-open for minutes, and the user must be able to reconnect.
* Without telemetry the serial port is opened only while a client is connected, so `robot-tank`
  can use it locally on the Pi when nobody is connected remotely. With telemetry (--mqtt-host)
  the bridge keeps it open all the time; use `robot-tank --port localhost:5555` on the Pi then.
* When a client goes away the bridge sends S (smooth stop). A silently dead link is caught
  by the firmware failsafe (T) because the keepalives stop arriving.

Telemetry (telemetry.py) shares the UART with the client: the bridge injects its own command
lines between the client's lines and routes the replies. The firmware answers every non-empty
line with exactly one line, in order, so a FIFO of who sent which line is enough; `EV ...` lines
are asynchronous and go to both the client and the telemetry sink.
"""

from __future__ import annotations

import argparse
import logging
import os
import selectors
import signal
import socket
import sys
import time
from collections import deque
from collections.abc import Callable
from typing import Protocol

from .pistats import PiStats
from .tank import DEFAULT_BAUD, DEFAULT_TCP_PORT, MAX_LINE
from .telemetry import (
    DEFAULT_IDLE_AFTER,
    DEFAULT_IDLE_FACTOR,
    DEFAULT_INTERVAL,
    DEFAULT_TOPIC,
    MqttSink,
    ReplyCallback,
    Telemetry,
)

log = logging.getLogger("robot_pi.bridge")

SEND_TIMEOUT = 2.0  # a client that does not take our data for this long is dropped
STOP_SETTLE = 0.1  # time for the reply to S before the input is flushed (per-session mode)
REPLY_TIMEOUT = 1.0  # a reply that has not come by now is considered lost
SERIAL_RETRY = 2.0  # how often to retry opening the UART when it is held open
MAX_RX_LINE = 1024  # serial bytes without a newline beyond this are passed on as they are

_CLIENT, _DROP, _BRIDGE = "client", "drop", "bridge"


class SerialLike(Protocol):
    """What the bridge needs from pyserial's Serial (POSIX: fileno() for select)."""

    in_waiting: int

    def fileno(self) -> int: ...
    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def reset_input_buffer(self) -> None: ...
    def close(self) -> None: ...


SerialOpener = Callable[[], SerialLike]


def _set_keepalive(sock: socket.socket) -> None:
    """Detect a dead peer in ~15 s instead of hours (Linux option names; ignored elsewhere)."""
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    for name, value in (("TCP_KEEPIDLE", 5), ("TCP_KEEPINTVL", 2), ("TCP_KEEPCNT", 5)):
        opt = getattr(socket, name, None)
        if opt is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, opt, value)
            except OSError:
                pass


class Bridge:
    def __init__(
        self,
        open_serial: SerialOpener,
        host: str = "0.0.0.0",
        port: int = DEFAULT_TCP_PORT,
        telemetry: Telemetry | None = None,
    ):
        self._open_serial = open_serial
        self._telemetry = telemetry
        self._hold = telemetry is not None  # keep the UART open between client sessions
        self._sel = selectors.DefaultSelector()
        self._server = socket.create_server((host, port), reuse_port=False)
        self._server.setblocking(False)
        self._sel.register(self._server, selectors.EVENT_READ, "accept")
        self._client: socket.socket | None = None
        self._peer = ""
        self._ser: SerialLike | None = None
        self._ser_fd = -1
        self._ser_retry = 0.0
        self._quit = False
        # reply routing: one entry per line the firmware will answer, oldest first
        self._pending: deque[tuple[str, float, ReplyCallback | None]] = deque()
        self._rx = bytearray()  # serial bytes after the last newline
        # the client's current line as the firmware sees it (\r dropped, overflow -> ERR LEN)
        self._line_len = 0
        self._line_overflow = False
        self._line_first = 0  # first byte of the client's current line (command letter)
        self._client_last = 0.0
        self._client_last_move = 0.0

    @property
    def address(self) -> tuple[str, int]:
        return self._server.getsockname()[:2]

    @property
    def client_connected(self) -> bool:
        return self._client is not None

    @property
    def client_last_line(self) -> float:
        """monotonic() of the client's last complete line (or of its connection)."""
        return self._client_last

    @property
    def client_last_move(self) -> float:
        """monotonic() of the client's last M (drive) line."""
        return self._client_last_move

    @property
    def serial_open(self) -> bool:
        return self._ser is not None

    def shutdown(self) -> None:
        """Ask serve_forever() to return (safe from a signal handler or another thread)."""
        self._quit = True

    def close(self) -> None:
        self._drop_client("bridge stopped")
        self._close_serial()
        self._sel.unregister(self._server)
        self._server.close()
        self._sel.close()

    # -- main loop -----------------------------------------------------------

    def serve_forever(self, poll: float = 0.5) -> None:
        log.info("listening on %s:%d", *self.address)
        if self._telemetry is not None:
            poll = min(poll, self._telemetry.interval / 10)
        try:
            while not self._quit:
                self.serve_once(poll)
        finally:
            self.close()

    def serve_once(self, timeout: float) -> None:
        for key, _ in self._sel.select(timeout):
            if key.data == "accept":
                self._accept()
            elif key.data == "client":
                self._from_client()
            elif key.data == "serial":
                self._from_serial()
        now = time.monotonic()
        self._expire(now)
        if self._hold and self._ser is None and now >= self._ser_retry:
            self._try_open_serial(now)
        if self._telemetry is not None:  # also without the UART: Pi stats still go out
            self._telemetry.tick(self, now)

    # -- serial port -----------------------------------------------------------

    def _try_open_serial(self, now: float) -> bool:
        try:
            ser = self._open_serial()
            ser.reset_input_buffer()
        except Exception as e:  # serial.SerialException, OSError
            if self._ser_retry == 0.0 or not self._hold:
                log.error("cannot open the serial port: %s", e)
            self._ser_retry = now + SERIAL_RETRY
            return False
        if self._hold:
            log.info("serial port open")
        self._ser_retry = 0.0
        self._ser, self._ser_fd = ser, ser.fileno()
        self._sel.register(self._ser_fd, selectors.EVENT_READ, "serial")
        return True

    def _close_serial(self) -> None:
        ser, self._ser = self._ser, None
        if ser is None:
            return
        try:
            self._sel.unregister(self._ser_fd)
        except (KeyError, ValueError):
            pass
        self._ser_fd = -1
        try:
            ser.close()
        except Exception:
            pass
        for owner, _, cb in self._pending:
            if owner == _BRIDGE and cb is not None:
                cb(None)
        self._pending.clear()
        self._rx.clear()

    def _serial_failed(self, what: str, e: Exception) -> None:
        self._drop_client(f"serial {what} failed: {e}", stop=False)
        self._close_serial()
        self._ser_retry = time.monotonic() + SERIAL_RETRY
        if self._hold:
            log.error("serial %s failed: %s; retrying", what, e)

    def inject(self, cmd: str, on_reply: ReplyCallback) -> bool:
        """Send one of the bridge's own command lines; the reply goes to on_reply, not the client.

        Refused (False) while the client is in the middle of a line: ours would be glued to it.
        """
        if self._ser is None or self._line_len or self._line_overflow:
            return False
        self._pending.append((_BRIDGE, time.monotonic(), on_reply))
        try:
            self._ser.write(cmd.encode("ascii") + b"\n")
        except Exception as e:
            self._serial_failed("write", e)
            return False
        return True

    # -- client --------------------------------------------------------------

    def _accept(self) -> None:
        try:
            sock, addr = self._server.accept()
        except BlockingIOError:
            return
        peer = f"{addr[0]}:{addr[1]}"
        if self._client is not None:
            self._drop_client(f"taken over by {peer}")
        if self._ser is None and not self._try_open_serial(time.monotonic()):
            log.error("%s: no serial port, connection closed", peer)
            sock.close()
            return
        sock.setblocking(True)
        sock.settimeout(SEND_TIMEOUT)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        _set_keepalive(sock)
        self._client, self._peer = sock, peer
        self._line_len, self._line_overflow = 0, False
        self._client_last = time.monotonic()
        self._sel.register(sock, selectors.EVENT_READ, "client")
        log.info("%s connected", peer)

    def _from_client(self) -> None:
        assert self._client is not None and self._ser is not None
        try:
            data = self._client.recv(4096)
        except OSError as e:  # ECONNRESET, keepalive timeout, ...
            self._drop_client(f"connection lost: {e}")
            return
        if not data:
            self._drop_client("disconnected")
            return
        self._track_client_lines(data)
        try:
            self._ser.write(data)
        except Exception as e:
            self._serial_failed("write", e)

    def _track_client_lines(self, data: bytes) -> None:
        """Mirror the firmware's line reader: queue a reply slot for each line it will answer."""
        now = time.monotonic()
        for c in data:
            if c == 0x0D:  # \r is ignored
                continue
            if c == 0x0A:
                if self._line_overflow or self._line_len:  # ERR LEN or a normal reply
                    self._pending.append((_CLIENT, now, None))
                    self._client_last = now
                    if self._line_first == 0x4D:  # M
                        self._client_last_move = now
                self._line_len, self._line_overflow = 0, False
            elif self._line_len < MAX_LINE:
                if not self._line_len:
                    self._line_first = c
                self._line_len += 1
            else:
                self._line_overflow = True

    def _drop_client(self, reason: str, stop: bool = True) -> None:
        if self._client is None:
            return
        client = self._client
        self._client = None
        try:
            self._sel.unregister(client)
        except (KeyError, ValueError):
            pass
        try:
            client.close()
        except OSError:
            pass
        # replies still on their way belong to nobody now (and not to the next client)
        self._pending = deque(
            (_DROP if owner == _CLIENT else owner, t, cb) for owner, t, cb in self._pending
        )
        ser = self._ser
        if stop and ser is not None:
            now = time.monotonic()
            if self._line_len or self._line_overflow:  # the newline ends a half-sent line
                self._pending.append((_DROP, now, None))
            self._pending.append((_DROP, now, None))  # the reply to S
            try:
                ser.write(b"\nS\n")
            except Exception as e:
                log.warning("could not send S after the client left: %s", e)
        self._line_len, self._line_overflow = 0, False
        if not self._hold:
            if stop and ser is not None:
                try:
                    time.sleep(STOP_SETTLE)
                    ser.reset_input_buffer()
                except Exception:
                    pass
            self._close_serial()
        log.info("%s: %s%s", self._peer, reason, ", tank stopped" if stop and ser else "")

    # -- replies ------------------------------------------------------------

    def _from_serial(self) -> None:
        assert self._ser is not None
        try:
            data = self._ser.read(self._ser.in_waiting or 1)
        except Exception as e:  # USB adapter pulled out
            self._serial_failed("read", e)
            return
        if not data:
            return
        self._rx += data
        while self._ser is not None:
            nl = self._rx.find(b"\n")
            if nl < 0:
                break
            line = bytes(self._rx[: nl + 1])
            del self._rx[: nl + 1]
            self._route(line)
        if len(self._rx) > MAX_RX_LINE:  # not our protocol: just pass it on
            line = bytes(self._rx)
            self._rx.clear()
            self._to_client(line)

    def _route(self, raw: bytes) -> None:
        text = raw.decode("ascii", errors="replace").strip()
        if text.startswith("EV "):
            self._to_client(raw)
            if self._telemetry is not None:
                self._telemetry.event(text)
            return
        if not text:
            self._to_client(raw)
            return
        self._expire(time.monotonic())
        owner, _, cb = self._pending.popleft() if self._pending else (_CLIENT, 0.0, None)
        if owner == _CLIENT:
            self._to_client(raw)
        elif owner == _BRIDGE and cb is not None:
            cb(text)

    def _expire(self, now: float) -> None:
        """Forget reply slots that waited too long (lost line, firmware reset)."""
        while self._pending and now - self._pending[0][1] > REPLY_TIMEOUT:
            owner, _, cb = self._pending.popleft()
            log.debug("no reply for a %s line", owner)
            if owner == _BRIDGE and cb is not None:
                cb(None)

    def _to_client(self, data: bytes) -> None:
        if self._client is None:
            return
        try:
            self._client.sendall(data)
        except OSError as e:  # includes socket.timeout: the client stopped reading
            self._drop_client(f"send failed: {e}")


def serial_opener(port: str, baud: int) -> SerialOpener:
    def opener() -> SerialLike:
        import serial

        return serial.Serial(port, baud, timeout=0)

    return opener


def _env_flag(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")


def _read_password(args: argparse.Namespace) -> str | None:
    if args.mqtt_password_file:
        with open(args.mqtt_password_file, encoding="utf-8") as f:
            return f.read().strip()
    return os.environ.get("ROBOT_MQTT_PASSWORD") or None


def main(argv: list[str] | None = None) -> int:
    env = os.environ.get
    p = argparse.ArgumentParser(prog="robot-tank-bridge", description=__doc__.splitlines()[0])
    p.add_argument(
        "--serial",
        default=env("ROBOT_TANK_PORT", "/dev/ttyTank"),
        help="controller UART (default /dev/ttyTank or $ROBOT_TANK_PORT)",
    )
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    p.add_argument("--host", default="0.0.0.0", help="address to listen on (default all)")
    p.add_argument("--port", type=int, default=DEFAULT_TCP_PORT, help="TCP port")
    p.add_argument("-v", "--verbose", action="store_true")

    m = p.add_argument_group(
        "MQTT telemetry",
        "Publish status (Q) and battery (B, I) once per interval. Enabled when a broker host is "
        "set. Every option also reads a ROBOT_MQTT_* environment variable (the systemd unit's "
        "EnvironmentFile); the password is read only from $ROBOT_MQTT_PASSWORD or a file, "
        "never from the command line.",
    )
    m.add_argument("--mqtt-host", default=env("ROBOT_MQTT_HOST"), help="broker ($ROBOT_MQTT_HOST)")
    m.add_argument(
        "--mqtt-port",
        type=int,
        default=int(env("ROBOT_MQTT_PORT", "0")) or None,
        help="broker port (default 1883, 8883 with TLS; $ROBOT_MQTT_PORT)",
    )
    m.add_argument("--mqtt-user", default=env("ROBOT_MQTT_USER"), help="$ROBOT_MQTT_USER")
    m.add_argument(
        "--mqtt-password-file",
        default=env("ROBOT_MQTT_PASSWORD_FILE"),
        help="file with the password ($ROBOT_MQTT_PASSWORD_FILE; or $ROBOT_MQTT_PASSWORD)",
    )
    m.add_argument(
        "--mqtt-topic",
        default=env("ROBOT_MQTT_TOPIC", DEFAULT_TOPIC),
        help=f"topic prefix: <prefix>/telemetry, /event, /status (default {DEFAULT_TOPIC})",
    )
    m.add_argument("--mqtt-client-id", default=env("ROBOT_MQTT_CLIENT_ID"))
    m.add_argument(
        "--mqtt-interval",
        type=float,
        default=float(env("ROBOT_MQTT_INTERVAL", str(DEFAULT_INTERVAL))),
        help=f"seconds between telemetry messages (default {DEFAULT_INTERVAL:g})",
    )
    m.add_argument(
        "--mqtt-idle-after",
        type=float,
        default=float(env("ROBOT_MQTT_IDLE_AFTER", str(DEFAULT_IDLE_AFTER))),
        help=f"tank at rest this many seconds -> slower telemetry (default {DEFAULT_IDLE_AFTER:g})",
    )
    m.add_argument(
        "--mqtt-idle-factor",
        type=float,
        default=float(env("ROBOT_MQTT_IDLE_FACTOR", str(DEFAULT_IDLE_FACTOR))),
        help=f"interval multiplier while idle, 1 = off (default {DEFAULT_IDLE_FACTOR})",
    )
    m.add_argument(
        "--mqtt-no-pi-stats",
        action="store_true",
        default=_env_flag("ROBOT_MQTT_NO_PI_STATS"),
        help="leave out the Pi's own health (pi_* fields: temperature, CPU, memory, Wi-Fi, ...)",
    )
    m.add_argument(
        "--mqtt-wifi-iface",
        default=env("ROBOT_MQTT_WIFI_IFACE", "wlan0"),
        help="interface for pi_wifi_rssi (default wlan0)",
    )
    m.add_argument(
        "--mqtt-tls", action="store_true", default=_env_flag("ROBOT_MQTT_TLS"), help="use TLS"
    )
    m.add_argument("--mqtt-ca", default=env("ROBOT_MQTT_CA"), help="CA bundle for TLS")
    m.add_argument(
        "--mqtt-qos",
        type=int,
        choices=(0, 1, 2),
        default=int(env("ROBOT_MQTT_QOS", "0")),
        help="QoS of telemetry and events (default 0)",
    )
    m.add_argument(
        "--mqtt-retain",
        action="store_true",
        default=_env_flag("ROBOT_MQTT_RETAIN"),
        help="retain the last telemetry message",
    )
    args = p.parse_args(argv)

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(levelname)s %(message)s",  # journald adds the time
    )
    logging.getLogger("paho").setLevel(logging.WARNING)

    sink: MqttSink | None = None
    telemetry: Telemetry | None = None
    if args.mqtt_host:
        if args.mqtt_interval < 0.2:
            p.error("--mqtt-interval must be at least 0.2 s")
        try:
            sink = MqttSink(
                args.mqtt_host,
                args.mqtt_port,
                username=args.mqtt_user,
                password=_read_password(args),
                topic=args.mqtt_topic,
                client_id=args.mqtt_client_id,
                tls=args.mqtt_tls,
                ca_certs=args.mqtt_ca,
                qos=args.mqtt_qos,
                retain=args.mqtt_retain,
            )
        except (RuntimeError, OSError) as e:
            log.error("MQTT: %s", e)
            return 1
        stats = None if args.mqtt_no_pi_stats else PiStats(wifi_iface=args.mqtt_wifi_iface)
        telemetry = Telemetry(
            sink,
            args.mqtt_interval,
            args.mqtt_idle_after,
            args.mqtt_idle_factor,
            host_stats=stats.read if stats else None,
        )

    try:
        bridge = Bridge(serial_opener(args.serial, args.baud), args.host, args.port, telemetry)
    except OSError as e:
        log.error("cannot listen on %s:%d: %s", args.host, args.port, e)
        return 1
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: bridge.shutdown())
    if sink is not None:
        sink.start()
    try:
        bridge.serve_forever()
    finally:
        if sink is not None:
            sink.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
