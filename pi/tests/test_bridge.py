"""TCP bridge: passthrough, stop on disconnect, takeover, and Tank over tcp://."""

import socket
import threading
import time

import pytest

from robot_pi.bridge import Bridge
from robot_pi.gui.link import TankLink
from robot_pi.tank import DEFAULT_TCP_PORT, Tank, is_network_port, normalize_port


@pytest.mark.parametrize(
    "typed, url",
    [
        ("/dev/ttyTank", "/dev/ttyTank"),
        ("/dev/cu.usbserial-1410", "/dev/cu.usbserial-1410"),
        ("COM3", "COM3"),
        ("sim://tank", "sim://tank"),
        ("rfc2217://pi:2217", "rfc2217://pi:2217"),
        ("tcp://wall-e.local:6000", "socket://wall-e.local:6000"),
        ("TCP://wall-e.local", f"socket://wall-e.local:{DEFAULT_TCP_PORT}"),
        ("socket://10.0.0.2:5555/", "socket://10.0.0.2:5555"),
        ("wall-e.local", f"socket://wall-e.local:{DEFAULT_TCP_PORT}"),
        (" 192.168.1.50:7000 ", "socket://192.168.1.50:7000"),
        ("[fe80::1]:5555", "socket://[fe80::1]:5555"),
    ],
)
def test_normalize_port(typed, url):
    assert normalize_port(typed) == url


def test_normalize_port_rejects_garbage_url():
    with pytest.raises(ValueError):
        normalize_port("tcp://bad host:1")
    assert is_network_port("wall-e.local")
    assert not is_network_port("/dev/ttyAMA0")


class FakeSerial:
    """One end of a socketpair posing as the UART; the test owns the other end."""

    def __init__(self, sock: socket.socket):
        self.sock = sock
        sock.setblocking(False)
        self.closed = False

    in_waiting = 0

    def fileno(self) -> int:
        return self.sock.fileno()

    def read(self, size: int = 1) -> bytes:
        try:
            return self.sock.recv(4096)
        except BlockingIOError:
            return b""

    def write(self, data: bytes) -> int:
        self.sock.sendall(data)
        return len(data)

    def reset_input_buffer(self) -> None:
        while self.read():
            pass

    def close(self) -> None:
        self.closed = True
        self.sock.close()


class Firmware:
    """Minimal tank_fw stand-in on the far end of the fake UART."""

    def __init__(self):
        self.lines: list[str] = []
        self.opened: list[FakeSerial] = []
        self.fail_open = False
        self.speed = (0, 0)
        self._socks: list[socket.socket] = []
        self._threads: list[threading.Thread] = []

    def open(self) -> FakeSerial:
        if self.fail_open:
            raise OSError("no such device")
        ours, theirs = socket.socketpair()
        ser = FakeSerial(ours)
        self.opened.append(ser)
        self._socks.append(theirs)
        t = threading.Thread(target=self._serve, args=(theirs,), daemon=True)
        t.start()
        self._threads.append(t)
        return ser

    def _serve(self, sock: socket.socket) -> None:
        buf = b""
        with sock:
            while True:
                try:
                    data = sock.recv(256)
                except OSError:
                    return
                if not data:
                    return
                buf += data
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode().strip()
                    if not line:  # like the firmware: an empty line gets no reply
                        continue
                    self.lines.append(line)
                    reply = self._reply(line)
                    try:
                        sock.sendall(reply.encode() + b"\n")
                    except OSError:
                        return

    def _reply(self, line: str) -> str:
        parts = line.split()
        if parts[0] == "M" and len(parts) == 3:
            self.speed = (int(parts[1]), int(parts[2]))
        elif parts[0] in ("S", "X"):
            self.speed = (0, 0)
        elif parts[0] == "Q":
            left, right = self.speed
            return f"ST {left} {right} {left} {right} 0"
        elif parts[0] == "B":
            return "BAT 13200 13190"
        elif parts[0] == "I":
            return "CUR 1840 1905 0"
        return {"V": "VER tank_fw 0.4.0", "P": "PONG"}.get(line, "OK")

    def emit(self, line: str) -> None:
        """Send an unsolicited line (EV ...) on the most recently opened port."""
        self._socks[-1].sendall(line.encode() + b"\n")

    def count(self, line: str) -> int:
        return self.lines.count(line)

    def wait_for(self, line: str, timeout: float = 2.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if line in self.lines:
                return True
            time.sleep(0.01)
        return False


@pytest.fixture
def bridge():
    fw = Firmware()
    br = Bridge(fw.open, host="127.0.0.1", port=0)
    t = threading.Thread(target=br.serve_forever, kwargs={"poll": 0.05}, daemon=True)
    t.start()
    yield br, fw
    br.shutdown()
    t.join(2)


def _client(br: Bridge) -> socket.socket:
    s = socket.create_connection(br.address, timeout=2)
    return s


def _readline(s: socket.socket) -> bytes:
    buf = b""
    while not buf.endswith(b"\n"):
        chunk = s.recv(1)
        if not chunk:
            break
        buf += chunk
    return buf


def test_passthrough_and_stop_on_disconnect(bridge):
    br, fw = bridge
    with _client(br) as c:
        c.sendall(b"P\n")
        assert _readline(c) == b"PONG\n"
        c.sendall(b"M 300 300\n")
        assert _readline(c) == b"OK\n"
    assert fw.wait_for("S"), fw.lines
    assert fw.lines[-1] == "S"
    end = time.monotonic() + 2
    while time.monotonic() < end and not fw.opened[0].closed:
        time.sleep(0.01)
    assert fw.opened[0].closed, "serial port must be released when the client leaves"
    assert not br.client_connected


def test_new_client_takes_over(bridge):
    br, fw = bridge
    first = _client(br)
    first.sendall(b"P\n")
    assert _readline(first) == b"PONG\n"
    with _client(br) as second:
        second.sendall(b"V\n")
        assert _readline(second) == b"VER tank_fw 0.4.0\n"
        assert "S" in fw.lines  # the old session was stopped before the new one started
        assert first.recv(16) == b""  # and its socket closed
    first.close()


def test_serial_open_failure_closes_client(bridge):
    br, fw = bridge
    fw.fail_open = True
    with _client(br) as c:
        assert c.recv(16) == b""
    assert not br.client_connected


def test_tank_over_tcp(bridge):
    br, fw = bridge
    host, port = br.address
    with Tank.open(f"tcp://{host}:{port}", reply_timeout=1.0) as tank:
        assert tank.firmware_version == "0.4.0"
        tank.move(100, -100)
    assert fw.wait_for("S")
    assert "M 100 -100" in fw.lines


def test_link_reports_lost_bridge(bridge):
    br, fw = bridge
    host, port = br.address
    states: list[tuple[str, str]] = []
    link = TankLink(poll_interval=0.05)
    link.on_state = lambda s, d: states.append((s, d))
    link.connect(f"{host}:{port}")
    end = time.monotonic() + 3
    while time.monotonic() < end and ("connected", "0.4.0") not in states:
        time.sleep(0.01)
    assert ("connected", "0.4.0") in states
    br.shutdown()  # the Pi side goes away: the GUI must notice, not hang
    end = time.monotonic() + 3
    while time.monotonic() < end and states[-1][0] not in ("error", "disconnected"):
        time.sleep(0.01)
    link.disconnect()
    assert states[-1][0] == "error", states
