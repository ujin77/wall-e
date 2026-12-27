from collections import deque

import pytest

from robot_pi.tank import Battery, Config, Current, Status, Storage, Tank, TankError, TankTimeout


class FakeTransport:
    """Scripted transport: maps a sent command to the lines the firmware 'replies'."""

    def __init__(self, script: dict[str, list[str]], pending: list[str] | None = None):
        self.script = script
        self.rx: deque[bytes] = deque((line + "\r\n").encode() for line in pending or [])
        self.sent: list[str] = []

    def write(self, data: bytes) -> int:
        cmd = data.decode().rstrip("\n")
        self.sent.append(cmd)
        for line in self.script.get(cmd, []):
            self.rx.append((line + "\r\n").encode())
        return len(data)

    def readline(self) -> bytes:
        return self.rx.popleft() if self.rx else b""

    def close(self) -> None:
        pass


def make(script, pending=None) -> tuple[Tank, FakeTransport]:
    t = FakeTransport(script, pending)
    return Tank(t, reply_timeout=0.05), t


def test_wait_boot_parses_version():
    tank, _ = make({}, pending=["garbage", "EV BOOT tank_fw 1.2.3"])
    tank.wait_boot(0.1)
    assert tank.firmware_version == "1.2.3"


def test_wait_boot_timeout():
    tank, _ = make({})
    with pytest.raises(TankTimeout):
        tank.wait_boot(0.05)


def test_handshake_reads_version():
    tank, t = make({"V": ["VER tank_fw 0.3.0"]})
    assert tank.handshake() == "0.3.0"
    assert tank.firmware_version == "0.3.0"
    assert t.sent == ["", "V"]


def test_handshake_retries_after_stale_error():
    tank, t = make({"V": ["VER tank_fw 0.3.0"]}, pending=["ERR LEN"])
    assert tank.handshake() == "0.3.0"
    assert t.sent == ["", "V", "V"]


def test_handshake_timeout():
    tank, _ = make({})
    with pytest.raises(TankTimeout):
        tank.handshake(attempts=2)


def test_move_sends_command():
    tank, t = make({"M 500 -500": ["OK"]})
    tank.move(500, -500)
    assert t.sent == ["M 500 -500"]


def test_error_reply_raises():
    tank, _ = make({"M 2000 0": ["ERR RANGE"]})
    with pytest.raises(TankError) as ei:
        tank.move(2000, 0)
    assert ei.value.code == "RANGE"


def test_event_before_reply_is_collected():
    seen = []
    tank, _ = make({"Q": ["EV FAILSAFE", "ST 0 0 120 -40 1"]})
    tank.on_event = seen.append
    assert tank.status() == Status(0, 0, 120, -40, True)
    assert seen == ["EV FAILSAFE"]
    assert list(tank.events) == ["EV FAILSAFE"]


def test_config_and_battery():
    tank, _ = make({"C": ["CFG 2000 3000 0 228 500"], "B": ["BAT 13284 13301"]})
    assert tank.config() == Config(2000, 3000, 0, 228, 500)
    b = tank.battery()
    assert b == Battery(13284, 13301)
    assert b.volts == pytest.approx(13.284)


def test_snapshot():
    tank, _ = make(
        {
            "G": [
                "ALL 600 -600 450 -450 0 13420 -1840 0 78 215 -66 3605",
                "ALL 0 0 0 0 1 - - - - - -",
            ]
        }
    )
    s = tank.snapshot()
    assert (s.target_right, s.battery_ma, s.battery_over) == (-600, -1840, False)
    assert s.uptime_s == 3605
    assert (s.charge_percent, s.heading_deg, s.heading_offset) == (78, 215, -66)
    s = tank.snapshot()
    assert s.uptime_s is None  # firmware 0.7.0
    assert s.failsafe and s.battery_mv is None and s.heading_offset is None


def test_charge():
    tank, _ = make({"B SOC": ["SOC 78 2200 10000"], "B CAP 10000": ["OK"]})
    c = tank.charge()
    assert (c.percent, c.used_mah, c.capacity_mah) == (78, 2200, 10000)
    tank.set_battery_capacity(10000)
    tank, _ = make({"B SOC": ["SOC -1 0 0"]})
    assert tank.charge().percent is None


def test_heading():
    tank, _ = make({"H": ["HDG 215 -66 2"]})
    h = tank.heading()
    assert (h.deg, h.offset, h.chip) == (215, -66, 2)


def test_current():
    tank, _ = make({"I": ["CUR -8190 8191 1"]})
    c = tank.current()
    assert c == Current(-8190, 8191, True)
    assert c.amps == pytest.approx(-8.19)


def test_storage_and_save():
    tank, t = make({"F": ["FRAM 1 0"], "W": ["OK"], "W RST": ["ERR FRAM"]})
    assert tank.storage() == Storage(present=True, valid=False)
    tank.save_settings()
    with pytest.raises(TankError) as e:
        tank.reset_settings()
    assert e.value.code == "FRAM"
    assert t.sent == ["F", "W", "W RST"]


def test_version_and_ping():
    tank, _ = make({"V": ["VER tank_fw 0.4.0"], "P": ["PONG"]})
    assert tank.version() == "0.4.0"
    tank.ping()


def test_no_reply_times_out():
    tank, _ = make({})
    with pytest.raises(TankTimeout):
        tank.stop()


def test_too_long_command_rejected():
    tank, t = make({})
    with pytest.raises(ValueError):
        tank.command("X" * 40)
    assert t.sent == []


def test_command_length_check_can_be_skipped():
    long = "P" * 45
    tank, t = make({long: ["ERR LEN"]})
    with pytest.raises(ValueError):
        tank.command(long)
    with pytest.raises(TankError) as ei:
        tank.command(long, check_len=False)
    assert ei.value.code == "LEN"
    assert t.sent == [long]
