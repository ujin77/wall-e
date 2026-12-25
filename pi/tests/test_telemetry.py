"""Bridge telemetry: Q/B/I polling shared with a remote client, failsafe guard, MQTT sink."""

import socket
import threading
import time

import pytest
from test_bridge import Firmware, _readline

from robot_pi.bridge import Bridge
from robot_pi.tank import Tank
from robot_pi.telemetry import Telemetry


class ListSink:
    def __init__(self):
        self.messages: list[dict] = []
        self.events: list[str] = []

    def telemetry(self, data: dict) -> None:
        self.messages.append(data)

    def event(self, line: str) -> None:
        self.events.append(line)


def _wait(cond, timeout: float = 3.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def tbridge():
    fw = Firmware()
    sink = ListSink()
    br = Bridge(fw.open, host="127.0.0.1", port=0, telemetry=Telemetry(sink, interval=0.1))
    t = threading.Thread(target=br.serve_forever, kwargs={"poll": 0.02}, daemon=True)
    t.start()
    yield br, fw, sink
    br.shutdown()
    t.join(2)


def _client(br: Bridge) -> socket.socket:
    return socket.create_connection(br.address, timeout=2)


def test_publishes_without_client(tbridge):
    br, fw, sink = tbridge
    assert _wait(lambda: len(sink.messages) >= 3)
    msg = sink.messages[-1]
    assert msg["battery_mv"] == 13200 and msg["battery_block_mv"] == 13190
    assert msg["battery_ma"] == 1840 and msg["battery_block_ma"] == 1905
    assert msg["battery_over_range"] is False
    assert msg["target_left"] == 0 and msg["failsafe"] is False
    assert msg["client_connected"] is False
    assert len(fw.opened) == 1 and not fw.opened[0].closed  # held open, not per poll


def test_client_gets_only_its_own_replies(tbridge):
    br, fw, sink = tbridge
    with _client(br) as c:
        for _ in range(30):  # active client: telemetry keeps running in between
            c.sendall(b"P\n")
            assert _readline(c) == b"PONG\n"
            c.sendall(b"V\nC\n")
            assert _readline(c) == b"VER tank_fw 0.4.0\n"
            assert _readline(c) == b"OK\n"
            time.sleep(0.01)
        assert _wait(lambda: any(m["client_connected"] for m in sink.messages))
    assert fw.count("Q") >= 3


def test_half_sent_line_is_not_split_by_polls(tbridge):
    br, fw, sink = tbridge
    with _client(br) as c:
        c.sendall(b"M 10")
        time.sleep(0.35)  # several poll intervals pass mid-line
        c.sendall(b"0 100\n")
        assert _readline(c) == b"OK\n"
        assert fw.wait_for("M 100 100")


def test_silent_client_while_moving_gets_no_polls(tbridge):
    br, fw, sink = tbridge
    c = _client(br)
    c.sendall(b"M 300 300\n")
    assert _readline(c) == b"OK\n"
    assert br.client_last_move > 0
    assert _wait(lambda: sink.messages and sink.messages[-1]["target_left"] == 300)
    time.sleep(0.6)  # the client went quiet: polls must stop so the firmware failsafe can fire
    before = fw.count("Q")
    time.sleep(0.5)
    assert fw.count("Q") == before
    c.close()  # client gone: the bridge stops the tank and polling resumes
    assert fw.wait_for("S")
    assert _wait(lambda: fw.count("Q") > before + 2)
    assert sink.messages[-1]["target_left"] == 0
    assert not fw.opened[0].closed


def test_silent_client_at_rest_still_polled(tbridge):
    br, fw, sink = tbridge
    with _client(br):
        time.sleep(0.7)
        before = len(sink.messages)
        assert _wait(lambda: len(sink.messages) > before + 2)


def test_events_go_to_client_and_sink(tbridge):
    br, fw, sink = tbridge
    with _client(br) as c:
        assert _wait(lambda: fw.count("Q") > 0)
        fw.emit("EV FAILSAFE")
        assert _readline(c) == b"EV FAILSAFE\n"
    assert _wait(lambda: "EV FAILSAFE" in sink.events)


def test_stop_reply_does_not_reach_next_client(tbridge):
    br, fw, sink = tbridge
    first = _client(br)
    first.sendall(b"M 200 200\n")
    assert _readline(first) == b"OK\n"
    with _client(br) as second:  # takeover: S goes out, its OK is the bridge's
        assert fw.wait_for("S")
        second.sendall(b"P\n")
        assert _readline(second) == b"PONG\n"
    first.close()


def test_tank_client_through_held_port(tbridge):
    br, fw, sink = tbridge
    host, port = br.address
    with Tank.open(f"tcp://{host}:{port}", reply_timeout=1.0) as tank:
        for _ in range(20):
            assert tank.status().target_left == 0
            assert tank.battery().mv == 13200
            time.sleep(0.01)
    assert _wait(lambda: len(sink.messages) >= 2)


class FakeBridgeView:
    client_connected = False
    client_last_line = 0.0
    client_last_move = 0.0
    serial_open = True

    def __init__(self):
        self.sent: list[str] = []

    def inject(self, cmd, on_reply):
        self.sent.append(cmd)
        on_reply({"Q": "ST 0 0 0 0 0", "B": "ERR NODATA", "I": "ERR NODATA"}[cmd])
        return True


def test_interval_grid_and_null_battery():
    sink = ListSink()
    tel = Telemetry(sink, interval=1.0, idle_factor=1)
    view = FakeBridgeView()
    for now in (100.0, 100.5, 100.99, 101.0, 101.2, 102.05, 110.0, 110.5, 111.0):
        tel.tick(view, now)
    # 100, 101, 102.05 (on the grid), then 110 after a stall restarts it, 111
    assert view.sent.count("Q") == 5
    assert sink.messages[0]["battery_mv"] is None  # ERR NODATA
    assert sink.messages[0]["battery_ma"] is None


def test_old_firmware_without_current():
    sink = ListSink()
    view = FakeBridgeView()
    replies = {"Q": "ST 0 0 0 0 0", "B": "BAT 13200 13190", "I": "ERR CMD"}
    view.inject = lambda cmd, cb: (cb(replies[cmd]), True)[1]
    Telemetry(sink).tick(view, 100.0)
    assert sink.messages[0]["battery_mv"] == 13200
    assert sink.messages[0]["battery_ma"] is None


def test_mqtt_sink_settings():
    pytest.importorskip("paho.mqtt.client")
    from robot_pi.telemetry import MqttSink

    assert MqttSink("broker", topic="robot/").port == 1883
    sink = MqttSink("broker", tls=True, username="u", password="p")
    assert (sink.port, sink.topic) == (8883, "wall-e")
    assert MqttSink("broker", 1884).port == 1884


def test_mqtt_sink_publishes_each_field():
    pytest.importorskip("paho.mqtt.client")
    from robot_pi.telemetry import MqttSink

    sent: list[tuple[str, str, bool]] = []

    class FakeClient:
        def publish(self, topic, payload, qos=0, retain=False):
            sent.append((topic, payload, retain))

    sink = MqttSink("broker", topic="robot", retain=True)
    sink._c = FakeClient()
    sink.telemetry({"battery_mv": 13200, "failsafe": False, "battery_block_mv": None})
    assert sent == []  # not connected yet: nothing is queued
    sink.connected = True
    sink.telemetry({"battery_mv": 13200, "failsafe": False, "battery_block_mv": None})
    assert sent == [
        (
            "robot/telemetry",
            '{"battery_mv":13200,"failsafe":false,"battery_block_mv":null}',
            True,
        ),
        ("robot/telemetry/battery_mv", "13200", True),
        ("robot/telemetry/failsafe", "false", True),
        ("robot/telemetry/battery_block_mv", "null", True),
    ]


def test_idle_slows_down_and_drive_wakes_up():
    sink = ListSink()
    tel = Telemetry(sink, interval=1.0, idle_after=10.0, idle_factor=10)
    view = FakeBridgeView()
    view.client_last_move = 0.0
    t = 0.0
    while t < 40.0:  # at rest from the start: 1 s polls for 10 s, then every 10 s
        tel.tick(view, 100.0 + t)
        t = round(t + 0.1, 1)
    polls = len(sink.messages)
    assert 10 + 3 <= polls <= 11 + 3, polls
    view.client_last_move = 140.05  # the client sends M: poll at once, back to 1 s
    tel.tick(view, 140.1)
    assert len(sink.messages) == polls + 1
    tel.tick(view, 140.6)
    assert len(sink.messages) == polls + 1
    tel.tick(view, 141.1)
    assert len(sink.messages) == polls + 2


def test_moving_status_keeps_fast_interval():
    sink = ListSink()
    tel = Telemetry(sink, interval=1.0, idle_after=2.0, idle_factor=10)
    view = FakeBridgeView()
    view.client_last_move = 0.0
    replies = {"Q": "ST 300 300 280 280 0", "B": "BAT 1 1", "I": "CUR 1 1 0"}
    view.inject = lambda cmd, cb: (cb(replies[cmd]), True)[1]
    for i in range(100):
        tel.tick(view, 100.0 + i * 0.1)
    assert len(sink.messages) == 10  # still once a second after idle_after


def test_pi_stats_go_out_without_the_controller():
    sink = ListSink()
    tel = Telemetry(sink, interval=1.0, host_stats=lambda: {"pi_cpu_temp": 47.5})
    view = FakeBridgeView()
    view.serial_open = False
    tel.tick(view, 100.0)
    msg = sink.messages[-1]
    assert msg["mcu_online"] is False and msg["target_left"] is None
    assert msg["pi_cpu_temp"] == 47.5
    view.serial_open = True
    tel.tick(view, 101.0)
    msg = sink.messages[-1]
    assert msg["mcu_online"] is True and msg["target_left"] == 0
    assert msg["pi_cpu_temp"] == 47.5


def test_broken_pi_stats_do_not_stop_telemetry():
    sink = ListSink()

    def boom() -> dict:
        raise RuntimeError("sysfs exploded")

    tel = Telemetry(sink, interval=1.0, host_stats=boom)
    tel.tick(FakeBridgeView(), 100.0)
    assert sink.messages[-1]["mcu_online"] is True
