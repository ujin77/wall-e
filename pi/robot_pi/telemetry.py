"""Telemetry for robot-tank-bridge: poll Q, B and I once a second and publish them over MQTT.

The bridge owns the UART, so the poller does not talk to it directly: it asks the bridge to
inject a command line (Bridge.inject) and gets the reply in a callback. See bridge.py for how
replies are routed back to the right owner while a remote client is connected.

Topics (prefix = --mqtt-topic, default "wall-e"):
  <prefix>/telemetry  JSON, once per interval: controller (Telemetry._publish) + pi_* (pistats.py)
  <prefix>/telemetry/<field>  the same fields one per topic: 13200, true / false, null
  <prefix>/event      raw async lines from the firmware: "EV BOOT tank_fw 0.4.0", "EV FAILSAFE", ...
  <prefix>/status     "online" / "offline", retained; "offline" is also the last will
"""

from __future__ import annotations

import json
import logging
import socket
import time
from collections.abc import Callable
from typing import Protocol

log = logging.getLogger("robot_pi.telemetry")

DEFAULT_INTERVAL = 1.0
DEFAULT_IDLE_AFTER = 10.0  # tank at rest this long -> slow telemetry down
DEFAULT_IDLE_FACTOR = 10  # ... to interval * this (1 = never slow down)
DEFAULT_MQTT_PORT = 1883
DEFAULT_MQTT_TLS_PORT = 8883
DEFAULT_TOPIC = "wall-e"

# A connected client that sent a command this recently is alive; polling it only moves the
# firmware failsafe deadline by at most this much (every valid command resets the failsafe timer).
CLIENT_ACTIVE = 0.5

ReplyCallback = Callable[[str | None], None]  # None = no reply within the timeout


class Sink(Protocol):
    """Where telemetry goes (MqttSink; a list in the tests)."""

    def telemetry(self, data: dict) -> None: ...
    def event(self, line: str) -> None: ...


class BridgeView(Protocol):
    """What the poller needs from the bridge."""

    @property
    def client_connected(self) -> bool: ...
    @property
    def client_last_line(self) -> float: ...
    @property
    def client_last_move(self) -> float: ...
    @property
    def serial_open(self) -> bool: ...
    def inject(self, cmd: str, on_reply: ReplyCallback) -> bool: ...


def _ints(reply: str | None, prefix: str, count: int) -> list[int] | None:
    if not reply:
        return None
    parts = reply.split()
    if len(parts) != count + 1 or parts[0] != prefix:
        return None
    try:
        return [int(p) for p in parts[1:]]
    except ValueError:
        return None


class Telemetry:
    """One poll cycle per interval: Q, then B, then I, then one telemetry message.

    Failsafe: Q, B and I reset the firmware's host-silence timer like any valid command. So while a
    remote client is connected the poller only runs when that cannot keep a runaway tank going:
    * the client sent a command within CLIENT_ACTIVE (it is alive; the deadline moves <= 0.5 s), or
    * the last status showed the tank at rest and the client has sent nothing since.
    A client that goes silent while the tank moves gets no polls, so the failsafe fires as before;
    telemetry pauses until the tank is seen at rest again or the client is gone.

    Idle: once every status for idle_after seconds showed the tank at rest (all speeds 0), the
    interval grows idle_factor times. The first move seen in a status, or an M line from the
    client, brings back the normal interval at once (the M case polls right away).
    """

    def __init__(
        self,
        sink: Sink,
        interval: float = DEFAULT_INTERVAL,
        idle_after: float = DEFAULT_IDLE_AFTER,
        idle_factor: float = DEFAULT_IDLE_FACTOR,
        host_stats: Callable[[], dict] | None = None,
    ):
        self.sink = sink
        self.host_stats = host_stats  # extra fields per message (PiStats.read)
        self.interval = interval
        self.idle_after = idle_after
        self.idle_factor = max(1.0, idle_factor)
        self._moving_at: float | None = None  # last poll that saw the tank moving (or start)
        self._idle = False
        self._next = 0.0
        self._busy = False
        self._sent_at = 0.0
        self._status: list[int] | None = None
        self._battery: list[int] | None = None
        self._rest_at: float | None = None  # when the last at-rest status was requested
        self._skipped = False

    def current_interval(self, now: float) -> float:
        if self._moving_at is None:
            self._moving_at = now  # start in the fast mode
        idle = now - self._moving_at >= self.idle_after and self.idle_factor > 1
        if idle != self._idle:
            self._idle = idle
            log.info(
                "tank idle: telemetry every %g s" if idle else "tank moving: telemetry every %g s",
                self.interval * self.idle_factor if idle else self.interval,
            )
        return self.interval * self.idle_factor if idle else self.interval

    def tick(self, bridge: BridgeView, now: float) -> None:
        if self._busy:
            return
        # a client started driving while we were idle: poll now instead of waiting out the long
        # interval (only when idle: while driving, M comes every 150 ms and the grid holds)
        woken = self._idle and bridge.client_last_move > self._sent_at
        if woken:
            self._moving_at = now
        if now < self._next and not woken:
            return
        step = self.current_interval(now)
        # keep the grid (no drift), but after a stall or a wake-up restart it instead of catching up
        on_grid = not woken and now - self._next < step
        self._next = (self._next if on_grid else now) + step
        self._bridge = bridge
        if not bridge.serial_open:
            self._publish(None, None)  # Pi stats still go out, controller fields are null
            return
        if not self._may_poll(bridge, now):
            if not self._skipped:
                log.info("client silent while the tank may move: controller polls paused")
                self._skipped = True
            self._publish(None, None)
            return
        if self._skipped:
            log.info("controller polls resumed")
            self._skipped = False
        self._sent_at = now
        self._busy = True  # before inject(): the reply callback may run inside it
        if not bridge.inject("Q", self._on_status):
            self._publish(None, None)

    def _may_poll(self, bridge: BridgeView, now: float) -> bool:
        if not bridge.client_connected:
            return True
        last = bridge.client_last_line
        if now - last < CLIENT_ACTIVE:
            return True
        return self._rest_at is not None and self._rest_at > last

    def _on_status(self, reply: str | None) -> None:
        st = _ints(reply, "ST", 5)
        if st is None:
            log.warning("no valid status from the controller: %r", reply)
            self._publish(None, None)
            return
        self._status = st
        at_rest = st[:4] == [0, 0, 0, 0]
        self._rest_at = self._sent_at if at_rest else None
        if not at_rest:
            self._moving_at = self._sent_at
        if not self._bridge.inject("B", self._on_battery):
            self._publish(st, None)

    def _on_battery(self, reply: str | None) -> None:
        # ERR NODATA (no INA226 / no sample yet) or a timeout -> battery fields are null
        self._battery = _ints(reply, "BAT", 2)
        if not self._bridge.inject("I", self._on_current):
            self._publish(self._status, self._battery)

    def _on_current(self, reply: str | None) -> None:
        # also null with firmware before 0.5.0: it answers ERR CMD
        self._publish(self._status, self._battery, _ints(reply, "CUR", 3))

    def _publish(
        self, st: list[int] | None, bat: list[int] | None, cur: list[int] | None = None
    ) -> None:
        """One message: controller fields (null when it was not polled) + Pi stats."""
        self._busy = False
        data = {
            "ts": round(time.time(), 3),
            "mcu_online": st is not None,
            "target_left": st[0] if st else None,
            "target_right": st[1] if st else None,
            "current_left": st[2] if st else None,
            "current_right": st[3] if st else None,
            "failsafe": bool(st[4]) if st else None,
            "battery_mv": bat[0] if bat else None,
            "battery_block_mv": bat[1] if bat else None,
            "battery_ma": cur[0] if cur else None,
            "battery_block_ma": cur[1] if cur else None,
            "battery_over_range": bool(cur[2]) if cur else None,
            "client_connected": self._bridge.client_connected,
        }
        if self.host_stats is not None:
            try:
                data.update(self.host_stats())
            except Exception as e:  # never let a stats bug stop the controller telemetry
                log.warning("Pi stats failed: %s", e)
        try:
            self.sink.telemetry(data)
        except Exception as e:  # a broken sink must never stop the bridge
            log.warning("telemetry publish failed: %s", e)

    def event(self, line: str) -> None:
        try:
            self.sink.event(line)
        except Exception as e:
            log.warning("event publish failed: %s", e)


class MqttSink:
    """paho-mqtt publisher with its own network thread and automatic reconnects.

    While the broker is unreachable messages are dropped (QoS 0 default): stale telemetry
    is useless, and the bridge must never block on the network.
    """

    def __init__(
        self,
        host: str,
        port: int | None = None,
        *,
        username: str | None = None,
        password: str | None = None,
        topic: str = DEFAULT_TOPIC,
        client_id: str | None = None,
        tls: bool = False,
        ca_certs: str | None = None,
        qos: int = 0,
        retain: bool = False,
        keepalive: int = 30,
    ):
        try:
            import paho.mqtt.client as mqtt
        except ImportError as e:  # optional dependency
            raise RuntimeError("MQTT needs paho-mqtt: pip install 'robot-pi[mqtt]'") from e

        self.host = host
        self.port = port or (DEFAULT_MQTT_TLS_PORT if tls else DEFAULT_MQTT_PORT)
        self.topic = topic.rstrip("/")
        self.qos = qos
        self.retain = retain
        self.keepalive = keepalive
        self._status_topic = f"{self.topic}/status"
        self._c = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id or f"wall-e-bridge-{socket.gethostname()}",
        )
        if username:
            self._c.username_pw_set(username, password)
        if tls or ca_certs:
            self._c.tls_set(ca_certs=ca_certs)
        self._c.will_set(self._status_topic, "offline", qos=1, retain=True)
        self._c.reconnect_delay_set(min_delay=1, max_delay=30)
        self._c.on_connect = self._on_connect
        self._c.on_disconnect = self._on_disconnect
        self.connected = False
        self._closing = False

    def start(self) -> None:
        log.info("MQTT broker %s:%d, topic %s/#", self.host, self.port, self.topic)
        self._c.connect_async(self.host, self.port, self.keepalive)
        self._c.loop_start()

    def close(self) -> None:
        self._closing = True
        if self.connected:
            info = self._c.publish(self._status_topic, "offline", qos=1, retain=True)
            try:
                info.wait_for_publish(timeout=2)
            except (RuntimeError, ValueError):
                pass
        self._c.disconnect()
        self._c.loop_stop()

    def _on_connect(self, client, userdata, flags, reason_code, properties) -> None:
        if reason_code.is_failure:
            log.error("MQTT connect refused: %s", reason_code)
            return
        self.connected = True
        log.info("MQTT connected to %s:%d", self.host, self.port)
        client.publish(self._status_topic, "online", qos=1, retain=True)

    def _on_disconnect(self, client, userdata, flags, reason_code, properties) -> None:
        if self.connected and not self._closing:
            log.warning("MQTT disconnected: %s (will reconnect)", reason_code)
        self.connected = False

    def telemetry(self, data: dict) -> None:
        if not self.connected:  # paho would queue it until the reconnect: stale by then
            return
        base = f"{self.topic}/telemetry"
        payload = json.dumps(data, separators=(",", ":"))
        self._c.publish(base, payload, qos=self.qos, retain=self.retain)
        # each field on its own topic too, for consumers that want one value per topic;
        # values in JSON form: 13200, true / false, null (no battery reading)
        for key, value in data.items():
            self._c.publish(f"{base}/{key}", json.dumps(value), qos=self.qos, retain=self.retain)

    def event(self, line: str) -> None:
        if not self.connected:
            return
        self._c.publish(f"{self.topic}/event", line, qos=self.qos)
