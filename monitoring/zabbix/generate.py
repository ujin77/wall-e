#!/usr/bin/env python3
"""Generate the Zabbix 8.0+ template for the Wall-e MQTT telemetry.

    python3 monitoring/zabbix/generate.py      # rewrites wall-e_mqtt_zbx80.yaml next to it

Needs PyYAML. UUIDs are derived from names (uuid5), so regenerating gives a stable diff;
renaming an item/trigger/graph gives it a new UUID (Zabbix then treats it as a new object).
"""

from __future__ import annotations

import uuid
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
VERSION = "8.0"  # export format version; Zabbix 8.0 and newer import it
TEMPLATE = "Wall-e by MQTT"
GROUP = "Templates/Robots"
NS = uuid.UUID("5f0c4d1e-7a52-4c55-9d0e-3b8a2f6e9a10")  # fixed namespace for uuid5

T = f"/{TEMPLATE}/"  # host part of trigger function references

# -- MQTT subscriptions (Zabbix agent 2 MQTT plugin, active checks only) ------------------------


def mqtt_key(sub: str) -> str:
    # empty user/password -> the agent falls back to Plugins.MQTT.Default.User / .Password
    return (
        'mqtt.get["{$WALLE.MQTT.BROKER}","{$WALLE.MQTT.TOPIC}/' + sub + '",'
        '"{$WALLE.MQTT.USER}","{$WALLE.MQTT.PASSWORD}"]'
    )


KEY_TELEMETRY = mqtt_key("telemetry")
KEY_STATUS = mqtt_key("status")
KEY_EVENT = mqtt_key("event")

MACROS = [
    (
        "{$WALLE.MQTT.BROKER}",
        "tcp://localhost:1883",
        "Broker URL for the agent: tcp://host:1883, tls://host:8883 or ws://host:port.",
    ),
    (
        "{$WALLE.MQTT.TOPIC}",
        "wall-e",
        "Topic prefix of the bridge (--mqtt-topic / robot_mqtt_topic).",
    ),
    (
        "{$WALLE.MQTT.USER}",
        "",
        "MQTT user. Leave empty to use Plugins.MQTT.Default.User from the agent config.",
    ),
    (
        "{$WALLE.MQTT.PASSWORD}",
        "",
        "MQTT password. Leave empty to use Plugins.MQTT.Default.Password from the agent config "
        "(recommended: the key with the password is visible in the frontend and agent logs).",
    ),
    (
        "{$WALLE.TELEMETRY.NODATA}",
        "60s",
        "No telemetry message this long -> problem. The bridge sends every 1 s while moving and "
        "every 10 s at rest, so keep it well above 10 s; nodata() needs at least 30s.",
    ),
    (
        "{$WALLE.MCU.OFFLINE.PERIOD}",
        "2m",
        "Controller fields null (no answer to Q) for this long -> problem.",
    ),
    (
        "{$WALLE.BAT.LOW}",
        "12.0",
        "Low battery, V (LiFePO4 4S: ~13.0-13.3 V for most of the discharge). Same as the firmware"
        " LOW threshold.",
    ),
    ("{$WALLE.BAT.CRIT}", "11.2", "Critical battery, V. Same as the firmware CRIT threshold."),
    (
        "{$WALLE.BAT.PERIOD}",
        "2m",
        "Battery must stay below the threshold for this long (motor load makes short sags).",
    ),
    ("{$WALLE.PI.TEMP.WARN}", "75", "Pi SoC temperature warning, C (above it for 5 minutes)."),
    (
        "{$WALLE.PI.TEMP.CRIT}",
        "80",
        "Pi SoC temperature high, C (the firmware starts soft throttling at 80).",
    ),
    (
        "{$WALLE.PI.THROTTLED.MASK}",
        "14",
        "get_throttled bits that mean 'now': 0x2 freq capped, 0x4 throttled, 0x8 soft temp limit "
        "(under-voltage 0x1 has its own trigger).",
    ),
    ("{$WALLE.PI.CPU.WARN}", "90", "Pi CPU busy %, above it for 5 minutes."),
    ("{$WALLE.PI.MEM.WARN}", "90", "Pi memory used %, above it for 5 minutes."),
    ("{$WALLE.PI.DISK.WARN}", "85", "Pi root FS used %, warning."),
    ("{$WALLE.PI.DISK.CRIT}", "95", "Pi root FS used %, high."),
    ("{$WALLE.WIFI.RSSI.WARN}", "-75", "Weak Wi-Fi: RSSI below this for 5 minutes, dBm."),
]

VALUEMAPS = {
    "Wall-e: Yes/No": [("0", "No"), ("1", "Yes")],
    "Wall-e: Online": [("0", "Offline"), ("1", "Online")],
}


def uid(*parts: str) -> str:
    # Zabbix wants UUIDv4: take the stable uuid5 hash and stamp the version 4 bits on it
    return uuid.UUID(bytes=uuid.uuid5(NS, "/".join(parts)).bytes, version=4).hex


# -- items --------------------------------------------------------------------------------------

# Unchanged values are stored at least this often, so a trigger window of >= 2m always has data.
# Because repeats are dropped, avg() over a window would be skewed: "stayed above/below" triggers
# use min() / max() instead.
HEARTBEAT = "1m"


def field(
    path: str, *, bool_: bool = False, multiplier: str | None = None, keep_all: bool = False
) -> list[dict]:
    """Preprocessing of one telemetry field: JSONPath, drop null, convert, throttle."""
    steps = [
        {"type": "JSONPATH", "parameters": [f"$.{path}"], "error_handler": "DISCARD_VALUE"},
        # null = not measured this cycle (controller not polled, no Wi-Fi, ...): store nothing
        {"type": "NOT_MATCHES_REGEX", "parameters": ["^null$"], "error_handler": "DISCARD_VALUE"},
    ]
    if bool_:
        steps.append({"type": "BOOL_TO_DECIMAL", "parameters": [""]})
    if multiplier:
        steps.append({"type": "MULTIPLIER", "parameters": [multiplier]})
    if not keep_all:
        steps.append({"type": "DISCARD_UNCHANGED_HEARTBEAT", "parameters": [HEARTBEAT]})
    return steps


ITEMS: list[dict] = []
TRIGGERS: list[dict] = []  # multi-item triggers (top level of the export)


def item(name: str, key: str, **kw) -> dict:
    it = {"uuid": uid("item", key), "name": name, "key": key, **kw}
    ITEMS.append(it)
    return it


def dep(
    name: str,
    key: str,
    path: str,
    value_type: str,
    *,
    component: str,
    units: str = "",
    description: str = "",
    valuemap: str | None = None,
    history: str | None = None,
    **pp,
) -> dict:
    it = item(
        name,
        key,
        type="DEPENDENT",
        delay="0",
        history=history,
        value_type=None if value_type == "UNSIGNED" else value_type,  # export default
        units=units or None,
        description=description or None,
        valuemap={"name": valuemap} if valuemap else None,
        preprocessing=field(path, **pp),
        master_item={"key": KEY_TELEMETRY},
        tags=[{"tag": "component", "value": component}],
    )
    return it


def trig(
    owner: dict | None,
    name: str,
    expression: str,
    priority: str,
    description: str,
    *,
    opdata: str = "",
    depends: list[dict] | None = None,
    recovery: str | None = None,
    manual_close: bool = False,
    tags: list[tuple[str, str]] = (),
) -> dict:
    t = {
        "uuid": uid("trigger", name),
        "expression": expression,
        "recovery_mode": "RECOVERY_EXPRESSION" if recovery else None,
        "recovery_expression": recovery,
        "name": name,
        "opdata": opdata or None,
        "priority": priority,
        "description": description,
        "manual_close": "YES" if manual_close else None,
        "dependencies": [{"name": d["name"], "expression": d["expression"]} for d in depends]
        if depends
        else None,
        "tags": [{"tag": k, "value": v} for k, v in tags] or None,
    }
    if owner is None:
        TRIGGERS.append(t)
    else:
        owner.setdefault("triggers", []).append(t)
    return t


# masters: the agent sends a value for every MQTT message, so there is no update interval
# (delay 0, as Zabbix exports mqtt.get items)
telemetry = item(
    "Telemetry: raw JSON",
    KEY_TELEMETRY,
    type="ZABBIX_ACTIVE",
    delay="0",
    history="1h",
    value_type="TEXT",
    description="Every <topic>/telemetry message of the bridge (1 s while moving, 10 s at rest). "
    "Master item for all fields below; kept for 1 hour only.",
    tags=[{"tag": "component", "value": "telemetry"}],
)
status = item(
    "Bridge status",
    KEY_STATUS,
    type="ZABBIX_ACTIVE",
    delay="0",
    history="30d",
    value_type="CHAR",
    description="<topic>/status: online / offline (retained; offline is also the MQTT last will "
    "of the bridge, i.e. the Pi vanished from the network).",
    tags=[{"tag": "component", "value": "telemetry"}],
)
events = item(
    "Firmware events",
    KEY_EVENT,
    type="ZABBIX_ACTIVE",
    delay="0",
    history="30d",
    value_type="TEXT",
    description="<topic>/event: async lines of the firmware as is (EV BOOT tank_fw x.y.z, "
    "EV FAILSAFE, EV NOFRAM, EV NOINA).",
    tags=[{"tag": "component", "value": "mcu"}],
)

mcu_online = dep(
    "MCU online",
    "walle.mcu.online",
    "mcu_online",
    "UNSIGNED",
    component="mcu",
    valuemap="Wall-e: Online",
    bool_=True,
    description="The controller answered Q in this telemetry cycle.",
)
failsafe = dep(
    "Failsafe",
    "walle.mcu.failsafe",
    "failsafe",
    "UNSIGNED",
    component="mcu",
    valuemap="Wall-e: Yes/No",
    bool_=True,
    description="Failsafe flag of ST: motors were stopped because the host went "
    "silent. Latched until the next M, so it is normally 1 while the tank stands "
    "with nobody driving (the 10 s idle polls are slower than the failsafe timeout).",
)
client = dep(
    "Client connected",
    "walle.bridge.client",
    "client_connected",
    "UNSIGNED",
    component="telemetry",
    valuemap="Wall-e: Yes/No",
    bool_=True,
    description="A remote client (GUI, robot-tank) is connected to the TCP bridge.",
)
speeds = {}
for side in ("left", "right"):
    for kind in ("target", "current"):
        speeds[kind, side] = dep(
            f"Motor {side}: {kind} speed",
            f"walle.motor.{kind}[{side}]",
            f"{kind}_{side}",
            "FLOAT",
            component="motors",
            units="‰",
            description=f"{kind.capitalize()} speed of the {side} track, -1000..1000 (per mille).",
        )
battery = dep(
    "Battery voltage",
    "walle.battery.voltage",
    "battery_mv",
    "FLOAT",
    component="battery",
    units="V",
    multiplier="0.001",
    description="Filtered battery voltage (B). Empty when the controller has no "
    "reading (ERR NODATA).",
)
battery_block = dep(
    "Battery voltage, last block",
    "walle.battery.voltage.block",
    "battery_block_mv",
    "FLOAT",
    component="battery",
    units="V",
    multiplier="0.001",
    description="Last unfiltered measurement block (B).",
)
battery_current = dep(
    "Battery current",
    "walle.battery.current",
    "battery_ma",
    "FLOAT",
    component="battery",
    units="A",
    multiplier="0.001",
    description="Filtered battery current (I), positive = discharge. Empty without the INA226 "
    "or with firmware before 0.5.0.",
)
battery_current_block = dep(
    "Battery current, last block",
    "walle.battery.current.block",
    "battery_block_ma",
    "FLOAT",
    component="battery",
    units="A",
    multiplier="0.001",
    description="Last unfiltered current measurement (I).",
)
battery_over = dep(
    "Battery current over range",
    "walle.battery.current.over",
    "battery_over_range",
    "UNSIGNED",
    component="battery",
    valuemap="Wall-e: Yes/No",
    bool_=True,
    description="The current is at the limit of the INA226 range (8.19 A with the R010 shunt): "
    "the real current is higher.",
)
pi_temp = dep(
    "Pi: CPU temperature", "walle.pi.cpu.temp", "pi_cpu_temp", "FLOAT", component="pi", units="°C"
)
pi_cpu = dep(
    "Pi: CPU utilization", "walle.pi.cpu.util", "pi_cpu_percent", "FLOAT", component="pi", units="%"
)
pi_freq = dep(
    "Pi: CPU frequency",
    "walle.pi.cpu.freq",
    "pi_cpu_freq_mhz",
    "UNSIGNED",
    component="pi",
    units="Hz",
    multiplier="1000000",
)
pi_load = dep("Pi: Load average (1m)", "walle.pi.load1", "pi_load1", "FLOAT", component="pi")
pi_mem = dep(
    "Pi: Memory used",
    "walle.pi.mem.pused",
    "pi_mem_used_percent",
    "FLOAT",
    component="pi",
    units="%",
)
pi_disk = dep(
    "Pi: Root FS used",
    "walle.pi.disk.pused",
    "pi_disk_used_percent",
    "FLOAT",
    component="pi",
    units="%",
)
pi_throttled = dep(
    "Pi: Throttled flags",
    "walle.pi.throttled",
    "pi_throttled",
    "UNSIGNED",
    component="pi",
    description="vcgencmd get_throttled as a number: 0x1 under-voltage, 0x2 "
    "freq capped, 0x4 throttled, 0x8 soft temp limit; +0x10000.. the same since "
    "boot.",
)
pi_uv = dep(
    "Pi: Under-voltage now",
    "walle.pi.undervoltage",
    "pi_undervoltage",
    "UNSIGNED",
    component="pi",
    valuemap="Wall-e: Yes/No",
    bool_=True,
)
pi_uv_seen = dep(
    "Pi: Under-voltage since boot",
    "walle.pi.undervoltage.seen",
    "pi_undervoltage_seen",
    "UNSIGNED",
    component="pi",
    valuemap="Wall-e: Yes/No",
    bool_=True,
)
pi_rssi = dep(
    "Pi: Wi-Fi signal",
    "walle.pi.wifi.rssi",
    "pi_wifi_rssi",
    "FLOAT",
    component="network",
    units="dBm",
)
pi_uptime = dep(
    "Pi: Uptime",
    "walle.pi.uptime",
    "pi_uptime",
    "UNSIGNED",
    component="pi",
    units="uptime",
    keep_all=True,
)


def ref(it: dict) -> str:
    return T + it["key"]


# -- triggers -----------------------------------------------------------------------------------

t_offline = trig(
    status,
    "Wall-e: Bridge is offline",
    f'last({ref(status)})="offline"',
    "AVERAGE",
    "The bridge published offline on <topic>/status, or the broker sent its last will: "
    "the Pi or the bridge service is down, or the Pi lost the network.",
    tags=[("scope", "availability")],
)
t_stale = trig(
    telemetry,
    "Wall-e: No telemetry for {$WALLE.TELEMETRY.NODATA}",
    f"nodata({ref(telemetry)},{{$WALLE.TELEMETRY.NODATA}})=1",
    "AVERAGE",
    "No <topic>/telemetry message for {$WALLE.TELEMETRY.NODATA} while the bridge sends one "
    "at least every 10 s (at rest). The robot stopped sending telemetry, the broker is down, "
    "or the agent lost its MQTT subscription.",
    depends=[t_offline],
    tags=[("scope", "availability")],
)
t_mcu = trig(
    mcu_online,
    "Wall-e: Controller does not answer",
    f"max({ref(mcu_online)},{{$WALLE.MCU.OFFLINE.PERIOD}})=0",
    "HIGH",
    "Telemetry arrives, but the STM32 has not answered Q for {$WALLE.MCU.OFFLINE.PERIOD}: "
    "UART unplugged, controller dead or hung. (Short gaps are normal while a client keeps "
    "the tank moving without sending commands: polling pauses then.)",
    depends=[t_stale],
    tags=[("scope", "availability")],
)
t_bat_crit = trig(
    battery,
    "Wall-e: Battery critically low (below {$WALLE.BAT.CRIT} V)",
    f"max({ref(battery)},{{$WALLE.BAT.PERIOD}})<{{$WALLE.BAT.CRIT}}",
    "HIGH",
    "The battery stayed below {$WALLE.BAT.CRIT} V for {$WALLE.BAT.PERIOD}. LiFePO4 4S is "
    "nearly empty: stop and charge now, the BMS cutoff is close.",
    opdata="Battery: {ITEM.LASTVALUE1}",
    tags=[("scope", "capacity")],
)
trig(
    battery,
    "Wall-e: Battery low (below {$WALLE.BAT.LOW} V)",
    f"max({ref(battery)},{{$WALLE.BAT.PERIOD}})<{{$WALLE.BAT.LOW}}",
    "WARNING",
    "The battery stayed below {$WALLE.BAT.LOW} V for {$WALLE.BAT.PERIOD}: time to charge.",
    opdata="Battery: {ITEM.LASTVALUE1}",
    depends=[t_bat_crit],
    tags=[("scope", "capacity")],
)
trig(
    battery_over,
    "Wall-e: Battery current is over the measuring range",
    f"max({ref(battery_over)},2m)=1",
    "WARNING",
    "The current reached the limit of the INA226 range within the last 2 minutes (8.19 A with "
    "the R010 shunt): a stalled motor, a short, or the shunt is too large for this load.",
    tags=[("scope", "performance")],
)
t_temp_crit = trig(
    pi_temp,
    "Wall-e: Pi is overheating (over {$WALLE.PI.TEMP.CRIT} °C)",
    f"min({ref(pi_temp)},5m)>{{$WALLE.PI.TEMP.CRIT}}",
    "HIGH",
    "SoC temperature stayed above {$WALLE.PI.TEMP.CRIT} °C for 5 minutes: the Pi "
    "throttles. Check cooling / airflow in the hull.",
    opdata="Temperature: {ITEM.LASTVALUE1}",
    tags=[("scope", "performance")],
)
trig(
    pi_temp,
    "Wall-e: Pi temperature is high (over {$WALLE.PI.TEMP.WARN} °C)",
    f"min({ref(pi_temp)},5m)>{{$WALLE.PI.TEMP.WARN}}",
    "WARNING",
    "SoC temperature stayed above {$WALLE.PI.TEMP.WARN} °C for 5 minutes.",
    opdata="Temperature: {ITEM.LASTVALUE1}",
    depends=[t_temp_crit],
    tags=[("scope", "performance")],
)
trig(
    pi_uv,
    "Wall-e: Pi under-voltage",
    f"last({ref(pi_uv)})=1",
    "AVERAGE",
    "The Pi reports under-voltage right now (get_throttled bit 0): the 5 V DC-DC cannot keep "
    "up (motor load, battery low, thin wires). Expect SD card corruption and resets.",
    tags=[("scope", "availability")],
)
trig(
    pi_uv_seen,
    "Wall-e: Pi had under-voltage since boot",
    f"last({ref(pi_uv_seen)})=1",
    "INFO",
    "get_throttled bit 16: under-voltage happened at least once since the Pi booted. "
    "Stays until the next reboot; close it manually once you have seen it.",
    manual_close=True,
    tags=[("scope", "notice")],
)
trig(
    pi_throttled,
    "Wall-e: Pi CPU is throttled",
    f"bitand(last({ref(pi_throttled)}),{{$WALLE.PI.THROTTLED.MASK}})>0",
    "WARNING",
    "The firmware caps the CPU frequency right now (frequency cap, throttling or soft "
    "temperature limit), see the flags value.",
    opdata="Flags: {ITEM.LASTVALUE1}",
    tags=[("scope", "performance")],
)
trig(
    pi_cpu,
    "Wall-e: Pi CPU utilization is high",
    f"min({ref(pi_cpu)},5m)>{{$WALLE.PI.CPU.WARN}}",
    "WARNING",
    "CPU busy above {$WALLE.PI.CPU.WARN}% for 5 minutes.",
    opdata="CPU: {ITEM.LASTVALUE1}",
    tags=[("scope", "performance")],
)
trig(
    pi_mem,
    "Wall-e: Pi memory is low",
    f"min({ref(pi_mem)},5m)>{{$WALLE.PI.MEM.WARN}}",
    "WARNING",
    "Memory used above {$WALLE.PI.MEM.WARN}% for 5 minutes.",
    opdata="Used: {ITEM.LASTVALUE1}",
    tags=[("scope", "capacity")],
)
t_disk_crit = trig(
    pi_disk,
    "Wall-e: Pi disk is almost full (over {$WALLE.PI.DISK.CRIT}%)",
    f"last({ref(pi_disk)})>{{$WALLE.PI.DISK.CRIT}}",
    "AVERAGE",
    "Root FS used above {$WALLE.PI.DISK.CRIT}%.",
    opdata="Used: {ITEM.LASTVALUE1}",
    tags=[("scope", "capacity")],
)
trig(
    pi_disk,
    "Wall-e: Pi disk usage is high (over {$WALLE.PI.DISK.WARN}%)",
    f"last({ref(pi_disk)})>{{$WALLE.PI.DISK.WARN}}",
    "WARNING",
    "Root FS used above {$WALLE.PI.DISK.WARN}%.",
    opdata="Used: {ITEM.LASTVALUE1}",
    depends=[t_disk_crit],
    tags=[("scope", "capacity")],
)
trig(
    pi_rssi,
    "Wall-e: Weak Wi-Fi signal",
    f"max({ref(pi_rssi)},5m)<{{$WALLE.WIFI.RSSI.WARN}}",
    "WARNING",
    "Wi-Fi RSSI stayed for 5 minutes below {$WALLE.WIFI.RSSI.WARN} dBm: expect lag and "
    "failsafe stops while driving.",
    opdata="RSSI: {ITEM.LASTVALUE1}",
    tags=[("scope", "performance")],
)
trig(
    pi_uptime,
    "Wall-e: Pi has been restarted",
    f"last({ref(pi_uptime)})<10m",
    "INFO",
    "The Pi uptime is less than 10 minutes.",
    manual_close=True,
    tags=[("scope", "notice")],
)
trig(
    events,
    "Wall-e: Controller restarted",
    f'find({ref(events)},10m,"like","EV BOOT")=1',
    "INFO",
    "The firmware sent EV BOOT: the STM32 was reset (power dip, watchdog, reflash). "
    "Resolves by itself 10 minutes later.",
    opdata="{ITEM.LASTVALUE1}",
    tags=[("scope", "notice")],
)
trig(
    events,
    "Wall-e: FRAM not found, controller runs on defaults",
    f'find({ref(events)},10m,"like","EV NOFRAM")=1',
    "WARNING",
    "The firmware sent EV NOFRAM after boot: battery calibration and A/D/T settings are the "
    "built-in defaults. Check the FRAM on the I2C bus.",
    tags=[("scope", "notice")],
)
trig(
    events,
    "Wall-e: INA226 not found, no battery readings",
    f'find({ref(events)},10m,"like","EV NOINA")=1',
    "WARNING",
    "The firmware sent EV NOINA after boot: battery voltage and current are not measured, so the "
    "battery triggers cannot fire. Check the INA226 on the I2C bus.",
    tags=[("scope", "notice")],
)
# EV FAILSAFE comes also at rest with nobody connected (see the Failsafe item); it only
# matters while a client is connected: then the link to the driver broke while driving.
trig(
    None,
    "Wall-e: Failsafe stop while a client was connected",
    f'find({ref(events)},1m,"like","EV FAILSAFE")=1 and last({ref(client)})=1',
    "WARNING",
    "The controller stopped the motors because the host went silent while a client was "
    "connected: Wi-Fi drop, GUI hang or a too short failsafe timeout (T). Resolves 1 minute "
    "after the event.",
    tags=[("scope", "availability")],
)

# -- graphs -------------------------------------------------------------------------------------

COLORS = ["1A7C11", "F63100", "2774A4", "A54F10", "FC6EA3", "6C59DC"]
GRAPHS: list[dict] = []


def graph(name: str, lines: list[tuple[dict, str]], **kw) -> dict:
    g = {
        "uuid": uid("graph", name),
        "name": name,
        **kw,
        "graph_items": [
            {
                "sortorder": str(i) if i else None,
                "drawtype": "BOLD_LINE" if i == 0 else None,
                "color": COLORS[i],
                "yaxisside": "RIGHT" if side == "R" else None,
                "item": {"host": TEMPLATE, "key": it["key"]},
            }
            for i, (it, side) in enumerate(lines)
        ],
    }
    GRAPHS.append(g)
    return g


g_bat = graph(
    "Wall-e: Battery voltage",
    [(battery, "L"), (battery_block, "L"), (battery_current, "R")],
)
g_motors = graph(
    "Wall-e: Motor speeds",
    [
        (speeds["current", "left"], "L"),
        (speeds["current", "right"], "L"),
        (speeds["target", "left"], "L"),
        (speeds["target", "right"], "L"),
    ],
)
g_temp = graph("Wall-e: Pi temperature and CPU frequency", [(pi_temp, "L"), (pi_freq, "R")])
g_cpu = graph("Wall-e: Pi CPU", [(pi_cpu, "L"), (pi_load, "R")])
g_mem = graph(
    "Wall-e: Pi memory and disk",
    [(pi_mem, "L"), (pi_disk, "L")],
    ymin_type_1="FIXED",
    ymax_type_1="FIXED",
)
g_wifi = graph("Wall-e: Wi-Fi signal", [(pi_rssi, "L")])

# -- dashboard (grid is 72 columns wide) --------------------------------------------------------

_refs = iter(f"WALE{c}" for c in "ABCDEFGHIJKLMNOPQRSTUVWXYZ")


def f_int(name: str, value: int) -> dict:
    return {"type": "INTEGER", "name": name, "value": str(value)}


def f_str(name: str, value: str) -> dict:
    return {"type": "STRING", "name": name, "value": value}


def w_item(
    name: str,
    it: dict,
    x: int,
    y: int,
    w: int = 12,
    h: int = 3,
    thresholds: list[tuple[str, str]] = (),
    decimals: int | None = None,
) -> dict:
    fields = [{"type": "ITEM", "name": "itemid.0", "value": {"host": TEMPLATE, "key": it["key"]}}]
    if decimals is not None:
        fields.append(f_int("decimal_places", decimals))
    fields += [f_int("show.0", 2), f_int("show.1", 4), f_int("value_size", 25)]  # value, arrow
    for i, (value, color) in enumerate(thresholds):
        fields += [f_str(f"thresholds.{i}.color", color), f_str(f"thresholds.{i}.threshold", value)]
    return {
        "type": "item",
        "name": name,
        "x": str(x),
        "y": str(y),
        "width": str(w),
        "height": str(h),
        "fields": fields,
    }


def w_graph(g: dict, x: int, y: int, w: int = 36, h: int = 5) -> dict:
    """SVG graph with the lines of a template graph. Unchanged values are stored only once a
    minute, so missing data is drawn as the last known value (missingdatafunc 3)."""
    names = {it["key"]: it["name"] for it in ITEMS}
    fields = []
    for i, gi in enumerate(g["graph_items"]):
        fields += [
            f_str(f"ds.{i}.items.0", names[gi["item"]["key"]]),
            f_str(f"ds.{i}.color", gi["color"]),
            f_int(f"ds.{i}.fill", 0),
            f_int(f"ds.{i}.width", 2),
            f_int(f"ds.{i}.missingdatafunc", 3),
        ]
        if gi.get("yaxisside") == "RIGHT":
            fields.append(f_int(f"ds.{i}.axisy", 1))
    fields.append(f_str("reference", next(_refs)))
    return {
        "type": "svggraph",
        "name": g["name"].removeprefix("Wall-e: "),
        "x": str(x),
        "y": str(y),
        "width": str(w),
        "height": str(h),
        "fields": fields,
    }


RED, ORANGE, GREEN = "E65660", "FCCB1D", "3BC97D"
widgets = [
    w_item("Bridge", status, 0, 0),
    w_item("Controller", mcu_online, 12, 0, decimals=0, thresholds=[("0", RED), ("1", GREEN)]),
    w_item(
        "Battery",
        battery,
        24,
        0,
        decimals=2,
        thresholds=[("0", RED), ("11.2", ORANGE), ("12", GREEN)],
    ),
    w_item(
        "Pi temperature",
        pi_temp,
        36,
        0,
        decimals=1,
        thresholds=[("0", GREEN), ("75", ORANGE), ("80", RED)],
    ),
    w_item(
        "Wi-Fi",
        pi_rssi,
        48,
        0,
        decimals=0,
        thresholds=[("-200", RED), ("-75", ORANGE), ("-65", GREEN)],
    ),
    w_item("Pi uptime", pi_uptime, 60, 0),
    w_graph(g_bat, 0, 3),
    w_graph(g_motors, 36, 3),
    w_graph(g_temp, 0, 8),
    w_graph(g_cpu, 36, 8),
    w_graph(g_mem, 0, 13),
    w_graph(g_wifi, 36, 13),
    {
        "type": "itemhistory",
        "name": "Firmware events",
        "x": "0",
        "y": "18",
        "width": "72",
        "height": "5",
        "fields": [
            {
                "type": "ITEM",
                "name": "columns.0.itemid",
                "value": {"host": TEMPLATE, "key": events["key"]},
            },
            f_str("columns.0.name", "Event"),
            f_str("reference", next(_refs)),
            f_int("show_timestamp", 1),
        ],
    },
]
DASHBOARD = {
    "uuid": uid("dashboard", "Wall-e"),
    "name": "Wall-e",
    "pages": [{"name": "Overview", "widgets": widgets}],
}

# -- export -------------------------------------------------------------------------------------


def clean(x):
    """Drop None / empty values recursively; every scalar becomes a string (Zabbix format)."""
    if isinstance(x, dict):
        out = {k: clean(v) for k, v in x.items() if v is not None}
        return {k: v for k, v in out.items() if v not in ("", [], {}) or k == "parameters"}
    if isinstance(x, list):
        return [clean(v) for v in x]
    return x if isinstance(x, str) else str(x)


def export(version: str) -> dict:
    template = {
        "uuid": uid("template", TEMPLATE),
        "template": TEMPLATE,
        "name": TEMPLATE,
        "description": (
            "Wall-e tracked robot: telemetry of robot-tank-bridge (pi/robot_pi/telemetry.py) "
            "over MQTT.\n\n"
            f"Requires Zabbix agent 2 {version} or newer with the MQTT plugin, configured for "
            "active checks (all items are Zabbix agent (active)). Set {$WALLE.MQTT.BROKER} and "
            "{$WALLE.MQTT.TOPIC}. See monitoring/zabbix/README.md in the wall-e repository.\n\n"
            "Generated by monitoring/zabbix/generate.py: edit that, not this file."
        ),
        "vendor": {"name": "wall-e", "version": f"{version}-1"},
        "groups": [{"name": GROUP}],
        "items": ITEMS,
        "tags": [{"tag": "class", "value": "robot"}, {"tag": "target", "value": "wall-e"}],
        "macros": [{"macro": m, "value": v, "description": d} for m, v, d in MACROS],
        "dashboards": [DASHBOARD],
        "valuemaps": [
            {
                "uuid": uid("valuemap", n),
                "name": n,
                "mappings": [{"value": v, "newvalue": t} for v, t in maps],
            }
            for n, maps in VALUEMAPS.items()
        ],
    }
    return clean(
        {
            "zabbix_export": {
                "version": version,
                "template_groups": [{"uuid": uid("group", GROUP), "name": GROUP}],
                "templates": [template],
                "triggers": TRIGGERS,
                "graphs": GRAPHS,
            }
        }
    )


class _Dumper(yaml.SafeDumper):
    pass


_SPECIAL = set("{}[]:#,'\"<>|&*!%@`?")


def _str(dumper: yaml.SafeDumper, s: str):
    # quote anything with YAML indicators, as Zabbix exports do (its importer is Symfony YAML)
    style = "|" if "\n" in s else "'" if _SPECIAL & set(s) or s[:1] in ("-", " ") else None
    return dumper.represent_scalar("tag:yaml.org,2002:str", s, style=style)


_Dumper.add_representer(str, _str)


def main() -> None:
    path = HERE / f"wall-e_mqtt_zbx{VERSION.replace('.', '')}.yaml"
    text = yaml.dump(
        export(VERSION),
        Dumper=_Dumper,
        sort_keys=False,
        allow_unicode=True,
        width=120,
        indent=2,
    )
    path.write_text(text, encoding="utf-8")
    print(
        f"{path.name}: {len(ITEMS)} items, "
        f"{sum(len(i.get('triggers', [])) for i in ITEMS) + len(TRIGGERS)} triggers, "
        f"{len(GRAPHS)} graphs"
    )


if __name__ == "__main__":
    main()
