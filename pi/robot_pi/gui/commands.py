"""Qt-free logic for the desktop GUI: command catalog, self-test, drive mixing, ports.

Kept separate from the widgets so it can be unit-tested without a display.
"""

from __future__ import annotations

import sys
from collections.abc import Callable, Iterator
from dataclasses import dataclass, field

from ..tank import MAX_LINE, TankError, TankTimeout

SPEED_MAX = 1000

# The controller talks over USART1 (PA9/PA10); from a desktop it is reached through a
# USB-UART adapter. VID:PID of common adapters, listed first in the port list.
KNOWN_USB_IDS: dict[tuple[int, int], str] = {
    (0x1A86, 0x7523): "USB-UART CH340",
    (0x1A86, 0x55D4): "USB-UART CH9102",
    (0x10C4, 0xEA60): "USB-UART CP210x",
    (0x0403, 0x6001): "USB-UART FT232R",
    (0x0403, 0x6015): "USB-UART FT231X",
    (0x067B, 0x2303): "USB-UART PL2303",
}


# -- command catalog --------------------------------------------------------


@dataclass(frozen=True)
class Arg:
    name: str
    lo: int
    hi: int
    default: int
    suffix: str = ""


@dataclass(frozen=True)
class CommandSpec:
    """One protocol command as listed in docs/protocol.md."""

    template: str  # e.g. "M {} {}"; one {} per arg
    title: str
    reply: str  # expected reply, for display
    args: tuple[Arg, ...] = field(default_factory=tuple)
    moves: bool = False  # may start the motors

    def format(self, *values: int) -> str:
        if len(values) != len(self.args):
            raise ValueError(f"{self.template!r} takes {len(self.args)} args")
        return self.template.format(*(int(v) for v in values))

    @property
    def syntax(self) -> str:
        return self.template.format(*(f"<{a.name}>" for a in self.args))


COMMANDS: tuple[CommandSpec, ...] = (
    CommandSpec(
        "M {} {}",
        "Швидкості гусениць (з рампою)",
        "OK",
        (
            Arg("left", -SPEED_MAX, SPEED_MAX, 0, "‰"),
            Arg("right", -SPEED_MAX, SPEED_MAX, 0, "‰"),
        ),
        moves=True,
    ),
    CommandSpec("S", "Плавна зупинка", "OK"),
    CommandSpec("X", "Аварійна зупинка", "OK"),
    CommandSpec(
        "A {} {}",
        "Рампа, ‰/с",
        "OK",
        (Arg("accel", 1, 20000, 2000), Arg("decel", 1, 20000, 4000)),
    ),
    CommandSpec(
        "D {} {}",
        "Межі duty 0..255",
        "OK",
        (Arg("min", 0, 255, 0), Arg("max", 0, 255, 228)),
    ),
    CommandSpec(
        "T {}",
        "Таймаут failsafe (0 = вимк, 50..30000)",
        "OK",
        (Arg("ms", 0, 30000, 500, " мс"),),
    ),
    CommandSpec("Q", "Статус", "ST <tgtL> <tgtR> <curL> <curR> <failsafe>"),
    CommandSpec(
        "G",
        "Усі поточні значення разом",
        "ALL <tgtL> <tgtR> <curL> <curR> <failsafe> <mV> <mA> <over> <soc> <deg> <ofs> <uptime>",
    ),
    CommandSpec("C", "Конфігурація", "CFG <accel> <decel> <min> <max> <timeout>"),
    CommandSpec("B", "Напруга батареї", "BAT <mV> <block_mV>"),
    CommandSpec(
        "B CAL {}",
        "Калібровка батареї (мультиметр)",
        "OK",
        (Arg("mV", 5000, 20000, 13300, " мВ"),),
    ),
    CommandSpec("B RST", "Скинути калібровку", "OK"),
    CommandSpec("B SCL", "Коефіцієнт калібровки", "BSCL <scale> <nominal>"),
    CommandSpec("B SOC", "Заряд батареї", "SOC <percent> <used_mAh> <cap_mAh>"),
    CommandSpec(
        "B CAP {}",
        "Ємність батареї (0 = не задано)",
        "OK",
        (Arg("mAh", 0, 200000, 0, " мА·год"),),
    ),
    CommandSpec("B FULL", "Батарея щойно повністю заряджена", "OK"),
    CommandSpec("I", "Струм батареї", "CUR <mA> <block_mA> <over>"),
    CommandSpec("I2C", "Перевірка шини I2C", "I2C 100:… 400:… <addr>.<reg>=<id>/<id> …"),
    CommandSpec("I2C 0C", "Регістри пристрою 0C (hex-адреса)", "REG <addr> <reg0> … <reg15>"),
    CommandSpec("H", "Компас: курс", "HDG <deg> <ofs> <chip>"),
    CommandSpec("H RAW", "Компас: сирі покази", "RAW <x> <y> <z> <chip> <restarts>"),
    CommandSpec(
        "H OFS {}",
        "Поправка курсу, + за годинниковою",
        "OK",
        (Arg("deg", -359, 359, 0, "°"),),
    ),
    CommandSpec("H FLIP", "Компас чипом донизу?", "FLIP <0|1>"),
    CommandSpec(
        "H FLIP {}",
        "Плата компаса: 0 чипом угору, 1 донизу",
        "OK",
        (Arg("flip", 0, 1, 0),),
    ),
    CommandSpec("W", "Зберегти A/D/T у FRAM", "OK"),
    CommandSpec("W RST", "A/D/T типові + зберегти", "OK"),
    CommandSpec("F", "Стан FRAM", "FRAM <present> <valid>"),
    CommandSpec("P", "Ping / keepalive", "PONG"),
    CommandSpec("V", "Версія прошивки", "VER tank_fw x.y.z"),
)


# -- reply parsing (lenient: newer firmware may append fields) --------------


def parse_fields(reply: str, prefix: str, count: int) -> list[int] | None:
    """Return the first `count` ints after `prefix`, or None if the reply doesn't match."""
    parts = reply.split()
    if len(parts) < count + 1 or parts[0] != prefix:
        return None
    try:
        return [int(p) for p in parts[1 : count + 1]]
    except ValueError:
        return None


# -- drive mixing -----------------------------------------------------------


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def arcade_mix(x: float, y: float, max_speed: int) -> tuple[int, int]:
    """Joystick -> track speeds.

    x: turn, -1 (left) .. 1 (right); y: throttle, -1 (back) .. 1 (forward).
    Normalised so that full diagonal does not saturate one track only.
    """
    x = clamp(x, -1.0, 1.0)
    y = clamp(y, -1.0, 1.0)
    left, right = y + x, y - x
    scale = max(1.0, abs(left), abs(right))
    m = clamp(max_speed, 0, SPEED_MAX)
    return round(left / scale * m), round(right / scale * m)


def keys_to_axes(forward: bool, back: bool, left: bool, right: bool) -> tuple[float, float]:
    """Pressed keys -> (x, y) for arcade_mix. Turning in place is a bit slower."""
    y = float(forward) - float(back)
    x = float(right) - float(left)
    if y == 0:
        x *= 0.7
    else:
        x *= 0.5  # gentle arc while driving
    return x, y


# -- serial ports -----------------------------------------------------------


@dataclass(frozen=True)
class PortInfo:
    device: str
    label: str
    known: bool


def list_ports() -> list[PortInfo]:
    """Serial ports, known controllers first.

    On macOS only /dev/cu.* is listed: /dev/tty.* blocks on open waiting for carrier detect.
    """
    from serial.tools import list_ports as lp  # lazy: tests don't need pyserial

    out: list[PortInfo] = []
    for p in lp.comports():
        if sys.platform == "darwin" and not p.device.startswith("/dev/cu."):
            continue
        if "Bluetooth-Incoming-Port" in p.device:
            continue
        kind = KNOWN_USB_IDS.get((p.vid, p.pid)) if p.vid is not None else None
        desc = kind or (p.description if p.description and p.description != "n/a" else "")
        label = f"{p.device} — {desc}" if desc else p.device
        out.append(PortInfo(p.device, label, kind is not None))
    out.sort(key=lambda p: (not p.known, p.device))
    return out


# -- self-test --------------------------------------------------------------


@dataclass(frozen=True)
class CheckResult:
    command: str
    expected: str
    reply: str
    ok: bool


Send = Callable[..., str]  # send(cmd, check_len=True) -> reply, raises TankError/TankTimeout


def _run(send: Send, cmd: str, expected: str, check, check_len: bool = True) -> CheckResult:
    try:
        reply = send(cmd, check_len=check_len)
    except TankError as e:
        reply = f"ERR {e.code}"
    except TankTimeout:
        return CheckResult(cmd, expected, "(немає відповіді)", False)
    return CheckResult(cmd, expected, reply, bool(check(reply)))


def self_test(send: Send) -> Iterator[CheckResult]:
    """Exercise every command without moving the tank or changing its settings.

    Setters (A, D, T) are sent with the values read back from C, so the
    configuration is unchanged. B CAL / B RST / B CAP / B FULL / H OFS / H FLIP / W are
    skipped: they write FRAM.
    """
    yield _run(send, "P", "PONG", lambda r: r == "PONG")
    yield _run(send, "V", "VER tank_fw x.y.z", lambda r: r.startswith("VER tank_fw "))
    yield _run(send, "Q", "ST ×5", lambda r: parse_fields(r, "ST", 5) is not None)

    yield _run(send, "G", "ALL ×12", lambda r: r.startswith("ALL ") and len(r.split()) == 13)

    cfg_res = _run(send, "C", "CFG ×5", lambda r: parse_fields(r, "CFG", 5) is not None)
    yield cfg_res
    cfg = parse_fields(cfg_res.reply, "CFG", 5)
    if cfg:
        accel, decel, dmin, dmax, timeout = cfg
        yield _run(send, f"A {accel} {decel}", "OK", lambda r: r == "OK")
        yield _run(send, f"D {dmin} {dmax}", "OK", lambda r: r == "OK")
        yield _run(send, f"T {timeout}", "OK", lambda r: r == "OK")

    yield _run(
        send,
        "B",
        "BAT ×2 або ERR NODATA",
        lambda r: parse_fields(r, "BAT", 2) is not None or r == "ERR NODATA",
    )
    yield _run(send, "B SCL", "BSCL ×2", lambda r: parse_fields(r, "BSCL", 2) is not None)
    yield _run(send, "B SOC", "SOC ×3", lambda r: parse_fields(r, "SOC", 3) is not None)
    yield _run(
        send,
        "I",
        "CUR ×3 або ERR NODATA",
        lambda r: parse_fields(r, "CUR", 3) is not None or r == "ERR NODATA",
    )
    yield _run(
        send,
        "H",
        "HDG ×3 або ERR NODATA",
        lambda r: parse_fields(r, "HDG", 3) is not None or r == "ERR NODATA",
    )
    yield _run(send, "F", "FRAM ×2", lambda r: parse_fields(r, "FRAM", 2) is not None)
    yield _run(send, "M 0 0", "OK", lambda r: r == "OK")
    yield _run(send, "S", "OK", lambda r: r == "OK")
    yield _run(send, "X", "OK", lambda r: r == "OK")

    # Error paths
    yield _run(send, "Z", "ERR CMD", lambda r: r == "ERR CMD")
    yield _run(send, "M 1", "ERR ARGS", lambda r: r == "ERR ARGS")
    yield _run(send, "P 1", "ERR ARGS", lambda r: r == "ERR ARGS")
    yield _run(send, "M 2000 0", "ERR RANGE", lambda r: r == "ERR RANGE")
    yield _run(send, "T 10", "ERR RANGE", lambda r: r == "ERR RANGE")
    yield _run(send, "P" * (MAX_LINE + 5), "ERR LEN", lambda r: r == "ERR LEN", check_len=False)
