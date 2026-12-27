"""In-process tank_fw simulator: lets you try the GUI (and run tests) without hardware.

Follows docs/protocol.md closely enough for the protocol tester: replies,
error codes, ramps and the failsafe timer. Not a model of the motors.
"""

from __future__ import annotations

import queue
import threading
import time

SIM_PORT = "sim://tank"
SIM_VERSION = "0.0.0-sim"
LINE_MAX = 40  # firmware buffer incl. terminator


class SimulatedTank:
    """Transport-compatible fake controller (write/readline/close)."""

    def __init__(self, read_timeout: float = 0.05, battery_mv: int | None = 13250):
        self.read_timeout = read_timeout
        self.battery_mv = battery_mv
        self._rx: queue.Queue[bytes] = queue.Queue()
        self._buf = b""
        self._lock = threading.Lock()
        self.accel, self.decel, self.dmin, self.dmax, self.timeout = 2000, 4000, 0, 228, 500
        self.target = [0, 0]
        self.current = [0.0, 0.0]
        self.failsafe = False
        self.scale = self.nominal = 12500
        self.fram: dict[str, int] | None = None  # saved record; None = blank chip
        self.fram_present = True
        self.capacity = 0
        self.full = False  # B FULL was sent
        self.heading = 45
        self.heading_offset = 0
        self.heading_flip = 0
        self._last_cmd = self._last_tick = self._started = time.monotonic()
        self._emit(f"EV BOOT tank_fw {SIM_VERSION}")

    # -- transport --------------------------------------------------------

    def write(self, data: bytes) -> int:
        with self._lock:
            self._buf += data
            while b"\n" in self._buf:
                raw, self._buf = self._buf.split(b"\n", 1)
                line = raw.replace(b"\r", b"")
                if len(line) >= LINE_MAX:
                    self._emit("ERR LEN")
                    continue
                self._handle(line.decode("ascii", errors="replace"))
        return len(data)

    def readline(self) -> bytes:
        self._tick()
        try:
            return self._rx.get(timeout=self.read_timeout)
        except queue.Empty:
            self._tick()
            return b""

    def close(self) -> None:
        pass

    # -- model ------------------------------------------------------------

    def _emit(self, line: str) -> None:
        self._rx.put((line + "\r\n").encode())

    def _tick(self) -> None:
        now = time.monotonic()
        dt, self._last_tick = now - self._last_tick, now
        if self.timeout and not self.failsafe and now - self._last_cmd > self.timeout / 1000:
            self.failsafe = True
            self.target = [0, 0]
            self._emit("EV FAILSAFE")
        for i in range(2):
            cur, tgt = self.current[i], self.target[i]
            away = abs(tgt) > abs(cur) and (tgt >= 0) == (cur >= 0)
            step = (self.accel if away else self.decel) * dt
            if abs(tgt - cur) <= step:
                self.current[i] = float(tgt)
            else:
                self.current[i] = cur + step if tgt > cur else cur - step

    def _handle(self, line: str) -> None:
        parts = line.split()
        if not parts:
            return
        cmd, args = parts[0].upper(), parts[1:]

        def ints(n: int) -> list[int] | None:
            if len(args) != n:
                return None
            try:
                return [int(a) for a in args]
            except ValueError:
                return None

        def ok() -> None:
            self._last_cmd = time.monotonic()
            self._emit("OK")

        if cmd == "M":
            v = ints(2)
            if v is None:
                return self._emit("ERR ARGS")
            if any(abs(x) > 1000 for x in v):
                return self._emit("ERR RANGE")
            self.target, self.failsafe = v, False
            return ok()
        if cmd in ("S", "X", "Q", "G", "C", "P", "V") and args:
            return self._emit("ERR ARGS")
        self._last_cmd = time.monotonic()
        if cmd == "S":
            self.target = [0, 0]
            return ok()
        if cmd == "X":
            self.target, self.current = [0, 0], [0.0, 0.0]
            return ok()
        if cmd == "A":
            v = ints(2)
            if v is None:
                return self._emit("ERR ARGS")
            if not all(1 <= x <= 20000 for x in v):
                return self._emit("ERR RANGE")
            self.accel, self.decel = v
            return ok()
        if cmd == "D":
            v = ints(2)
            if v is None:
                return self._emit("ERR ARGS")
            if v[0] < 0 or v[1] > 255 or v[0] >= v[1]:
                return self._emit("ERR RANGE")
            self.dmin, self.dmax = v
            return ok()
        if cmd == "T":
            v = ints(1)
            if v is None:
                return self._emit("ERR ARGS")
            if v[0] != 0 and not 50 <= v[0] <= 30000:
                return self._emit("ERR RANGE")
            self.timeout = v[0]
            return ok()
        if cmd == "Q":
            c = [int(x) for x in self.current]
            return self._emit(
                f"ST {self.target[0]} {self.target[1]} {c[0]} {c[1]} {int(self.failsafe)}"
            )
        if cmd == "G":
            c = [int(x) for x in self.current]
            bat = "- - -"
            if self.battery_mv is not None:
                bat = f"{self.battery_mv} {350 + sum(abs(x) for x in c)} 0"
            soc = "100" if self.capacity and self.full and self.battery_mv is not None else "-"
            return self._emit(
                f"ALL {self.target[0]} {self.target[1]} {c[0]} {c[1]} {int(self.failsafe)} "
                f"{bat} {soc} {(self.heading + self.heading_offset) % 360} {self.heading_offset} "
                f"{int(time.monotonic() - self._started)}"
            )
        if cmd == "C":
            return self._emit(
                f"CFG {self.accel} {self.decel} {self.dmin} {self.dmax} {self.timeout}"
            )
        if cmd == "P":
            return self._emit("PONG")
        if cmd == "V":
            return self._emit(f"VER tank_fw {SIM_VERSION}")
        if cmd == "B":
            return self._battery(args)
        if cmd == "I2C":
            if any(self.target) or any(self.current):
                return self._emit("ERR BUSY")
            if args:
                return self._emit(f"REG {args[0].upper()}" + " -" * 16)
            return self._emit(
                "I2C 100:1E,3C,40,50 400:1E,3C,40,50 40.FE=5449/5449 40.FF=2260/2260"
                " 1E.0A=483433/483433 0D.0D=-/- 2C.00=-/-"
            )
        if cmd == "I":
            if args:
                return self._emit("ERR ARGS")
            if self.battery_mv is None:
                return self._emit("ERR NODATA")
            ma = 350 + int(sum(abs(c) for c in self.current))  # idle + ~1 A per track at 100 %
            return self._emit(f"CUR {ma} {ma + 12} 0")
        if cmd == "H":
            return self._compass(args)
        if cmd == "F":
            if args:
                return self._emit("ERR ARGS")
            return self._emit(f"FRAM {int(self.fram_present)} {int(self.fram is not None)}")
        if cmd == "W":
            return self._save(args)
        self._emit("ERR CMD")

    def _store(self) -> None:
        if not self.fram_present:
            return self._emit("ERR FRAM")
        self.fram = {
            "scale": self.scale,
            "accel": self.accel,
            "decel": self.decel,
            "dmin": self.dmin,
            "dmax": self.dmax,
            "timeout": self.timeout,
        }
        self._emit("OK")

    def _save(self, args: list[str]) -> None:
        if args == ["RST"] or args == ["rst"]:
            self.accel, self.decel, self.dmin, self.dmax, self.timeout = 2000, 4000, 0, 228, 500
        elif args:
            return self._emit("ERR ARGS")
        self._store()

    def _compass(self, args: list[str]) -> None:
        if not args:
            return self._emit(
                f"HDG {(self.heading + self.heading_offset) % 360} {self.heading_offset} 1"
            )
        if args == ["RAW"]:
            return self._emit("RAW 130 -45 -290 1 0")
        if args == ["FLIP"]:
            return self._emit(f"FLIP {self.heading_flip}")
        if args[0] == "FLIP" and len(args) == 2 and args[1].isdigit():
            if int(args[1]) > 1:
                return self._emit("ERR RANGE")
            self.heading_flip = int(args[1])
            return self._emit("OK")
        if args[0] == "OFS" and len(args) == 2 and args[1].lstrip("-").isdigit():
            deg = int(args[1])
            if not -359 <= deg <= 359:
                return self._emit("ERR RANGE")
            self.heading_offset = deg
            return self._emit("OK")
        self._emit("ERR ARGS")

    def _battery(self, args: list[str]) -> None:
        sub = args[0].upper() if args else ""
        if not args:
            if self.battery_mv is None:
                return self._emit("ERR NODATA")
            return self._emit(f"BAT {self.battery_mv} {self.battery_mv + 7}")
        if sub == "CAL":
            if len(args) != 2 or not args[1].lstrip("-").isdigit():
                return self._emit("ERR ARGS")
            mv = int(args[1])
            if not 5000 <= mv <= 20000:
                return self._emit("ERR RANGE")
            if self.battery_mv is None:
                return self._emit("ERR NODATA")
            scale = self.scale * mv // self.battery_mv
            if not self.nominal * 95 <= scale * 100 <= self.nominal * 105:
                return self._emit("ERR RANGE")
            self.scale = scale
            self.battery_mv = mv
            return self._store()
        if sub == "SOC" and len(args) == 1:
            pct = 100 if self.capacity and self.full else -1
            return self._emit(f"SOC {pct} 0 {self.capacity}")
        if sub == "FULL" and len(args) == 1:
            self.full = True
            return self._emit("OK" if self.fram_present else "ERR FRAM")
        if sub == "CAP":
            if len(args) != 2 or not args[1].lstrip("-").isdigit():
                return self._emit("ERR ARGS")
            mah = int(args[1])
            if mah != 0 and not 100 <= mah <= 200000:
                return self._emit("ERR RANGE")
            self.capacity = mah
            return self._emit("OK" if self.fram_present else "ERR FRAM")
        if sub in ("RST", "SCL") and len(args) == 1:
            if sub == "RST":
                self.scale = self.nominal
                return self._store()
            return self._emit(f"BSCL {self.scale} {self.nominal}")
        self._emit("ERR ARGS")
