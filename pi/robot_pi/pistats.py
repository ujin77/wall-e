"""Raspberry Pi health for the bridge telemetry: temperature, CPU, memory, disk, throttling, Wi-Fi.

Everything is read from /proc and /sys (cheap enough for every telemetry cycle); only the
throttling flags may need `vcgencmd` on kernels without the sysfs file. A value that cannot be
read (another board, a desktop Linux, macOS) is None, so the same keys are always present.
"""

from __future__ import annotations

import logging
import os
import shutil
import subprocess
from pathlib import Path

log = logging.getLogger("robot_pi.pistats")

# get_throttled bits (Raspberry Pi firmware)
THROTTLED_NOW_MASK = 0x0F  # under-voltage, freq capped, throttled, soft temp limit: right now
UNDERVOLTAGE_NOW = 0x1
UNDERVOLTAGE_SEEN = 0x10000


def _read(path: Path) -> str | None:
    try:
        return path.read_text().strip()
    except OSError:
        return None


class PiStats:
    """Call read() once per telemetry cycle; CPU usage is measured between two calls."""

    def __init__(self, root: str = "/", wifi_iface: str = "wlan0", disk_path: str = "/"):
        self.root = Path(root)
        self.wifi_iface = wifi_iface
        self.disk_path = disk_path
        self._cpu_prev: tuple[int, int] | None = None
        self._vcgencmd: str | None | bool = None  # None = not looked up yet, False = absent

    def _p(self, rel: str) -> Path:
        return self.root / rel

    def read(self) -> dict:
        throttled = self.throttled()
        return {
            "pi_cpu_temp": self.cpu_temp(),
            "pi_cpu_percent": self.cpu_percent(),
            "pi_cpu_freq_mhz": self.cpu_freq_mhz(),
            "pi_load1": self.load1(),
            "pi_mem_used_percent": self.mem_used_percent(),
            "pi_disk_used_percent": self.disk_used_percent(),
            "pi_throttled": throttled,
            "pi_undervoltage": None if throttled is None else bool(throttled & UNDERVOLTAGE_NOW),
            "pi_undervoltage_seen": (
                None if throttled is None else bool(throttled & UNDERVOLTAGE_SEEN)
            ),
            "pi_wifi_rssi": self.wifi_rssi(),
            "pi_uptime": self.uptime(),
        }

    # -- single metrics --------------------------------------------------------

    def cpu_temp(self) -> float | None:
        """SoC temperature, degrees C."""
        raw = _read(self._p("sys/class/thermal/thermal_zone0/temp"))
        try:
            return round(int(raw) / 1000, 1) if raw else None
        except ValueError:
            return None

    def cpu_freq_mhz(self) -> int | None:
        raw = _read(self._p("sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq"))
        try:
            return int(raw) // 1000 if raw else None
        except ValueError:
            return None

    def cpu_percent(self) -> float | None:
        """All-core CPU busy % since the previous call (None on the first one)."""
        raw = _read(self._p("proc/stat"))
        if not raw or not raw.startswith("cpu "):
            return None
        try:
            fields = [int(x) for x in raw.splitlines()[0].split()[1:]]
        except ValueError:
            return None
        idle = fields[3] + (fields[4] if len(fields) > 4 else 0)  # idle + iowait
        total = sum(fields[:8])  # guest time is already counted in user
        prev, self._cpu_prev = self._cpu_prev, (idle, total)
        if prev is None or total <= prev[1]:
            return None
        busy = 1 - (idle - prev[0]) / (total - prev[1])
        return round(max(0.0, min(1.0, busy)) * 100, 1)

    def load1(self) -> float | None:
        raw = _read(self._p("proc/loadavg"))
        try:
            return float(raw.split()[0]) if raw else None
        except (ValueError, IndexError):
            return None

    def mem_used_percent(self) -> float | None:
        raw = _read(self._p("proc/meminfo"))
        if not raw:
            return None
        info: dict[str, int] = {}
        for line in raw.splitlines():
            key, _, rest = line.partition(":")
            parts = rest.split()
            if parts and parts[0].isdigit():
                info[key] = int(parts[0])
        total, avail = info.get("MemTotal"), info.get("MemAvailable")
        if not total or avail is None:
            return None
        return round((1 - avail / total) * 100, 1)

    def disk_used_percent(self) -> float | None:
        try:
            st = os.statvfs(self.disk_path)
        except (OSError, AttributeError):
            return None
        used = (st.f_blocks - st.f_bfree) * st.f_frsize
        usable = used + st.f_bavail * st.f_frsize  # what `df` shows (without root reserve)
        return round(used / usable * 100, 1) if usable else None

    def uptime(self) -> int | None:
        """Seconds since the Pi booted."""
        raw = _read(self._p("proc/uptime"))
        try:
            return int(float(raw.split()[0])) if raw else None
        except (ValueError, IndexError):
            return None

    def wifi_rssi(self) -> int | None:
        """Signal level of wifi_iface, dBm (None without Wi-Fi or when not associated)."""
        raw = _read(self._p("proc/net/wireless"))
        if not raw:
            return None
        for line in raw.splitlines():
            name, _, rest = line.partition(":")
            if name.strip() != self.wifi_iface:
                continue
            parts = rest.split()  # status link level noise ...
            try:
                level = int(float(parts[2].rstrip(".")))
            except (ValueError, IndexError):
                return None
            return level if level < 0 else None  # 0 / positive = not associated or no dBm
        return None

    def throttled(self) -> int | None:
        """Firmware get_throttled flags (0 = all fine). See THROTTLED_* / UNDERVOLTAGE_*."""
        raw = _read(self._p("sys/devices/platform/soc/soc:firmware/get_throttled"))
        if raw:
            try:
                return int(raw, 16)
            except ValueError:
                pass
        if self._vcgencmd is None:
            self._vcgencmd = shutil.which("vcgencmd") or False
        if not self._vcgencmd:
            return None
        try:
            out = subprocess.run(
                [self._vcgencmd, "get_throttled"],
                capture_output=True,
                text=True,
                timeout=1,
                check=True,
            ).stdout
            return int(out.strip().split("=", 1)[1], 16)  # throttled=0x50000
        except (OSError, subprocess.SubprocessError, ValueError, IndexError) as e:
            log.debug("vcgencmd get_throttled: %s", e)
            self._vcgencmd = False  # don't spawn a failing process every second
            return None
