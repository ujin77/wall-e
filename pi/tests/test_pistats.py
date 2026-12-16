"""Pi health stats from a fake /proc and /sys tree."""

import pytest

from robot_pi.pistats import PiStats


def _tree(root, files: dict[str, str]) -> None:
    for rel, text in files.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)


@pytest.fixture
def pi_root(tmp_path):
    _tree(
        tmp_path,
        {
            "sys/class/thermal/thermal_zone0/temp": "48312\n",
            "sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq": "1500000\n",
            "sys/devices/platform/soc/soc:firmware/get_throttled": "50005\n",
            "proc/stat": "cpu  100 0 100 800 0 0 0 0 0 0\ncpu0 1 2 3 4\n",
            "proc/loadavg": "0.42 0.30 0.25 1/123 4567\n",
            "proc/meminfo": "MemTotal:  1000000 kB\nMemFree: 100 kB\nMemAvailable: 750000 kB\n",
            "proc/uptime": "12345.67 40000.00\n",
            "proc/net/wireless": (
                "Inter-| sta-|   Quality        |   Discarded packets\n"
                " face | tus | link level noise |  nwid  crypt   frag\n"
                " wlan0: 0000   52.  -58.  -256        0      0      0\n"
            ),
        },
    )
    return tmp_path


def test_reads_everything(pi_root):
    stats = PiStats(root=str(pi_root), disk_path=str(pi_root))
    first = stats.read()
    assert first["pi_cpu_temp"] == 48.3
    assert first["pi_cpu_freq_mhz"] == 1500
    assert first["pi_cpu_percent"] is None  # needs two samples
    assert first["pi_load1"] == 0.42
    assert first["pi_mem_used_percent"] == 25.0
    assert 0 <= first["pi_disk_used_percent"] <= 100
    assert first["pi_throttled"] == 0x50005
    assert first["pi_undervoltage"] is True and first["pi_undervoltage_seen"] is True
    assert first["pi_wifi_rssi"] == -58
    assert first["pi_uptime"] == 12345

    (pi_root / "proc/stat").write_text("cpu  250 0 150 1000 0 0 0 0 0 0\n")
    # +200 busy, +200 idle since the first sample
    assert stats.read()["pi_cpu_percent"] == 50.0


def test_missing_files_give_none(tmp_path, monkeypatch):
    monkeypatch.setattr("shutil.which", lambda name: None)  # no vcgencmd here
    data = PiStats(root=str(tmp_path), disk_path=str(tmp_path / "nope")).read()
    assert set(data) >= {"pi_cpu_temp", "pi_wifi_rssi", "pi_throttled", "pi_uptime"}
    assert all(v is None for v in data.values()), data


def test_wifi_other_interface_or_not_associated(pi_root):
    assert PiStats(root=str(pi_root), wifi_iface="wlan1").wifi_rssi() is None
    (pi_root / "proc/net/wireless").write_text("x\ny\n wlan0: 0000    0.    0.    0\n")
    assert PiStats(root=str(pi_root)).wifi_rssi() is None


def test_vcgencmd_fallback(tmp_path, monkeypatch):
    calls = []

    class Done:
        stdout = "throttled=0x0\n"

    def fake_run(cmd, **kw):
        calls.append(cmd)
        return Done()

    monkeypatch.setattr("shutil.which", lambda name: "/usr/bin/vcgencmd")
    monkeypatch.setattr("subprocess.run", fake_run)
    assert PiStats(root=str(tmp_path)).throttled() == 0
    assert calls == [["/usr/bin/vcgencmd", "get_throttled"]]
