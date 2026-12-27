import pytest

from robot_pi.gui.commands import (
    COMMANDS,
    arcade_mix,
    keys_to_axes,
    parse_fields,
    self_test,
)
from robot_pi.gui.sim import SimulatedTank
from robot_pi.tank import Tank, TankError


def test_catalog_covers_protocol():
    letters = {c.template.split()[0] for c in COMMANDS}
    assert letters == {*"MSXADTQCBIWFPVHG", "I2C"}
    assert {c.template for c in COMMANDS if c.template.startswith("B")} == {
        "B",
        "B CAL {}",
        "B RST",
        "B SCL",
        "B SOC",
        "B CAP {}",
        "B FULL",
    }


def test_format_checks_arity():
    m = next(c for c in COMMANDS if c.template == "M {} {}")
    assert m.format(100, -200) == "M 100 -200"
    assert m.syntax == "M <left> <right>"
    with pytest.raises(ValueError):
        m.format(1)


def test_parse_fields_is_lenient_about_extra_fields():
    assert parse_fields("ST 1 2 3 4 0", "ST", 5) == [1, 2, 3, 4, 0]
    assert parse_fields("ST 1 2 3 4 0 1", "ST", 5) == [1, 2, 3, 4, 0]
    assert parse_fields("ST 1 2", "ST", 5) is None
    assert parse_fields("CFG 1 2 3 4 5", "ST", 5) is None
    assert parse_fields("ST a b c d e", "ST", 5) is None


@pytest.mark.parametrize(
    "x, y, expected",
    [
        (0, 0, (0, 0)),
        (0, 1, (500, 500)),
        (0, -1, (-500, -500)),
        (1, 0, (500, -500)),
        (-1, 0, (-500, 500)),
        (1, 1, (500, 0)),  # normalised, not 1000/0 clipped
    ],
)
def test_arcade_mix(x, y, expected):
    assert arcade_mix(x, y, 500) == expected


def test_arcade_mix_clamps_speed():
    assert arcade_mix(0, 1, 5000) == (1000, 1000)


def test_keys_to_axes():
    assert keys_to_axes(True, False, False, False) == (0.0, 1.0)
    assert keys_to_axes(True, True, False, False) == (0.0, 0.0)
    x, y = keys_to_axes(False, False, True, False)
    assert y == 0 and x < 0


def test_self_test_passes_against_simulator():
    tank = Tank(SimulatedTank(read_timeout=0.01), reply_timeout=0.2)
    tank.wait_boot(0.2)
    results = list(self_test(tank.command))
    failed = [r for r in results if not r.ok]
    assert not failed, failed
    sent = {r.command for r in results}
    assert {"P", "V", "Q", "C", "B", "B SCL", "I", "F", "S", "X", "Z", "M 2000 0"} <= sent
    assert any(r.reply == "ERR LEN" for r in results)


def test_self_test_reports_failures():
    def send(cmd, check_len=True):
        return "OK"

    results = list(self_test(send))
    assert not next(r for r in results if r.command == "P").ok
    assert next(r for r in results if r.command == "S").ok


def test_simulator_fram_persists_settings():
    sim = SimulatedTank(read_timeout=0.01)
    tank = Tank(sim, reply_timeout=0.2)
    tank.wait_boot(0.2)
    assert tank.storage().valid is False
    tank.set_ramp(1500, 2500)
    tank.save_settings()
    assert sim.fram["accel"] == 1500
    tank.reset_settings()
    assert tank.config().accel == 2000
    sim.fram_present = False
    with pytest.raises(TankError):
        tank.save_settings()


def test_simulator_charge_and_snapshot():
    tank = Tank(SimulatedTank(read_timeout=0.01))
    assert tank.snapshot().charge_percent is None
    tank.set_battery_capacity(10000)
    tank.battery_full()
    assert tank.charge().percent == tank.snapshot().charge_percent == 100
