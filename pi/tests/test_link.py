import threading
import time

from robot_pi.gui.link import TankLink
from robot_pi.gui.sim import SIM_PORT, SimulatedTank


def wait_for(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


class Recorder:
    def __init__(self, link: TankLink):
        self.states, self.log, self.results, self.status = [], [], [], []
        self.lock = threading.Lock()
        link.on_state = lambda s, d: self.states.append((s, d))
        link.on_log = lambda d, line, q: self.log.append((d, line, q))
        link.on_result = lambda *a: self.results.append(a)
        link.on_status = self.status.append


def make_link(**kw):
    link = TankLink(reply_timeout=0.3, poll_interval=0.05, **kw)
    return link, Recorder(link)


def test_connect_to_simulator_and_send():
    link, rec = make_link()
    link.connect(SIM_PORT)
    try:
        assert wait_for(lambda: ("connected", "0.0.0-sim") in rec.states)
        link.send("P", tag="t1")
        link.send("Z", tag="t2")
        assert wait_for(lambda: len(rec.results) == 2)
        assert rec.results[0] == ("t1", "P", "PONG", None)
        assert rec.results[1] == ("t2", "Z", None, "ERR CMD")
        assert wait_for(lambda: rec.status)
        assert ("tx", "P", False) in rec.log
        assert any(d == "tx" and line == "Q" and q for d, line, q in rec.log)
    finally:
        link.disconnect()
    assert rec.states[-1] == ("disconnected", "")
    assert not link.running


def test_drive_keepalive_and_stop():
    sim = SimulatedTank(read_timeout=0.01)
    link, rec = make_link(drive_keepalive=0.05)
    link.polling = False
    link.connect("whatever", opener=lambda: sim)
    try:
        assert wait_for(lambda: link.firmware_version is not None)
        link.set_drive(300, -300)
        assert wait_for(lambda: sim.target == [300, -300])
        n = sum(1 for d, line, _ in rec.log if line == "M 300 -300")
        time.sleep(0.3)
        assert sum(1 for d, line, _ in rec.log if line == "M 300 -300") > n  # keepalive
        link.stop(emergency=True)
        assert wait_for(lambda: ("tx", "X", False) in rec.log)
        assert sim.target == [0, 0]
    finally:
        link.disconnect()


def test_handshake_without_boot_event():
    sim = SimulatedTank(read_timeout=0.01)
    sim._rx.get_nowait()  # drop EV BOOT, like STM32 over UART
    link, rec = make_link()
    link.connect("uart", opener=lambda: sim)
    try:
        assert wait_for(lambda: any(s == "connected" for s, _ in rec.states))
    finally:
        link.disconnect()


def test_open_failure_reports_error():
    def boom():
        raise OSError("no such port")

    link, rec = make_link()
    link.connect("/dev/nope", opener=boom)
    assert wait_for(lambda: not link.running)
    assert rec.states[-1][0] == "error"


def test_heading_polled_and_missing_compass():
    sim = SimulatedTank(read_timeout=0.01)
    link, rec = make_link()
    headings = []
    link.on_heading = headings.append
    link.connect("uart", opener=lambda: sim)
    try:
        assert wait_for(lambda: 45 in headings)
        sim._compass = lambda args: sim._emit("ERR NODATA")
        assert wait_for(lambda: headings[-1] is None)
        assert not any(d == "error" for d, _, _ in rec.log)
    finally:
        link.disconnect()
