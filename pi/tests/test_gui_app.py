"""Smoke test of the Qt window against the simulator (offscreen)."""

import os
import threading
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PySide6.QtWidgets")

from robot_pi.gui.app import MainWindow  # noqa: E402
from robot_pi.gui.commands import COMMANDS  # noqa: E402
from robot_pi.gui.sim import SIM_PORT  # noqa: E402

QtTest = pytest.importorskip("PySide6.QtTest")
QtCore = pytest.importorskip("PySide6.QtCore")


@pytest.fixture(scope="module")
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def spin(app, cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_window_connects_and_selftest_passes(app):
    win = MainWindow()
    try:
        idx = win.port_combo.findData(SIM_PORT)
        assert idx >= 0
        win.port_combo.setCurrentIndex(idx)
        win.toggle_connection()
        assert spin(app, lambda: win.connected)
        assert "0.0.0-sim" in win.conn_label.text()

        p_row = next(i for i, c in enumerate(COMMANDS) if c.template == "P")
        win.send_catalog(p_row)
        assert spin(app, lambda: win._cmd_replies[p_row].text() == "PONG")

        win.run_selftest()
        assert spin(app, lambda: win.selftest_btn.isEnabled(), timeout=10)
        assert "помилок 0" in win.selftest_summary.text()

        assert spin(app, lambda: win.compass.heading == 45)
        assert win.compass.text() == "45° ПнСх"
        win.compass.set_heading(338)
        assert win.compass.text() == "338° Пн"
        win.poll_check.setChecked(False)
        assert win.compass.text() == "немає даних"
        win.poll_check.setChecked(True)

        win._joy_moved(0.0, 1.0)
        assert win.drive_label.text() == "M 400 400"
        assert spin(app, lambda: win.bars[(0, "tgt")].value == 400)
        win._joy_moved(1.0, 0.0)  # the mouse joystick has left and right swapped
        assert win.drive_label.text() == "M -400 400"
        win.speed_slider.setValue(300)  # recalculates the held position
        assert win.drive_label.text() == "M -300 300"
        win.speed_slider.setValue(400)
        win._keys = {"right"}  # the keys are not swapped
        win._update_from_axes()
        assert win.drive_label.text() == "M 280 -280"
        win.stop(True)

        # Keyboard driving (W), then Space = emergency stop
        win.show()
        win.activateWindow()
        win.drive_label.setFocus()
        spin(app, lambda: win.isActiveWindow(), timeout=1)
        if win.isActiveWindow():
            QtTest.QTest.keyPress(win, QtCore.Qt.Key.Key_W)
            assert win.drive_label.text() == "M 400 400"
            QtTest.QTest.keyRelease(win, QtCore.Qt.Key.Key_W)
            assert win.drive_label.text() == "M 0 0"
            QtTest.QTest.keyClick(win, QtCore.Qt.Key.Key_Space)
            assert win.drive_label.text() == "X"

        win.toggle_connection()
        assert spin(app, lambda: not win.connected and not win.link.running)
        assert win.compass.heading is None
    finally:
        win.close()


def test_drive_key_mac_fallback(app, monkeypatch):
    from PySide6.QtCore import QEvent, Qt
    from PySide6.QtGui import QKeyEvent

    from robot_pi.gui import app as gui_app

    monkeypatch.setattr(gui_app.sys, "platform", "darwin")

    def ev(key, vkey, text=""):
        return QKeyEvent(
            QEvent.Type.KeyPress, key, Qt.KeyboardModifier.NoModifier, 0, vkey, 0, text
        )

    assert gui_app.drive_key(ev(Qt.Key.Key_W, 13, "w")) == "fwd"
    # Space or Escape with virtual key 0 (synthetic events) must not count as "A"
    assert gui_app.drive_key(ev(Qt.Key.Key_Space, 0, " ")) is None
    assert gui_app.drive_key(ev(Qt.Key.Key_Escape, 0)) is None
    # Other layouts: map by the physical key (here Greek letters on W/A)
    assert gui_app.drive_key(ev(0x03C2, 13, "ς")) == "fwd"
    assert gui_app.drive_key(ev(0x0391, 0, "α")) == "left"


def test_network_ports_listed_and_remembered(app, tmp_path):
    from robot_pi.gui.discovery import SERVICE_TYPE, Discovery

    d = Discovery()
    d.add(f"wall-e.{SERVICE_TYPE}", ["192.168.1.50"], 5555)
    settings = QtCore.QSettings(str(tmp_path / "gui.ini"), QtCore.QSettings.Format.IniFormat)
    win = MainWindow(discovery=d, settings=settings)
    try:
        assert win.port_combo.findData("tcp://192.168.1.50:5555") >= 0
        win._remember_port("/dev/ttyUSB0")  # local ports are not remembered
        assert win._last_network() == ""
        win._remember_port("wall-e.local")
        win.refresh_ports()
        idx = win.port_combo.findData("wall-e.local")
        assert idx >= 0
        assert "останнє" in win.port_combo.itemText(idx)
    finally:
        win.close()


def test_video_tab(app, tmp_path):
    import sys

    from PySide6.QtCore import QBuffer, QIODevice
    from PySide6.QtGui import QColor, QImage

    from robot_pi.camera import Camera, CameraServer

    img = QImage(64, 48, QImage.Format.Format_RGB32)
    img.fill(QColor("red"))
    buf = QBuffer()
    buf.open(QIODevice.OpenModeFlag.WriteOnly)
    assert img.save(buf, "JPG")
    jpg = tmp_path / "frame.jpg"
    jpg.write_bytes(bytes(buf.data()))
    code = (
        "import sys, time\n"
        "data = open(sys.argv[1], 'rb').read()\n"
        "while True:\n"
        "    sys.stdout.buffer.write(data); sys.stdout.buffer.flush(); time.sleep(0.02)\n"
    )
    camera = Camera([sys.executable, "-c", code, str(jpg)], linger=0)
    server = CameraServer(camera, "127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, args=(0.05,), daemon=True).start()
    settings = QtCore.QSettings(str(tmp_path / "gui.ini"), QtCore.QSettings.Format.IniFormat)
    win = MainWindow(settings=settings)
    video = win.video
    try:
        assert "Підключіть" in video.view.message
        video.tank_connected(SIM_PORT)  # no host to guess the camera's address from
        assert "адресу" in video.view.message
        video.address_edit.setText(f"127.0.0.1:{server.server_address[1]}")
        video._address_edited()
        assert settings.value("video_address")
        assert spin(app, lambda: not video.view.image.isNull(), timeout=10)
        assert video.view.image.width() == 64 and video.view.message == ""
        assert spin(app, lambda: "64×48" in video.info_label.text())

        video._last_frame -= 5  # a frozen picture must not look live
        video.link.on_frame = lambda: None
        video._last_frame -= 5
        video._tick()
        assert "застигло" in video.view.message and video.view.alarm

        video.enable_check.setChecked(False)
        assert video.view.image.isNull() and "вимкнено" in video.view.message
        assert spin(app, lambda: not camera.running)
    finally:
        win.close()
        server.shutdown()
        camera.close()
        server.server_close()


def test_compass_offset(app, tmp_path, monkeypatch):
    settings = QtCore.QSettings(str(tmp_path / "gui.ini"), QtCore.QSettings.Format.IniFormat)
    win = MainWindow(settings=settings)
    try:
        win.on_heading(270)
        assert win.compass.heading == 270
        monkeypatch.setattr(QtWidgets.QInputDialog, "getInt", lambda *a: (180, True))
        win.offset_btn.click()
        assert win.compass.heading == 90  # applied at once, not at the next poll
        assert "180°" in win.offset_btn.text()
        monkeypatch.setattr(QtWidgets.QInputDialog, "getInt", lambda *a: (5, False))
        win.offset_btn.click()  # cancelled
        assert win.compass_offset == 180
    finally:
        win.close()
    settings.sync()
    settings = QtCore.QSettings(str(tmp_path / "gui.ini"), QtCore.QSettings.Format.IniFormat)
    win = MainWindow(settings=settings)
    try:
        assert win.compass_offset == 180
        settings.setValue("compass_offset", "abc")
        assert win._saved_compass_offset() == 0
    finally:
        win.close()
