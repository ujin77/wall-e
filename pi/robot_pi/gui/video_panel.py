"""Video tab: the picture from the tank's camera (robot-tank-camera on the Pi)."""

from __future__ import annotations

import time

from PySide6.QtCore import QObject, QRectF, QSettings, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter
from PySide6.QtWidgets import (
    QCheckBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from .video import FpsMeter, VideoLink, video_url

STALE_AFTER = 1.0  # seconds without a new frame before the picture is marked as frozen


class _Signals(QObject):
    """VideoLink callbacks (worker thread) -> GUI thread."""

    frame = Signal()
    state = Signal(str, str)


class VideoView(QWidget):
    """Shows the last frame, scaled to fit, with a message over it when it is not live."""

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        self.setMinimumSize(240, 180)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        # A click takes the focus out of a text field, so W/A/S/D drive again
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.image = QImage()
        self.message = ""
        self.alarm = False

    def sizeHint(self) -> QSize:  # noqa: N802 (Qt API)
        return QSize(640, 480)

    def show_image(self, image: QImage) -> None:
        self.image = image
        self.update()

    def show_message(self, text: str, alarm: bool = False) -> None:
        if (text, alarm) != (self.message, self.alarm):
            self.message, self.alarm = text, alarm
            self.update()

    def paintEvent(self, ev):  # noqa: N802
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#111111"))
        if not self.image.isNull():
            size = self.image.size().scaled(self.size(), Qt.AspectRatioMode.KeepAspectRatio)
            target = QRectF(
                (self.width() - size.width()) / 2,
                (self.height() - size.height()) / 2,
                size.width(),
                size.height(),
            )
            p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            p.drawImage(target, self.image)
        if not self.message:
            return
        flags = Qt.AlignmentFlag.AlignCenter | Qt.TextFlag.TextWordWrap
        area = QRectF(self.rect()).adjusted(24, 16, -24, -16)
        if self.alarm:
            font = p.font()
            font.setBold(True)
            p.setFont(font)
        box = p.boundingRect(area, flags, self.message).adjusted(-12, -8, 12, 8)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(198, 40, 40, 220) if self.alarm else QColor(0, 0, 0, 170))
        p.drawRoundedRect(box, 6, 6)
        p.setPen(QColor("white"))
        p.drawText(area, flags, self.message)


class VideoPanel(QWidget):
    """Plays while the tank is connected and the checkbox is on."""

    def __init__(self, settings: QSettings | None = None, parent: QWidget | None = None):
        super().__init__(parent)
        self.settings = settings
        self._tank_port: str | None = None  # None: not connected
        self._playing = False
        self._last_frame = 0.0
        self.fps = FpsMeter()

        self._signals = _Signals(self)
        self._signals.frame.connect(self._on_frame)
        self._signals.state.connect(self._on_state)
        self.link = VideoLink()
        self.link.on_frame = self._signals.frame.emit
        self.link.on_state = self._signals.state.emit

        lay = QVBoxLayout(self)
        top = QHBoxLayout()
        self.enable_check = QCheckBox("Показувати відео")
        self.enable_check.setChecked(self._setting("video_enabled", "1") == "1")
        top.addWidget(self.enable_check)
        top.addWidget(QLabel("Адреса:"))
        self.address_edit = QLineEdit(self._setting("video_address", ""))
        self.address_edit.setPlaceholderText("автоматично: той самий хост, що й танк")
        self.address_edit.setToolTip(
            "Порожньо — сервіс wall-e-camera на Pi, до якої підключено танк.\n"
            "Інакше: 192.168.1.50, wall-e.local:5556 або http://host:port/stream.mjpg"
        )
        top.addWidget(self.address_edit, 1)
        self.info_label = QLabel("", minimumWidth=150)
        self.info_label.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        top.addWidget(self.info_label)
        lay.addLayout(top)
        self.view = VideoView()
        lay.addWidget(self.view, 1)

        self.enable_check.toggled.connect(self._enable_toggled)
        self.address_edit.editingFinished.connect(self._address_edited)
        self._address = self.address_edit.text().strip()
        self._timer = QTimer(self, interval=250, timeout=self._tick)
        self._restart()

    def _setting(self, key: str, default: str) -> str:
        return default if self.settings is None else str(self.settings.value(key, default) or "")

    def _save(self, key: str, value: str) -> None:
        if self.settings is not None:
            self.settings.setValue(key, value)

    # ---- called by the main window ------------------------------------------

    def tank_connected(self, port: str) -> None:
        self._tank_port = port
        self._restart()

    def tank_disconnected(self) -> None:
        self._tank_port = None
        self._restart()

    # ---- stream -------------------------------------------------------------

    def _restart(self) -> None:
        self.link.stop()
        self._timer.stop()
        self._playing = False
        self.info_label.setText("")
        self.view.show_image(QImage())
        if self._tank_port is None:
            self.view.show_message("Підключіть танк, щоб побачити відео")
            return
        if not self.enable_check.isChecked():
            self.view.show_message("Відео вимкнено")
            return
        try:
            url = video_url(self._address, self._tank_port)
        except ValueError:
            self.view.show_message(f"Неправильна адреса відео: {self._address}", alarm=True)
            return
        if not url:
            self.view.show_message("Танк підключено не через Wi-Fi: впишіть адресу камери")
            return
        self.link.start(url)
        self._timer.start()

    def _on_state(self, state: str, detail: str) -> None:
        if not self.link.running:
            return  # queued before stop()
        self._playing = state == "playing"
        if state == "connecting":
            self.view.show_message(f"Підключення до камери: {detail}")
        elif state == "playing":
            self._last_frame = time.monotonic()
            self.view.show_message("")
        else:
            self.info_label.setText("")
            self.view.show_message(f"Немає відео: {detail}", alarm=True)

    def _on_frame(self) -> None:
        data = self.link.take_frame()
        if data is None:
            return
        image = QImage.fromData(data, "JPG")
        if image.isNull():
            return
        self._last_frame = time.monotonic()
        self.fps.tick(self._last_frame)
        self.view.show_image(image)
        if self._playing:
            self.view.show_message("")

    def _tick(self) -> None:
        if not self._playing:
            return
        age = time.monotonic() - self._last_frame
        if age > STALE_AFTER:
            self.view.show_message(f"Зображення застигло: {age:.0f} с", alarm=True)
        size = self.view.image.size()
        self.info_label.setText(f"{size.width()}×{size.height()}, {self.fps.value():.0f} кадр/с")

    # ---- controls -----------------------------------------------------------

    def _enable_toggled(self, on: bool) -> None:
        self._save("video_enabled", "1" if on else "0")
        self._restart()

    def _address_edited(self) -> None:
        address = self.address_edit.text().strip()
        if address != self._address:
            self._address = address
            self._save("video_address", address)
            self._restart()
        if self.address_edit.hasFocus():  # Enter: give the keyboard back to driving
            self.view.setFocus()
