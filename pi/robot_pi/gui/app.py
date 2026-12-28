"""Desktop GUI (PySide6) for the wall_e motor controller: port picker, driving, protocol tester."""

from __future__ import annotations

import sys
import time

from PySide6.QtCore import QEvent, QObject, QPointF, QRectF, QSettings, Qt, QTimer, Signal
from PySide6.QtGui import (
    QAction,
    QColor,
    QFont,
    QFontDatabase,
    QKeyEvent,
    QPainter,
    QPen,
    QPolygonF,
)
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QApplication,
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..tank import DEFAULT_BAUD, is_network_port
from .commands import (
    COMMANDS,
    SPEED_MAX,
    CheckResult,
    PortInfo,
    arcade_mix,
    keys_to_axes,
    list_ports,
    self_test,
)
from .discovery import Discovery
from .link import TankLink
from .sim import SIM_PORT
from .video_panel import VideoPanel

APP_NAME = "wall_e"
BAUDS = (115200, 57600, 38400, 19200, 9600)
GREEN, RED, ORANGE, GREY = "#2e7d32", "#c62828", "#ef6c00", "#757575"

# Drive keys: Qt key codes (incl. Cyrillic letters on the same physical keys) and
# macOS virtual key codes, so WASD works with any keyboard layout.
_FWD, _BACK, _LEFT, _RIGHT = "fwd", "back", "left", "right"
QT_KEYS = {
    Qt.Key.Key_W: _FWD,
    Qt.Key.Key_Up: _FWD,
    0x0426: _FWD,  # Ц
    Qt.Key.Key_S: _BACK,
    Qt.Key.Key_Down: _BACK,
    0x0406: _BACK,  # І (uk)
    0x042B: _BACK,  # Ы (ru)
    Qt.Key.Key_A: _LEFT,
    Qt.Key.Key_Left: _LEFT,
    0x0424: _LEFT,  # Ф
    Qt.Key.Key_D: _RIGHT,
    Qt.Key.Key_Right: _RIGHT,
    0x0412: _RIGHT,  # В
}
MAC_VKEYS = {13: _FWD, 1: _BACK, 0: _LEFT, 2: _RIGHT}  # kVK_ANSI_W/S/A/D


def drive_key(ev: QKeyEvent) -> str | None:
    key = ev.key()
    k = QT_KEYS.get(key)
    # Fall back to the physical key only for non-Latin letters (other layouts):
    # a virtual key of 0 is also what synthetic events carry, and 0 is kVK_ANSI_A.
    non_latin = 0x100 <= key < 0x01000000 or key == Qt.Key.Key_unknown
    if k is None and non_latin and sys.platform == "darwin":
        k = MAC_VKEYS.get(ev.nativeVirtualKey())
    return k


def mono_font() -> QFont:
    return QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont)


class Bridge(QObject):
    """Moves TankLink callbacks (worker thread) onto the GUI thread via queued signals."""

    state = Signal(str, str)
    log = Signal(str, str, bool)
    status = Signal(list)
    battery = Signal(object)
    current = Signal(object)
    heading = Signal(object)
    result = Signal(object, str, object, object)
    check = Signal(object)
    checks_done = Signal()

    def attach(self, link: TankLink) -> None:
        link.on_state = self.state.emit
        link.on_log = self.log.emit
        link.on_status = self.status.emit
        link.on_battery = self.battery.emit
        link.on_current = self.current.emit
        link.on_heading = self.heading.emit
        link.on_result = self.result.emit


# -- custom widgets ------------------------------------------------------------


class JoystickPad(QWidget):
    """Drag the knob: up = forward, sideways = turn. Springs back to the centre."""

    moved = Signal(float, float)  # x, y in -1..1

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        self.setMinimumSize(220, 220)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._x = self._y = 0.0
        self._dragging = False

    @property
    def dragging(self) -> bool:
        return self._dragging

    def show_position(self, x: float, y: float) -> None:
        self._x, self._y = x, y
        self.update()

    def _geometry(self) -> tuple[QPointF, float]:
        side = min(self.width(), self.height()) - 8
        return QPointF(self.width() / 2, self.height() / 2), side / 2

    def _set_from(self, pos: QPointF) -> None:
        c, r = self._geometry()
        x, y = (pos.x() - c.x()) / r, -(pos.y() - c.y()) / r
        n = (x * x + y * y) ** 0.5
        if n > 1:
            x, y = x / n, y / n
        self._x, self._y = x, y
        self.update()
        self.moved.emit(x, y)

    def mousePressEvent(self, ev):  # noqa: N802 (Qt API)
        self._dragging = True
        self._set_from(ev.position())

    def mouseMoveEvent(self, ev):  # noqa: N802
        if self._dragging:
            self._set_from(ev.position())

    def mouseReleaseEvent(self, ev):  # noqa: N802
        self._dragging = False
        self._x = self._y = 0.0
        self.update()
        self.moved.emit(0.0, 0.0)

    def paintEvent(self, ev):  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        c, r = self._geometry()
        pal = self.palette()
        p.setPen(QPen(pal.mid().color(), 2))
        p.setBrush(pal.base())
        p.drawEllipse(c, r, r)
        p.drawLine(QPointF(c.x() - r, c.y()), QPointF(c.x() + r, c.y()))
        p.drawLine(QPointF(c.x(), c.y() - r), QPointF(c.x(), c.y() + r))
        k = QPointF(c.x() + self._x * r, c.y() - self._y * r)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(pal.highlight())
        p.drawEllipse(k, r * 0.18, r * 0.18)


class CenterBar(QWidget):
    """Horizontal bar for -1000..1000 that fills from the centre."""

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        self.setMinimumHeight(18)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.value = 0

    def set_value(self, v: int) -> None:
        if v != self.value:
            self.value = v
            self.update()

    def paintEvent(self, ev):  # noqa: N802
        p = QPainter(self)
        pal = self.palette()
        rect = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        p.setPen(QPen(pal.mid().color()))
        p.setBrush(pal.base())
        p.drawRect(rect)
        mid = rect.center().x()
        w = rect.width() / 2 * max(-1.0, min(1.0, self.value / SPEED_MAX))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(GREEN) if w >= 0 else QColor(ORANGE))
        p.drawRect(QRectF(min(mid, mid + w), rect.top() + 2, abs(w), rect.height() - 4))
        p.setPen(pal.text().color())
        p.drawText(rect, Qt.AlignmentFlag.AlignCenter, str(self.value))


class CompassDial(QWidget):
    """North-up dial like the one on the OLED: the arrow shows where the front points."""

    POINTS = ("Пн", "ПнСх", "Сх", "ПдСх", "Пд", "ПдЗх", "Зх", "ПнЗх")

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        self.setFixedSize(130, 148)
        self.setToolTip("Компас (H): стрілка показує, куди дивиться перед танка. Лише для довідки.")
        self.heading: int | None = None

    def set_heading(self, deg: int | None) -> None:
        if deg != self.heading:
            self.heading = deg
            self.update()

    def text(self) -> str:
        if self.heading is None:
            return "немає даних"
        return f"{self.heading}° {self.POINTS[(self.heading * 2 + 45) // 90 % 8]}"

    def paintEvent(self, ev):  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        pal = self.palette()
        c, r = QPointF(self.width() / 2, 64), 62.0
        p.setPen(QPen(pal.mid().color(), 2))
        p.setBrush(pal.base())
        p.drawEllipse(c, r, r)
        small = QFont(self.font())
        small.setPixelSize(11)
        p.setFont(small)
        for i in range(0, 360, 30):
            p.save()
            p.translate(c)
            p.rotate(i)
            p.setPen(QPen(pal.mid().color(), 2 if i % 90 == 0 else 1))
            p.drawLine(QPointF(0, -r), QPointF(0, -r + (6 if i % 90 == 0 else 4)))
            p.restore()
        d = r - 14
        for name, dx, dy in (("Пн", 0, -d), ("Сх", d, 0), ("Пд", 0, d), ("Зх", -d, 0)):
            p.setPen(QColor(RED) if name == "Пн" else pal.text().color())
            box = QRectF(c.x() + dx - 12, c.y() + dy - 8, 24, 16)
            p.drawText(box, Qt.AlignmentFlag.AlignCenter, name)
        if self.heading is not None:
            p.save()
            p.translate(c)
            p.rotate(self.heading)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(pal.highlight())
            p.drawPolygon(
                QPolygonF([QPointF(0, -38), QPointF(15, 22), QPointF(0, 12), QPointF(-15, 22)])
            )
            p.restore()
        bold = QFont(self.font())
        bold.setBold(self.heading is not None)
        p.setFont(bold)
        p.setPen(pal.text().color() if self.heading is not None else QColor(GREY))
        p.drawText(QRectF(0, 128, self.width(), 20), Qt.AlignmentFlag.AlignCenter, self.text())


class HistoryLineEdit(QLineEdit):
    """Line edit with Up/Down command history."""

    def __init__(self, parent: QWidget | None = None, **kwargs):
        super().__init__(parent, **kwargs)
        self.history: list[str] = []
        self._pos = 0

    def remember(self, text: str) -> None:
        if text and (not self.history or self.history[-1] != text):
            self.history.append(text)
        self._pos = len(self.history)

    def keyPressEvent(self, ev):  # noqa: N802
        if ev.key() == Qt.Key.Key_Up and self.history:
            self._pos = max(0, self._pos - 1)
            self.setText(self.history[self._pos])
        elif ev.key() == Qt.Key.Key_Down and self.history:
            self._pos = min(len(self.history), self._pos + 1)
            self.setText(self.history[self._pos] if self._pos < len(self.history) else "")
        else:
            super().keyPressEvent(ev)


# -- main window ---------------------------------------------------------------


class MainWindow(QMainWindow):
    def __init__(
        self,
        link: TankLink | None = None,
        discovery: Discovery | None = None,
        settings: QSettings | None = None,
    ):
        super().__init__()
        self.discovery = discovery  # bridges found over mDNS (None: no browsing)
        self.settings = settings  # remembers the last network address (None: don't)
        self._connecting_port = ""
        self._heading: int | None = None  # as the tank reports it
        self.compass_offset = self._saved_compass_offset()
        self.setWindowTitle("wall_e — керування танком")
        self.resize(1200, 760)

        self.link = link or TankLink()
        self.bridge = Bridge(self)
        self.bridge.attach(self.link)
        self.connected = False
        self._keys: set[str] = set()
        self._joy = (0.0, 0.0)
        self._cmd_replies: list[QLabel] = []
        self._cmd_inputs: list[list[QSpinBox]] = []

        self._build_ui()
        self._wire()
        self.refresh_ports()
        self._set_connected(False)

        self._port_timer = QTimer(self, interval=2000, timeout=self._auto_refresh)
        self._port_timer.start()
        QApplication.instance().installEventFilter(self)

    # ---- layout -----------------------------------------------------------

    def _build_ui(self) -> None:
        central = QWidget()
        root = QVBoxLayout(central)

        # Connection bar
        bar = QHBoxLayout()
        bar.addWidget(QLabel("Порт:"))
        self.port_combo = QComboBox(editable=True, minimumContentsLength=28)
        self.port_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents)
        self.port_combo.lineEdit().setPlaceholderText("/dev/cu.… або wall-e.local[:5555]")
        self.port_combo.setToolTip(
            "Порт UART або адреса мосту на Pi (Wi-Fi): wall-e.local, 192.168.1.50:5555, "
            "tcp://host:port"
        )
        bar.addWidget(self.port_combo, 1)
        self.refresh_btn = QPushButton("↻", toolTip="Оновити список портів", maximumWidth=36)
        bar.addWidget(self.refresh_btn)
        bar.addWidget(QLabel("Швидкість:"))
        self.baud_combo = QComboBox()
        for b in BAUDS:
            self.baud_combo.addItem(str(b), b)
        self.baud_combo.setCurrentIndex(BAUDS.index(DEFAULT_BAUD))
        bar.addWidget(self.baud_combo)
        self.connect_btn = QPushButton("Підключити")
        self.connect_btn.setDefault(True)
        bar.addWidget(self.connect_btn)
        self.conn_label = QLabel()
        bar.addWidget(self.conn_label)
        root.addLayout(bar)

        split = QSplitter(Qt.Orientation.Horizontal)
        split.addWidget(self._build_drive_panel())
        split.addWidget(self._build_right_panel())
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 1)
        split.setSizes([420, 780])
        root.addWidget(split, 1)
        self.setCentralWidget(central)

        self.status_label = QLabel()
        self.statusBar().addPermanentWidget(self.status_label)

        quit_act = QAction("Вийти", self, shortcut="Ctrl+Q", triggered=self.close)
        self.addAction(quit_act)

    def _build_drive_panel(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)

        stop_row = QHBoxLayout()
        self.stop_btn = QPushButton("СТОП (Esc)", toolTip="S — плавна зупинка")
        self.estop_btn = QPushButton("АВАРІЙНА (Пробіл)", toolTip="X — миттєва зупинка")
        for b, color in ((self.stop_btn, ORANGE), (self.estop_btn, RED)):
            b.setMinimumHeight(44)
            b.setStyleSheet(f"QPushButton {{ font-weight: bold; color: {color}; }}")
            stop_row.addWidget(b)
        lay.addLayout(stop_row)

        spd = QHBoxLayout()
        spd.addWidget(QLabel("Макс. швидкість:"))
        self.speed_slider = QSlider(Qt.Orientation.Horizontal, minimum=0, maximum=SPEED_MAX)
        self.speed_slider.setValue(400)
        self.speed_label = QLabel("400 ‰", minimumWidth=56)
        spd.addWidget(self.speed_slider, 1)
        spd.addWidget(self.speed_label)
        lay.addLayout(spd)

        self.drive_tabs = QTabWidget()
        # Joystick + keyboard
        joy = QWidget()
        jl = QVBoxLayout(joy)
        self.pad = JoystickPad()
        jl.addWidget(self.pad, 1)
        hint = QLabel("Клавіші: W/A/S/D або стрілки (працюють, коли курсор не в полі вводу)")
        hint.setWordWrap(True)
        hint.setStyleSheet(f"color: {GREY};")
        jl.addWidget(hint)
        self.drive_tabs.addTab(joy, "Джойстик")
        # Independent tracks
        tracks = QWidget()
        tl = QGridLayout(tracks)
        self.left_slider = QSlider(Qt.Orientation.Vertical, minimum=-SPEED_MAX, maximum=SPEED_MAX)
        self.right_slider = QSlider(Qt.Orientation.Vertical, minimum=-SPEED_MAX, maximum=SPEED_MAX)
        for col, (s, name) in enumerate(((self.left_slider, "Ліва"), (self.right_slider, "Права"))):
            s.setTickPosition(QSlider.TickPosition.TicksBothSides)
            s.setTickInterval(250)
            s.setPageStep(100)
            tl.addWidget(QLabel(name, alignment=Qt.AlignmentFlag.AlignHCenter), 0, col)
            tl.addWidget(s, 1, col, alignment=Qt.AlignmentFlag.AlignHCenter)
        self.tracks_zero_btn = QPushButton("Обидві в 0")
        tl.addWidget(self.tracks_zero_btn, 2, 0, 1, 2)
        self.drive_tabs.addTab(tracks, "Гусениці")
        lay.addWidget(self.drive_tabs, 1)

        self.drive_label = QLabel("M 0 0")
        self.drive_label.setFont(mono_font())
        lay.addWidget(self.drive_label)

        tele = QGroupBox("Телеметрія (Q, B, H)")
        g = QGridLayout(tele)
        g.addWidget(QLabel(""), 0, 0)
        g.addWidget(QLabel("ціль"), 0, 1)
        g.addWidget(QLabel("поточна"), 0, 2)
        self.bars = {}
        for row, side in enumerate(("Ліва", "Права"), start=1):
            g.addWidget(QLabel(side), row, 0)
            for col, kind in enumerate(("tgt", "cur"), start=1):
                bar = CenterBar()
                self.bars[(row - 1, kind)] = bar
                g.addWidget(bar, row, col)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(2, 1)
        info = QGridLayout()
        info.addWidget(QLabel("Failsafe:"), 0, 0)
        self.failsafe_label = QLabel("—")
        info.addWidget(self.failsafe_label, 0, 1)
        info.addWidget(QLabel("Батарея:"), 1, 0)
        self.battery_label = QLabel("—")
        info.addWidget(self.battery_label, 1, 1)
        self.current_label = QLabel("")
        info.addWidget(self.current_label, 2, 1)
        info.setColumnStretch(1, 1)
        self.poll_check = QCheckBox("Опитувати статус")
        self.poll_check.setChecked(True)
        self.poll_check.setToolTip(
            "Q кожні 250 мс, H кожні 500 мс, B та I кожні 2 с.\n"
            "Будь-яка команда скидає таймер failsafe — вимкни, щоб перевірити T."
        )
        info.addWidget(self.poll_check, 3, 0, 1, 2)
        self.offset_btn = QPushButton()
        self.offset_btn.setToolTip(
            "Скільки градусів додати до курсу лише в цій програмі, напр. 180.\n"
            "Курс на екрані танка не змінюється."
        )
        info.addWidget(self.offset_btn, 4, 0, 1, 2)
        info.setRowStretch(5, 1)
        self.compass = CompassDial()
        self._show_heading()
        low = QHBoxLayout()
        low.addLayout(info, 1)
        low.addWidget(self.compass)
        g.addLayout(low, 3, 0, 1, 3)
        lay.addWidget(tele)
        return w

    def _build_right_panel(self) -> QWidget:
        split = QSplitter(Qt.Orientation.Vertical)
        tabs = QTabWidget()
        self.video = VideoPanel(self.settings)
        tabs.addTab(self.video, "Відео")
        tabs.addTab(self._build_commands_tab(), "Команди протоколу")
        tabs.addTab(self._build_selftest_tab(), "Самоперевірка")
        split.addWidget(tabs)

        logw = QWidget()
        ll = QVBoxLayout(logw)
        ll.setContentsMargins(0, 0, 0, 0)
        top = QHBoxLayout()
        top.addWidget(QLabel("Журнал обміну"))
        top.addStretch(1)
        self.quiet_check = QCheckBox("Службовий трафік (опитування, керування)")
        top.addWidget(self.quiet_check)
        self.clear_log_btn = QPushButton("Очистити")
        top.addWidget(self.clear_log_btn)
        ll.addLayout(top)
        self.log_view = QPlainTextEdit(readOnly=True)
        self.log_view.setFont(mono_font())
        self.log_view.setMaximumBlockCount(5000)
        ll.addWidget(self.log_view, 1)
        raw = QHBoxLayout()
        self.raw_edit = HistoryLineEdit(
            placeholderText="Довільний рядок, напр. B SCL  (↑/↓ — історія)"
        )
        self.raw_edit.setFont(mono_font())
        self.raw_btn = QPushButton("Надіслати")
        raw.addWidget(self.raw_edit, 1)
        raw.addWidget(self.raw_btn)
        ll.addLayout(raw)
        split.addWidget(logw)
        split.setSizes([520, 240])
        return split

    def _build_commands_tab(self) -> QWidget:
        inner = QWidget()
        g = QGridLayout(inner)
        g.setColumnStretch(4, 1)
        mono = mono_font()
        for i, spec in enumerate(COMMANDS):
            syn = QLabel(spec.syntax)
            syn.setFont(mono)
            title = QLabel(spec.title)
            title.setToolTip(f"Відповідь: {spec.reply}")
            args_w = QWidget()
            al = QHBoxLayout(args_w)
            al.setContentsMargins(0, 0, 0, 0)
            boxes = []
            for a in spec.args:
                sb = QSpinBox(minimum=a.lo, maximum=a.hi, value=a.default, suffix=a.suffix)
                sb.setToolTip(f"{a.name}: {a.lo}..{a.hi}")
                sb.setKeyboardTracking(False)
                al.addWidget(sb)
                boxes.append(sb)
            al.addStretch(1)
            btn = QPushButton("Надіслати")
            if spec.moves:
                btn.setToolTip(
                    "Мотори крутитимуться, доки не прийде S/X або не спрацює failsafe.\n"
                    "Увага: опитування статусу теж скидає failsafe."
                )
            reply = QLabel("")
            reply.setFont(mono)
            reply.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            reply.setToolTip(f"Очікується: {spec.reply}")
            btn.clicked.connect(lambda _=False, idx=i: self.send_catalog(idx))
            for col, widget in enumerate((syn, title, args_w, btn, reply)):
                g.addWidget(widget, i, col)
            self._cmd_inputs.append(boxes)
            self._cmd_replies.append(reply)
            self._conn_widgets_extra = getattr(self, "_conn_widgets_extra", []) + [btn]
        g.setRowStretch(len(COMMANDS), 1)
        area = QScrollArea(widgetResizable=True)
        area.setWidget(inner)
        return area

    def _build_selftest_tab(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        top = QHBoxLayout()
        self.selftest_btn = QPushButton("Запустити самоперевірку")
        top.addWidget(self.selftest_btn)
        self.selftest_summary = QLabel(
            "Перевіряє всі команди та коди помилок. Танк не рушає, налаштування "
            "A/D/T надсилаються з поточними значеннями, B CAL/B RST не чіпаються."
        )
        self.selftest_summary.setWordWrap(True)
        top.addWidget(self.selftest_summary, 1)
        lay.addLayout(top)
        self.selftest_table = QTableWidget(0, 4)
        self.selftest_table.setHorizontalHeaderLabels(["Команда", "Очікується", "Відповідь", ""])
        hh = self.selftest_table.horizontalHeader()
        hh.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(2, QHeaderView.ResizeMode.Stretch)
        self.selftest_table.verticalHeader().setVisible(False)
        self.selftest_table.setFont(mono_font())
        lay.addWidget(self.selftest_table, 1)
        return w

    # ---- signals ----------------------------------------------------------

    def _wire(self) -> None:
        b = self.bridge
        b.state.connect(self.on_state)
        b.log.connect(self.on_log)
        b.status.connect(self.on_status)
        b.battery.connect(self.on_battery)
        b.current.connect(self.on_current)
        b.heading.connect(self.on_heading)
        b.result.connect(self.on_result)
        b.check.connect(self.on_check)
        b.checks_done.connect(self.on_checks_done)

        self.refresh_btn.clicked.connect(self.refresh_ports)
        self.connect_btn.clicked.connect(self.toggle_connection)
        self.stop_btn.clicked.connect(lambda: self.stop(False))
        self.estop_btn.clicked.connect(lambda: self.stop(True))
        self.speed_slider.valueChanged.connect(self._speed_changed)
        self.pad.moved.connect(self._joy_moved)
        self.left_slider.valueChanged.connect(self._tracks_changed)
        self.right_slider.valueChanged.connect(self._tracks_changed)
        self.tracks_zero_btn.clicked.connect(self._tracks_zero)
        self.drive_tabs.currentChanged.connect(lambda _i: self.stop(False))
        self.offset_btn.clicked.connect(self.ask_compass_offset)
        self.poll_check.toggled.connect(self._poll_toggled)
        self.clear_log_btn.clicked.connect(self.log_view.clear)
        self.raw_edit.returnPressed.connect(self.send_raw)
        self.raw_btn.clicked.connect(self.send_raw)
        self.selftest_btn.clicked.connect(self.run_selftest)
        QApplication.instance().applicationStateChanged.connect(self._app_state)

    # ---- connection -------------------------------------------------------

    def _last_network(self) -> str:
        if self.settings is None:
            return ""
        return str(self.settings.value("last_network", "") or "")

    def _network_ports(self) -> list[PortInfo]:
        net = self.discovery.ports() if self.discovery else []
        last = self._last_network()
        if last and last not in [p.device for p in net]:
            net.append(PortInfo(last, f"Wi-Fi: {last} (останнє)", False))
        return net

    def refresh_ports(self) -> None:
        current = self.port_combo.currentData() or self.port_combo.currentText()
        try:
            ports = list_ports()
        except Exception as e:  # pragma: no cover - platform specific
            self.on_log("error", f"не вдалося отримати список портів: {e}", False)
            ports = []
        net = self._network_ports()
        self._port_devices = [p.device for p in ports + net]
        self.port_combo.clear()
        for p in ports:
            self.port_combo.addItem(("★ " if p.known else "") + p.label, p.device)
        for p in net:
            self.port_combo.addItem(p.label, p.device)
        self.port_combo.addItem("Симулятор (без заліза)", SIM_PORT)
        idx = self.port_combo.findData(current) if current else -1
        if idx >= 0:
            self.port_combo.setCurrentIndex(idx)
        elif current and current not in self._port_devices and not ports and not net:
            self.port_combo.setEditText(current)

    def _auto_refresh(self) -> None:
        if self.connected or self.link.running:
            return
        try:
            devices = [p.device for p in list_ports() + self._network_ports()]
        except Exception:  # pragma: no cover
            return
        if devices != getattr(self, "_port_devices", None):
            self.refresh_ports()

    def selected_port(self) -> str:
        text = self.port_combo.currentText()
        data = self.port_combo.currentData()
        # an edited text that no longer matches the item label is a typed path
        if data and text == self.port_combo.itemText(self.port_combo.currentIndex()):
            return data
        return text.strip()

    def toggle_connection(self) -> None:
        if self.link.running:
            self.connect_btn.setEnabled(False)
            self.link.stop()
            self.link.disconnect(wait=0)
            return
        port = self.selected_port()
        if not port:
            QMessageBox.warning(self, APP_NAME, "Оберіть порт контролера.")
            return
        self.link.polling = self.poll_check.isChecked()
        self._connecting_port = port
        self.link.connect(port, int(self.baud_combo.currentData()))

    def on_state(self, state: str, detail: str) -> None:
        if state == "connecting":
            self.connect_btn.setEnabled(False)
            self.conn_label.setText(f"Підключення до {detail}…")
            self.conn_label.setStyleSheet(f"color: {GREY};")
        elif state == "connected":
            self._set_connected(True)
            self._remember_port(self._connecting_port)
            self.video.tank_connected(self._connecting_port)
            self.conn_label.setText(f"Підключено, tank_fw {detail}")
            self.conn_label.setStyleSheet(f"color: {GREEN};")
        else:
            self._set_connected(False)
            text = "Відключено" if state == "disconnected" else f"Помилка: {detail}"
            self.conn_label.setText(text)
            self.conn_label.setStyleSheet(f"color: {GREY if state == 'disconnected' else RED};")
            self.refresh_ports()

    def _remember_port(self, port: str) -> None:
        if self.settings is None or not port:
            return
        try:
            network = is_network_port(port)
        except ValueError:
            return
        if network:
            self.settings.setValue("last_network", port)

    def _set_connected(self, on: bool) -> None:
        self.connected = on
        self.connect_btn.setEnabled(True)
        self.connect_btn.setText("Відключити" if on else "Підключити")
        for w in (self.port_combo, self.baud_combo, self.refresh_btn):
            w.setEnabled(not on)
        for w in [
            self.stop_btn,
            self.estop_btn,
            self.drive_tabs,
            self.raw_btn,
            self.raw_edit,
            self.selftest_btn,
            *getattr(self, "_conn_widgets_extra", []),
        ]:
            w.setEnabled(on)
        if not on:
            self.video.tank_disconnected()
            self._keys.clear()
            self._joy = (0.0, 0.0)
            self.pad.show_position(0, 0)
            self._tracks_zero()
            self.failsafe_label.setText("—")
            self.battery_label.setText("—")
            self.current_label.setText("")
            self.on_heading(None)
            for bar in self.bars.values():
                bar.set_value(0)

    # ---- driving ----------------------------------------------------------

    def _apply_drive(self, left: int, right: int) -> None:
        self.drive_label.setText(f"M {left} {right}")
        if self.connected:
            self.link.set_drive(left, right)

    def _update_from_axes(self) -> None:
        if self._keys:
            x, y = keys_to_axes(
                _FWD in self._keys, _BACK in self._keys, _LEFT in self._keys, _RIGHT in self._keys
            )
            self.pad.show_position(x, y)
        else:
            x, y = self._joy
            if not self.pad.dragging:
                self.pad.show_position(x, y)
            x = -x  # see _joy_moved
        self._apply_drive(*arcade_mix(x, y, self.speed_slider.value()))

    def _joy_moved(self, x: float, y: float) -> None:
        """Mouse joystick: left and right are swapped on purpose; the keys are not."""
        self._joy = (x, y)
        if not self._keys:
            self._apply_drive(*arcade_mix(-x, y, self.speed_slider.value()))

    def _tracks_changed(self, _v: int = 0) -> None:
        if self.drive_tabs.currentIndex() != 1:
            return
        m = self.speed_slider.value()
        left = max(-m, min(m, self.left_slider.value()))
        right = max(-m, min(m, self.right_slider.value()))
        self._apply_drive(left, right)

    def _tracks_zero(self) -> None:
        for s in (self.left_slider, self.right_slider):
            s.blockSignals(True)
            s.setValue(0)
            s.blockSignals(False)
        self._tracks_changed()

    def _speed_changed(self, v: int) -> None:
        self.speed_label.setText(f"{v} ‰")
        if self.drive_tabs.currentIndex() == 1:
            self._tracks_changed()
        else:
            self._update_from_axes()

    def stop(self, emergency: bool) -> None:
        self._keys.clear()
        self._joy = (0.0, 0.0)
        self.pad.show_position(0, 0)
        self._tracks_zero()
        self.drive_label.setText("X" if emergency else "S")
        if self.connected:
            self.link.stop(emergency)

    def _poll_toggled(self, on: bool) -> None:
        self.link.polling = on
        if not on:
            self.on_heading(None)

    def _app_state(self, state) -> None:
        # Losing focus would swallow key-release events: stop keyboard driving.
        if state != Qt.ApplicationState.ApplicationActive and self._keys:
            self._keys.clear()
            self._update_from_axes()

    def _typing(self) -> bool:
        fw = QApplication.focusWidget()
        if isinstance(fw, QLineEdit | QAbstractSpinBox):
            return True
        if isinstance(fw, QPlainTextEdit) and not fw.isReadOnly():
            return True
        return isinstance(fw, QComboBox) and fw.isEditable()

    def eventFilter(self, obj, ev) -> bool:  # noqa: N802
        t = ev.type()
        if t not in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease):
            return False
        if not self.connected or not self.isActiveWindow():
            return False
        if t == QEvent.Type.KeyPress and ev.key() == Qt.Key.Key_Escape:
            self.stop(False)
            return True
        if self._typing():
            return False
        if ev.key() == Qt.Key.Key_Space:
            if t == QEvent.Type.KeyPress and not ev.isAutoRepeat():
                self.stop(True)
            return True
        k = drive_key(ev)
        if k is None or ev.modifiers() & (
            Qt.KeyboardModifier.ControlModifier | Qt.KeyboardModifier.MetaModifier
        ):
            return False
        if ev.isAutoRepeat():
            return True
        if self.drive_tabs.currentIndex() != 0:
            self.drive_tabs.setCurrentIndex(0)  # stops the tracks mode first
        if t == QEvent.Type.KeyPress:
            self._keys.add(k)
        else:
            self._keys.discard(k)
        self._update_from_axes()
        return True

    # ---- protocol tester --------------------------------------------------

    def send_catalog(self, idx: int) -> None:
        spec = COMMANDS[idx]
        cmd = spec.format(*(sb.value() for sb in self._cmd_inputs[idx]))
        self._cmd_replies[idx].setText("…")
        self._cmd_replies[idx].setStyleSheet(f"color: {GREY};")
        self.link.send(cmd, tag=("catalog", idx))

    def send_raw(self) -> None:
        text = self.raw_edit.text().strip()
        if not text or not self.connected:
            return
        self.raw_edit.remember(text)
        self.raw_edit.clear()
        # No local length check: lets you see the firmware's ERR LEN
        self.link.send(text, tag=("raw",), check_len=False)

    def on_heading(self, deg: int | None) -> None:
        # A reply still in the queue when polling is switched off must not look live
        self._heading = deg if self.poll_check.isChecked() else None
        self._show_heading()

    def _show_heading(self) -> None:
        self.offset_btn.setText(f"Зміщення компаса: {self.compass_offset}°")
        h = self._heading
        self.compass.set_heading(None if h is None else (h + self.compass_offset) % 360)

    def _saved_compass_offset(self) -> int:
        if self.settings is None:
            return 0
        try:
            return max(-180, min(180, int(self.settings.value("compass_offset", 0))))
        except (TypeError, ValueError):  # edited by hand
            return 0

    def set_compass_offset(self, deg: int) -> None:
        """Correction of the dial in this window only; the tank keeps its own (H OFS)."""
        self.compass_offset = deg
        if self.settings is not None:
            self.settings.setValue("compass_offset", deg)
        self._show_heading()

    def ask_compass_offset(self) -> None:
        self.stop(False)  # the dialog would swallow key releases
        deg, ok = QInputDialog.getInt(
            self, APP_NAME, "Зміщення компаса, градуси (−180..180):", self.compass_offset, -180, 180
        )
        if ok:
            self.set_compass_offset(deg)

    def on_result(self, tag, cmd: str, reply, error) -> None:
        if tag and tag[0] == "catalog":
            label = self._cmd_replies[tag[1]]
            label.setText(reply if error is None else error)
            label.setStyleSheet(f"color: {GREEN if error is None else RED};")
        if error is not None and not str(error).startswith("ERR"):
            self.on_log("error", f"{cmd}: {error}", False)

    def run_selftest(self) -> None:
        self.stop(False)
        self.selftest_table.setRowCount(0)
        self.selftest_btn.setEnabled(False)
        self._selftest_counts = [0, 0]
        self.selftest_summary.setText("Виконується…")
        bridge = self.bridge

        def job(send) -> None:
            try:
                for res in self_test(send):
                    bridge.check.emit(res)
            finally:
                bridge.checks_done.emit()

        self.link.call(job)

    def on_check(self, res: CheckResult) -> None:
        t = self.selftest_table
        row = t.rowCount()
        t.insertRow(row)
        cmd = res.command if len(res.command) <= 24 else res.command[:12] + f"…({len(res.command)})"
        for col, text in enumerate((cmd, res.expected, res.reply, "✓" if res.ok else "✗")):
            item = QTableWidgetItem(text)
            if col == 3:
                item.setForeground(QColor(GREEN if res.ok else RED))
            t.setItem(row, col, item)
        t.scrollToBottom()
        self._selftest_counts[0 if res.ok else 1] += 1

    def on_checks_done(self) -> None:
        ok, bad = self._selftest_counts
        self.selftest_btn.setEnabled(self.connected)
        color = GREEN if bad == 0 and ok else RED
        self.selftest_summary.setText(f"Пройдено {ok}, помилок {bad}")
        self.selftest_summary.setStyleSheet(f"color: {color}; font-weight: bold;")

    # ---- telemetry & log --------------------------------------------------

    def on_status(self, f: list) -> None:
        tl, tr, cl, cr, fs = f[:5]
        self.bars[(0, "tgt")].set_value(tl)
        self.bars[(1, "tgt")].set_value(tr)
        self.bars[(0, "cur")].set_value(cl)
        self.bars[(1, "cur")].set_value(cr)
        self.failsafe_label.setText("СПРАЦЮВАВ" if fs else "ні")
        self.failsafe_label.setStyleSheet(f"color: {RED if fs else GREEN};")
        if len(f) > 5:  # firmware with battery protection appends its state
            state = {0: "", 1: " · LOW", 2: " · CRIT"}.get(f[5], f" · стан {f[5]}")
            self.status_label.setText(f"Стан батареї{state or ': OK'}")

    def on_battery(self, mv) -> None:
        if mv is None:
            self.battery_label.setText("немає даних (ERR NODATA)")
            self.battery_label.setStyleSheet(f"color: {GREY};")
            self.current_label.setText("")
            return
        color = RED if mv < 11200 else ORANGE if mv < 12000 else GREEN
        self.battery_label.setText(f"{mv / 1000:.2f} В")
        self.battery_label.setStyleSheet(f"color: {color}; font-weight: bold;")

    def on_current(self, cur) -> None:
        if cur is None:
            self.current_label.setText("")
            return
        ma, over = cur
        self.current_label.setText(f"{'> ' if over else ''}{ma / 1000:.2f} А")
        self.current_label.setStyleSheet(f"color: {RED};" if over else "")
        self.current_label.setToolTip("Струм вищий за межу вимірювання INA226" if over else "")

    def on_log(self, direction: str, line: str, quiet: bool) -> None:
        if quiet and not self.quiet_check.isChecked():
            return
        ts = time.strftime("%H:%M:%S") + f".{int(time.time() * 1000) % 1000:03d}"
        arrow, color = {
            "tx": ("→", None),
            "rx": ("←", GREEN),
            "info": ("·", GREY),
            "error": ("!", RED),
        }.get(direction, ("?", None))
        if direction == "rx" and (line.startswith("ERR") or line == "EV FAILSAFE"):
            color = RED
        elif direction == "rx" and line.startswith("EV "):
            color = ORANGE
        esc = line.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        body = f'<span style="color:{color}">{esc}</span>' if color else esc
        self.log_view.appendHtml(f'<span style="color:{GREY}">{ts}</span> {arrow} {body}')

    # ---- lifecycle --------------------------------------------------------

    def closeEvent(self, ev) -> None:  # noqa: N802
        self.video.tank_disconnected()
        if self.link.running:
            self.link.stop()
            self.link.disconnect(wait=1.5)
        QApplication.instance().removeEventFilter(self)
        super().closeEvent(ev)


def main(argv: list[str] | None = None) -> int:
    app = QApplication(sys.argv if argv is None else argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationDisplayName("wall_e")
    discovery = Discovery()
    discovery.start()
    win = MainWindow(discovery=discovery, settings=QSettings("wall-e", "wall-e-gui"))
    win.show()
    try:
        return app.exec()
    finally:
        discovery.close()


if __name__ == "__main__":
    # allow `python -m robot_pi.gui.app` and PyCharm run configs
    main()
