"""
gui/app.py - the FIXS window (run_cosim --gui, #78). Qt Widgets via PySide6.

Three tabs, one per question a user brings to FIXS:

  Run       what to run and running it: a saved setup or a new one, laid out as the
            rows a run is made of (car, track, driver, simulators), Run / Stop,
            and the live log of the whole stack, filterable by component.
  Scenario  the scenario yaml a run reads. Today it opens the file; the editor
            designed in #121 / #142 takes this tab over.
  Machine   whether this computer can run a co-sim: what is installed, the
            Doctor's checks, CARLA setup, and cleaning up after a crashed run.

Nothing here decides anything the engine decides. Every action is core.py
turning the form into run_cosim flags, and the command is shown before it runs,
so what the window does can always be done from a terminal - and a user who
outgrows the window already knows the command.
"""
import os
import sys
import threading
import time

from . import prefer_system_icu

prefer_system_icu()                     # before the first PySide6 import - see there

from PySide6.QtCore import QByteArray, QEvent, QObject, Qt, QTimer, QUrl, Signal  # noqa: E402
from PySide6.QtGui import (QColor,  # noqa: E402
                           QDesktopServices, QFont, QFontDatabase,
                           QPainter, QPalette, QPixmap, QTextCharFormat, QTextCursor)
from PySide6.QtWidgets import (QApplication,  # noqa: E402
                               QButtonGroup, QCheckBox, QComboBox, QDialog,
                               QFileDialog, QFormLayout, QFrame, QGridLayout,
                               QScrollArea, QSizePolicy,
                               QHBoxLayout, QHeaderView, QLabel, QLineEdit,
                               QListWidget, QListWidgetItem, QMainWindow,
                               QMessageBox, QPlainTextEdit, QPushButton,
                               QRadioButton, QSplitter, QSplitterHandle, QTabWidget, QTreeWidget,
                               QTreeWidgetItem, QVBoxLayout, QWidget)

from . import carview, core, style  # noqa: E402

NEW_RUN = "__new__"
BROWSE = "__browse__"
# How long a stop request is given to unwind the stack before Stop turns into
# Force stop. The native stack notices within a second and its teardown waits up
# to 5 s per process; CARLA takes longest to let go.
STOP_GRACE_S = 20


# --------------------------------------------------------------------------- #
# Threads -> the UI thread
# --------------------------------------------------------------------------- #
class _Async(QObject):
    """Run a function off the UI thread and hand its result (or exception) to a
    callback on the UI thread. The signal crosses threads as a queued call."""
    _done = Signal(object, object)

    def __init__(self):
        super().__init__()
        self._done.connect(lambda cb, res: cb(res))

    def run(self, fn, cb):
        def work():
            try:
                res = fn()
            except Exception as exc:          # delivered, not raised
                res = exc
            self._done.emit(cb, res)
        threading.Thread(target=work, daemon=True).start()


class _Pipe(QObject):
    """A Runner's callbacks, re-emitted on the UI thread."""
    line = Signal(str)
    exited = Signal(int)


def _mono():
    f = QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont)
    f.setStyleHint(QFont.StyleHint.Monospace)
    return f


def _dark(widget):
    return widget.palette().color(QPalette.ColorRole.Window).lightness() < 128


def _open_path(path):
    if path:
        QDesktopServices.openUrl(QUrl.fromLocalFile(path))


# --------------------------------------------------------------------------- #
# Log view
# --------------------------------------------------------------------------- #
class LogView(QWidget):
    """The stack's output, coloured by who printed it and filterable to one
    component or to problems only. Lines arrive in bursts, so they are buffered
    and drawn a few times a second rather than one repaint per line."""

    FILTERS = ["Everything", *core.STREAMS, "Problems only"]

    def __init__(self, parent=None, max_lines=50000):
        super().__init__(parent)
        self.entries = []                # (stream, level, text)
        self.pending = []
        self.last_tag = None
        self.max_lines = max_lines

        self.view = QPlainTextEdit(readOnly=True)
        self.view.setFont(_mono())
        self.view.setMaximumBlockCount(max_lines)
        self.view.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.filter = QComboBox()
        self.filter.addItems(self.FILTERS)
        self.filter.currentIndexChanged.connect(self._redraw)
        self.follow = QCheckBox("Follow", checked=True)
        clear = QPushButton("Clear")
        clear.clicked.connect(self.clear)
        save = QPushButton("Save...")
        save.clicked.connect(self._save)

        bar = QHBoxLayout()
        bar.addWidget(QLabel("Show:"))
        bar.addWidget(self.filter)
        bar.addStretch(1)
        bar.addWidget(self.follow)
        bar.addWidget(clear)
        bar.addWidget(save)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addLayout(bar)
        lay.addWidget(self.view)

        self._formats = self._make_formats()
        self._timer = QTimer(self, interval=100)
        self._timer.timeout.connect(self._flush)
        self._timer.start()

    def _make_formats(self):
        dark = _dark(self)
        colors = ({"FIXS": "#82aaff", "SUMO": "#8bd17c", "TrafficLayer": "#c792ea",
                   "Bridge": "#5fd7d7", "App": "#ffcb6b", "problem": "#ff6b6b",
                   "warning": "#ffb74d", "note": "#9aa5b1"} if dark else
                  {"FIXS": "#1f4e9e", "SUMO": "#2e7d32", "TrafficLayer": "#6a1b9a",
                   "Bridge": "#00838f", "App": "#8d4e00", "problem": "#c62828",
                   "warning": "#a15c00", "note": "#5f6b7a"})
        fmts = {}
        for key, color in colors.items():
            f = QTextCharFormat()
            f.setForeground(QColor(color))
            if key == "problem":
                f.setFontWeight(QFont.Weight.Bold)
            fmts[key] = f
        fmts[None] = QTextCharFormat()
        return fmts

    def add(self, text, note=False):
        tag = core.tag_of(text, self.last_tag)
        self.last_tag = tag
        entry = ("note" if note else core.stream_of(tag),
                 None if note else core.level_of(text), text)
        self.entries.append(entry)
        if len(self.entries) > self.max_lines:
            del self.entries[: len(self.entries) - self.max_lines]
        self.pending.append(entry)

    def note(self, text):
        """A line from the window itself (what it ran, how it ended)."""
        self.add(text, note=True)

    def clear(self):
        self.entries, self.pending, self.last_tag = [], [], None
        self.view.clear()

    def text(self):
        return "\n".join(t for _s, _l, t in self.entries)

    def _shown(self, entry):
        which = self.filter.currentText()
        stream, level, _t = entry
        if which == "Everything" or stream == "note":
            return True
        if which == "Problems only":
            return level == "problem"
        return stream == which

    def _flush(self):
        if not self.pending:
            return
        batch, self.pending = self.pending, []
        self._write([e for e in batch if self._shown(e)])

    def _redraw(self):
        self.pending = []
        self.view.clear()
        self._write([e for e in self.entries if self._shown(e)])

    def _write(self, entries):
        if not entries:
            return
        bar = self.view.verticalScrollBar()
        at_end = bar.value() >= bar.maximum() - 2
        cur = QTextCursor(self.view.document())
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.beginEditBlock()
        for stream, level, text in entries:
            if not self.view.document().isEmpty():
                cur.insertBlock()
            cur.insertText(text, self._formats.get(level or stream,
                                                   self._formats[None]))
        cur.endEditBlock()
        if self.follow.isChecked() or at_end:
            bar.setValue(bar.maximum())

    def _save(self):
        path, _ = QFileDialog.getSaveFileName(self, "Save log", "fixs_run.log",
                                              "Log files (*.log *.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.text() + "\n")


# --------------------------------------------------------------------------- #
# Run tab
# --------------------------------------------------------------------------- #
class Card(QFrame):
    """A rounded panel with a caption, used for the car and track on the Run tab."""

    def __init__(self, title, parent=None):
        super().__init__(parent)
        self.setObjectName("card")
        self.setFrameShape(QFrame.Shape.StyledPanel)
        self.setStyleSheet("QFrame#card { border: 1px solid palette(mid); border-radius: 8px; }")
        self.body = QVBoxLayout(self)
        self.body.setContentsMargins(14, 10, 14, 12)
        self.body.setSpacing(6)
        self.body.addWidget(style.caption(title.upper()))


class _GripHandle(QSplitterHandle):
    """A splitter handle drawn as a thin line, so the divider can be found and dragged."""

    def paintEvent(self, e):
        p = QPainter(self)
        c = style.muted(self)
        c.setAlpha(140 if self.underMouse() else 70)
        p.setPen(c)
        x = self.width() // 2
        p.drawLine(x, 8, x, self.height() - 8)

    def enterEvent(self, e):
        self.update()

    def leaveEvent(self, e):
        self.update()


class _ColumnSplitter(QSplitter):
    def createHandle(self):
        return _GripHandle(self.orientation(), self)


class Picture(QLabel):
    """A picture that keeps its aspect and redraws crisply at the screen's pixel ratio.
    A left click emits clicked while it is enabled."""
    clicked = Signal()

    def __init__(self, w, h, parent=None, fixed=False, clickable=False):
        super().__init__(parent)
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        if fixed:
            self.setFixedSize(w, h)
        else:
            self.setMinimumSize(w, h)
            self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setWordWrap(True)
        self.setStyleSheet("background: palette(base); border-radius: 6px;")
        self.clickable = clickable
        self._image = None
        self._set_cursor()

    def set_clickable(self, on):
        self.clickable = bool(on)
        self._set_cursor()

    def _set_cursor(self):
        on = self.clickable and self.isEnabled()
        self.setCursor(Qt.CursorShape.PointingHandCursor if on else Qt.CursorShape.ArrowCursor)

    def mouseReleaseEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton and self.clickable and self.isEnabled() and self.rect().contains(
                e.position().toPoint()):
            self.clicked.emit()
        super().mouseReleaseEvent(e)

    def changeEvent(self, e):
        super().changeEvent(e)
        if e.type() == QEvent.Type.EnabledChange:
            self._set_cursor()

    def set_image(self, img):
        """A QImage/QPixmap, or None to clear."""
        self._image = img
        self.setText("")
        self._draw()

    def set_message(self, text):
        self._image = None
        self.setPixmap(QPixmap())
        self.setText(style.note(text, self))

    def _draw(self):
        if self._image is None:
            self.setPixmap(QPixmap())
            return
        pm = self._image if isinstance(self._image, QPixmap) else QPixmap.fromImage(self._image)
        dpr = self.devicePixelRatioF()
        pm = pm.scaled(self.size() * dpr, Qt.AspectRatioMode.KeepAspectRatio,
                       Qt.TransformationMode.SmoothTransformation)
        pm.setDevicePixelRatio(dpr)
        self.setPixmap(pm)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self._image is not None:
            self._draw()


class RunTab(QWidget):
    configChanged = Signal(str)          # the scenario yaml the form points at

    def __init__(self, win):
        super().__init__()
        self.win = win
        self.runner = core.Runner(engine=win.engine)
        self.pipe = _Pipe()
        self.pipe.line.connect(self._on_line)
        self.pipe.exited.connect(self._on_exit)
        self.apps, self.maps, self.setups, self.last = [], [], {}, None
        self.vehicles, self.scen, self.sources = [], {}, {}
        self.car = {"ego": None, "ego_color": None}   # picked in the window for this scenario
        self.route_path = None                          # custom ego route file, or None
        self._mapdata, self._map_loading, self._thumbs = {}, set(), {}
        self.baseline = None             # the saved setup's values, when one is open
        self._loading = False
        self._build()
        self._tick = QTimer(self, interval=1000)
        self._tick.timeout.connect(self._update_status)

    # ------------------------------------------------------------------ layout
    def _build(self):
        # Which TestRun: a combo up top; the full list is an optional side panel.
        self.setup_box = style.wide_combo(QComboBox(), 28)
        self.setup_box.currentIndexChanged.connect(self._on_setup_box)
        new_btn = QPushButton("New TestRun")
        new_btn.setToolTip("Start a new TestRun; it is saved under a new name when it runs")
        new_btn.clicked.connect(lambda: self.setup_list.setCurrentRow(0))
        self.list_btn = QPushButton("All TestRuns")
        self.list_btn.setCheckable(True)
        self.list_btn.setToolTip("Show every saved TestRun in a list beside the form")
        self.list_btn.toggled.connect(self._show_list)
        self.run_btn = QPushButton("▶  Run")
        self.run_btn.setDefault(True)
        self.run_btn.setMinimumWidth(120)
        f = self.run_btn.font()
        f.setWeight(QFont.Weight.DemiBold)
        self.run_btn.setFont(f)
        self.run_btn.setStyleSheet(
            f"QPushButton {{ background: {style.accent(self).name()}; color: white; border-radius: 6px;"
            " padding: 6px 18px; } QPushButton:disabled { background: palette(mid); }")
        self.run_btn.clicked.connect(self.start)
        self.stop_btn = QPushButton("■  Stop", enabled=False)
        self.stop_btn.setMinimumWidth(110)
        self.stop_btn.clicked.connect(self.stop)
        self.status = QLabel("Ready.")
        top = QHBoxLayout()
        top.addWidget(style.caption("TESTRUN"))
        top.addWidget(self.setup_box, 3)
        top.addWidget(new_btn)
        top.addWidget(self.list_btn)
        top.addSpacing(18)
        top.addWidget(self.status, 2)
        top.addWidget(self.run_btn)
        top.addWidget(self.stop_btn)
        self.setup_note = style.help_label("")

        self.setup_list = QListWidget()
        self.setup_list.currentItemChanged.connect(self._on_setup_picked)
        refresh = QPushButton("Refresh")
        refresh.clicked.connect(lambda: self.reload(select=self._current_setup()))
        self.list_panel = QWidget()
        ll = QVBoxLayout(self.list_panel)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.addWidget(style.caption("SAVED TESTRUNS"))
        ll.addWidget(self.setup_list, 1)
        ll.addWidget(refresh)
        self.list_panel.setMinimumWidth(220)
        self.list_panel.setVisible(False)

        # What to run
        self.app_box = style.wide_combo(QComboBox())
        self.app_box.currentIndexChanged.connect(self._on_app_changed)
        self.map_box = style.wide_combo(QComboBox(editable=True), 16)
        self.map_box.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.map_box.currentTextChanged.connect(self._on_map_changed)
        self.map_info = style.help_label("")
        self.config_box = style.wide_combo(QComboBox())
        self.config_box.activated.connect(self._on_config_activated)
        self.config_box.currentIndexChanged.connect(self._changed)
        self.sumo_gui = QCheckBox("Show the SUMO window")
        self.sumo_only = QCheckBox("Traffic only (no CARLA)")
        self.fast = QCheckBox("As fast as possible (not real time)")
        self.log_file = QCheckBox("Also save the log under RealSim_tmp/")
        self.engine_box = QComboBox()
        for text, data in (("as the scenario says", None),
                           ("py - Python VirEnvCore", "py"),
                           ("cpp - VirCarlaEnv.exe", "cpp")):
            self.engine_box.addItem(text, data)
        self.app_args = QLineEdit()
        for w in (self.sumo_gui, self.sumo_only, self.fast, self.log_file):
            w.toggled.connect(self._changed)
        self.engine_box.currentIndexChanged.connect(self._changed)
        self.app_args.textChanged.connect(self._changed)

        # Car row: the picture opens the car picker
        self.car_thumb = Picture(288, 172, fixed=True, clickable=True)
        self.car_thumb.setToolTip("Click to change the car, its paint and plate")
        self.car_thumb.clicked.connect(self._pick_car)
        self.car_text = QLabel(wordWrap=True)
        self.car_btn = QPushButton("Change car…")
        self.car_btn.clicked.connect(self._pick_car)
        car_info = QVBoxLayout()
        car_info.setContentsMargins(0, 0, 0, 0)
        car_info.addWidget(self.car_text)
        car_info.addStretch(1)
        car_info.addWidget(self.car_btn, 0, Qt.AlignmentFlag.AlignLeft)
        self.car_row = QWidget()
        cr = QHBoxLayout(self.car_row)
        cr.setContentsMargins(0, 0, 0, 0)
        cr.setSpacing(12)
        cr.addWidget(self.car_thumb, 0, Qt.AlignmentFlag.AlignTop)
        cr.addLayout(car_info, 1)

        # Track: the right-hand column, the map as tall as the form
        self.track_card = Card("Track")
        self.track_card.body.addWidget(self.map_box)
        from .mapview import MapPreview
        self.track_thumb = MapPreview()           # click opens the map; scroll zooms, drag pans
        self.track_thumb.setMinimumHeight(220)
        self.track_thumb.setToolTip("Click to open the map and the route editor. "
                                    "Scroll zooms, drag pans, Shift+scroll turns it.")
        self.track_thumb.openRequested.connect(lambda: self._open_map("track"))
        self.track_card.body.addWidget(self.track_thumb, 1)
        self.track_card.body.addWidget(self.map_info)
        self._build_track_extras()

        # Rows
        self.driver_text = QLabel(wordWrap=True)
        self.sims_text = QLabel(wordWrap=True)
        self.carla_text = QLabel(wordWrap=True)
        sims_btn = QPushButton("Scenario tab ›")
        sims_btn.setToolTip("See and edit how the simulators are connected")
        sims_btn.clicked.connect(lambda: self.win.tabs.setCurrentWidget(self.win.scenario_tab))
        machine_btn = QPushButton("Machine tab ›")
        machine_btn.setToolTip("Change which CARLA this computer uses")
        machine_btn.clicked.connect(lambda: self.win.tabs.setCurrentWidget(self.win.machine_tab))
        self.rows = QGridLayout()
        self.rows.setHorizontalSpacing(14)
        self.rows.setVerticalSpacing(8)
        self.rows.setColumnStretch(1, 1)
        self._nrows = 0
        self._row("CAR", self.car_row)
        self._row("CONTROLLER", self.app_box)
        self._row("SCENARIO", self.config_box)
        self._row("DRIVER", self.driver_text)
        self._row("SIMULATORS", self.sims_text, sims_btn)
        self._row("CARLA", self.carla_text, machine_btn)

        # Advanced: options, engine, arguments, the command
        opts = QGridLayout()
        opts.addWidget(self.sumo_gui, 0, 0)
        opts.addWidget(self.sumo_only, 0, 1)
        opts.addWidget(self.fast, 1, 0)
        opts.addWidget(self.log_file, 1, 1)
        self.command = QPlainTextEdit(readOnly=True)
        self.command.setFont(_mono())
        self.command.setFixedHeight(self.command.fontMetrics().lineSpacing() * 3 + 14)
        copy = QPushButton("Copy")
        copy.clicked.connect(lambda: QApplication.clipboard().setText(self.command.toPlainText()))
        logs = QPushButton("Open RealSim_tmp")
        logs.clicked.connect(lambda: _open_path(
            os.path.join(core.engine_cwd(self.win.engine), "RealSim_tmp")))
        cmdbtns = QVBoxLayout()
        cmdbtns.addWidget(copy)
        cmdbtns.addWidget(logs)
        cmdbtns.addStretch(1)
        cmdrow = QHBoxLayout()
        cmdrow.addWidget(self.command, 1)
        cmdrow.addLayout(cmdbtns)
        adv = QFormLayout()
        adv.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        adv.addRow("Options:", opts)
        adv.addRow("Bridge engine:", self.engine_box)
        adv.addRow("App arguments:", self.app_args)
        adv.addRow("Command:", cmdrow)
        # Shown or hidden, never disabled: a checkable QGroupBox would disable what it holds.
        self.adv_toggle = QPushButton("▸  Options and command")
        self.adv_toggle.setCheckable(True)
        self.adv_toggle.setFlat(True)
        self.adv_toggle.setStyleSheet("text-align: left; padding: 4px 0;")
        self.adv_body = QWidget()
        self.adv_body.setLayout(adv)
        self.adv_body.setVisible(False)
        self.adv_toggle.toggled.connect(self._show_advanced)

        form = QWidget()
        fl = QVBoxLayout(form)
        fl.setContentsMargins(0, 0, 6, 0)
        fl.addWidget(self.setup_note)
        fl.addLayout(self.rows)
        fl.addWidget(self.adv_toggle)
        fl.addWidget(self.adv_body)
        fl.addStretch(1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidget(form)

        # Left: the rows over the log; right: the track, full height.
        self.form = form
        self.form_scroll = scroll
        self.log = LogView()
        self.split = QSplitter(Qt.Orientation.Vertical)
        self.split.addWidget(scroll)
        self.split.addWidget(self.log)
        self.split.setStretchFactor(0, 0)
        self.split.setStretchFactor(1, 1)
        self.split.setChildrenCollapsible(False)
        self.track_card.setMinimumWidth(340)
        body = _ColumnSplitter(Qt.Orientation.Horizontal)
        body.addWidget(self.list_panel)
        body.addWidget(self.split)
        body.addWidget(self.track_card)
        body.setStretchFactor(0, 0)
        body.setStretchFactor(1, 11)
        body.setStretchFactor(2, 9)
        body.setChildrenCollapsible(False)
        body.setHandleWidth(9)
        body.handle(2).setCursor(Qt.CursorShape.SplitHCursor)
        body.handle(2).setToolTip("Drag to give the rows or the map more room")
        self._col_timer = QTimer(self, singleShot=True, interval=400)
        self._col_timer.timeout.connect(self._save_columns)
        self._col_timer.timeout.connect(self._fit_log)
        body.splitterMoved.connect(lambda *_: self._col_timer.start())
        self.body_split = body
        self._sized = False
        lay = QVBoxLayout(self)
        lay.addLayout(top)
        lay.addWidget(body, 1)
        self.list_btn.setChecked(bool(core.ui_pref("setups_panel", False)))

    def showEvent(self, e):
        super().showEvent(e)
        if not self._sized:
            self._sized = True
            self._restore_columns()
            QTimer.singleShot(0, self._fit_log)

    def _restore_columns(self):
        """Put the rows/map divider back where it was last dragged."""
        share = core.ui_pref("map_share")
        if not isinstance(share, (int, float)) or not 0.2 <= share <= 0.8:
            return
        sizes = self.body_split.sizes()
        both = sizes[1] + sizes[2]
        if both > 0:
            self.body_split.setSizes([sizes[0], round(both * (1 - share)), round(both * share)])

    def _save_columns(self):
        sizes = self.body_split.sizes()
        both = sizes[1] + sizes[2]
        if both > 0:
            core.set_ui_pref("map_share", round(sizes[2] / both, 3))

    def _fit_log(self):
        """The rows get the height they need, the log what is left below them."""
        total = sum(self.split.sizes()) or self.split.height()
        self.form.layout().activate()
        # Wrapped labels make the minimum taller than the size hint.
        need = max(self.form.minimumSizeHint().height(), self.form.sizeHint().height())
        need += 2 * self.form_scroll.frameWidth() + 8
        self.split.setSizes([min(need, max(total - 120, total // 2)), max(120, total - need)])

    def _build_track_extras(self):
        """Route row and map buttons under the track picture."""
        self.route_text = QLabel(wordWrap=True)
        self.track_btn = QPushButton("Open map…")
        self.track_btn.setToolTip("See the roads, switch to another map of the library")
        self.track_btn.clicked.connect(lambda: self._open_map("track"))
        self.route_btn = QPushButton("Edit route…")
        self.route_btn.setToolTip("Draw the road the ego drives: click where it starts and where it ends")
        self.route_btn.clicked.connect(lambda: self._open_map("route"))
        row = QHBoxLayout()
        row.addWidget(self.track_btn)
        row.addWidget(self.route_btn)
        row.addStretch(1)
        self.track_card.body.addWidget(self.route_text)
        self.track_card.body.addLayout(row)

    def _row(self, title, body, button=None):
        """One row under the cards: caption, content, optional action."""
        r = self._nrows
        self.rows.addWidget(style.caption(title), r, 0, Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
        self.rows.addWidget(body, r, 1)
        if button is not None:
            self.rows.addWidget(button, r, 2, Qt.AlignmentFlag.AlignTop)
        self._nrows += 1

    def _show_list(self, on):
        self.list_panel.setVisible(on)
        core.set_ui_pref("setups_panel", bool(on))

    def _show_advanced(self, on):
        self.adv_body.setVisible(on)
        self.adv_toggle.setText(("▾" if on else "▸") + "  Options and command")
        if self._sized:
            QTimer.singleShot(0, self._fit_log)

    # ------------------------------------------------------------------ data
    def reload(self, select=None):
        """Re-read setups, apps, maps and cars from the engine (--list queries)."""
        self.status.setText("Loading setups, applications and maps …")
        engine = self.win.engine
        q = self.win.backend

        def fetch():
            try:
                vehicles = q.list_vehicles(engine=engine)
            except Exception:
                vehicles = {"vehicles": []}
            return (q.list_setups(engine=engine), q.list_apps(engine=engine),
                    q.list_maps(engine=engine), vehicles)
        self.win.run_async(fetch, lambda res: self._loaded(res, select))

    def _current_setup(self):
        it = self.setup_list.currentItem()
        name = it.data(Qt.ItemDataRole.UserRole) if it else None
        return None if name == NEW_RUN else name

    def _loaded(self, res, select):
        if isinstance(res, Exception):
            self.status.setText("Could not read setups - see the log.")
            self.log.note(f"[gui] listing failed: {res}")
            return
        setups, apps, maps, vehicles = res
        self.vehicles = vehicles.get("vehicles", [])
        self.apps = apps.get("apps", [])
        self.maps = maps.get("maps", [])
        self.setups = {s["name"]: s for s in setups.get("setups", [])}
        self.last = setups.get("last")
        self._loading = True
        self.app_box.clear()
        self.app_box.addItem("None - SUMO drives the ego, nothing else runs", "")
        for a in self.apps:
            script = (a.get("launch") or "").split(" ")[0]
            self.app_box.addItem(f"{a['title']}" + (f"  ·  {script}" if script else ""), a["id"])
            self.app_box.setItemData(self.app_box.count() - 1,
                                     f"{a['title']}\nid: {a['id']}\nruns: {a.get('launch') or 'nothing'}"
                                     + (f"\nmaps: {', '.join(a.get('maps') or [])}" if a.get("maps") else ""),
                                     Qt.ItemDataRole.ToolTipRole)
        self.setup_list.clear()
        self.setup_box.clear()
        item = QListWidgetItem("+ New TestRun")
        item.setData(Qt.ItemDataRole.UserRole, NEW_RUN)
        self.setup_list.addItem(item)
        self.setup_box.addItem("New TestRun (not saved yet)", NEW_RUN)
        want = select or self.last
        chosen = item
        for name, s in self.setups.items():
            label = name + ("   - last run" if name == self.last else "")
            it = QListWidgetItem(label)
            it.setData(Qt.ItemDataRole.UserRole, name)
            it.setToolTip(s.get("summary") or "")
            self.setup_list.addItem(it)
            self.setup_box.addItem(label, name)
            self.setup_box.setItemData(self.setup_box.count() - 1, s.get("summary") or "",
                                       Qt.ItemDataRole.ToolTipRole)
            if name == want:
                chosen = it
        self.setup_list.setCurrentItem(chosen)
        self._loading = False
        self._on_setup_picked(chosen)
        if not self.runner.running:
            self.status.setText("Ready.")

    def _on_setup_box(self, i):
        if self._loading or i < 0:
            return
        name = self.setup_box.itemData(i)
        for j in range(self.setup_list.count()):
            if self.setup_list.item(j).data(Qt.ItemDataRole.UserRole) == name:
                self.setup_list.setCurrentRow(j)
                return

    def _app(self, app_id=None):
        app_id = self.app_box.currentData() if app_id is None else app_id
        return next((a for a in self.apps if a["id"] == app_id), None)

    # ------------------------------------------------------------------ form
    def _set_combo(self, box, data):
        i = box.findData(data)
        if i >= 0:
            box.setCurrentIndex(i)
        return i >= 0

    def _fill_maps(self, app):
        current = self.map_box.currentText()
        self.map_box.blockSignals(True)
        self.map_box.clear()
        declared = (app or {}).get("maps") or []
        for m in declared:
            self.map_box.addItem(m)
        known = [m["name"] for m in self.maps if m["name"] not in declared]
        if declared and known:
            self.map_box.insertSeparator(self.map_box.count())
        for name in known:
            self.map_box.addItem(name)
        self.map_box.setEditText(current)
        self.map_box.blockSignals(False)

    def _fill_configs(self, app, keep=None, default_first=True):
        self.config_box.blockSignals(True)
        self.config_box.clear()
        self.config_box.addItem("Automatic - generated for the map", None)
        for c in (app or {}).get("configs") or []:
            self.sources[c["staged"]] = c["source"]
            self.config_box.addItem(c["title"], c["staged"])
            self.config_box.setItemData(self.config_box.count() - 1,
                                        f"{c['title']}\n{c['source']}\nstaged at {c['staged']}",
                                        Qt.ItemDataRole.ToolTipRole)
        if keep and self.config_box.findData(keep) < 0:
            self.config_box.addItem(os.path.basename(keep), keep)
        self.config_box.addItem("Other yaml file…", BROWSE)
        # A saved setup keeps its yaml; a new run starts on the app's first declared
        # scenario and only falls back to a generated one for an app that declares none.
        if keep:
            index = self.config_box.findData(keep)
        else:
            index = 1 if default_first and (app or {}).get("configs") else 0
        self.config_box.setCurrentIndex(max(0, index))
        self.config_box.blockSignals(False)

    def _on_setup_picked(self, item, _prev=None):
        if self._loading or item is None:
            return
        name = item.data(Qt.ItemDataRole.UserRole)
        self._loading = True
        i = self.setup_box.findData(name)
        if i >= 0:
            self.setup_box.setCurrentIndex(i)
        if name == NEW_RUN:
            self.baseline = None
            self.setup_note.setText("A new TestRun: pick the map, controller and scenario below. "
                                    "It is saved under a new name when it runs.")
            app = self.apps[0] if self.apps else None
            self._set_combo(self.app_box, app["id"] if app else "")
            self._fill_maps(app)
            self.map_box.setEditText(((app or {}).get("maps") or [""])[0])
            self._fill_configs(app)
            self.sumo_gui.setChecked(True)
        else:
            s = self.setups[name]
            self.baseline = self._baseline(name, s)
            self.setup_note.setText("Changes you run are saved into this TestRun.")
            if not self._set_combo(self.app_box, self.baseline["app"]):
                self.app_box.setCurrentIndex(0)
            app = self._app()
            self._fill_maps(app)
            self.map_box.setEditText(self.baseline["map"])
            self._fill_configs(app, keep=self.baseline["config"], default_first=False)
            self.sumo_gui.setChecked(self.baseline["sumo_gui"])
        for w in (self.sumo_only, self.fast, self.log_file):
            w.setChecked(False)
        self.engine_box.setCurrentIndex(0)
        self.app_args.clear()
        self._loading = False
        self._on_map_changed(self.map_box.currentText())
        self._sync_app_args()
        self._changed()

    def _baseline(self, name, s):
        return {"name": name, "app": s.get("app") or "",
                "map": s.get("map") or "", "config": s.get("config"),
                "sumo_gui": bool(s.get("sumo_gui", True)),
                "ego": s.get("ego"), "ego_color": s.get("ego_color"), "plate": s.get("ego_plate"),
                "ego_route": s.get("ego_route")}

    def _on_app_changed(self):
        """A new controller keeps the map when it lists it (or lists none) and the scenario
        when it offers the same yaml; only what it cannot use is replaced."""
        if self._loading:
            return
        app = self._app()
        keep_map = self.map_box.currentText().strip()
        src = os.path.basename(self.sources.get(self._config() or "", "") or "")
        declared = (app or {}).get("maps") or []
        self._loading = True
        self._fill_maps(app)
        self.map_box.setEditText(keep_map if (not declared or keep_map in declared) and keep_map
                                 else (declared or [""])[0])
        same = next((c["staged"] for c in (app or {}).get("configs") or []
                     if src and os.path.basename(c["source"]) == src), None)
        self._fill_configs(app, keep=same)
        self._loading = False
        self._on_map_changed(self.map_box.currentText(), switch=False)
        self._sync_app_args()
        self._changed()

    def _switch_for_map(self, name):
        """If the controller does not list map `name`, switch to one that does."""
        app = self._app()
        declared = (app or {}).get("maps") or []
        if not app or not declared or name in declared:
            return None
        script = (app.get("launch") or "").split(" ")[0]
        fits = [a for a in self.apps if name in (a.get("maps") or [])]
        if not fits:
            return f"No controller lists {name}; {app['title']} may not work on it."
        pick = next((a for a in fits if (a.get("launch") or "").split(" ")[0] == script), fits[0])
        self._loading = True
        self._set_combo(self.app_box, pick["id"])
        self._loading = False
        self._on_app_changed()
        return f"Switched the controller to {pick['title']}, which lists {name}."

    def _sync_app_args(self):
        app = self._app()
        launch = (app or {}).get("launch")
        self.app_args.setEnabled(bool(launch))
        self.app_args.setPlaceholderText(
            f"passed to the app as COSIM_APP_ARGS  (it starts: {launch})" if launch
            else "this application starts no program of its own")

    def _on_map_changed(self, text, switch=True):
        m = next((m for m in self.maps if m["name"] == text.strip()), None)
        if switch and not self._loading and (m or text.strip() in sum(
                [a.get("maps") or [] for a in self.apps], [])):
            said = self._switch_for_map(text.strip())
            if said:
                self.setup_note.setText(said)
        if not text.strip():
            info = "Type a map name, or pick one."
        elif m is None:
            info = "Not on this machine yet - the run looks it up in the map library."
        else:
            bits = [w for w, on in (("cooked into this CARLA", m.get("cooked")),
                                    ("downloaded", m.get("cached")),
                                    ("in the map library", m.get("library"))) if on]
            title = m.get("title") or ""
            said = ", ".join(bits)
            info = (f"<b>{title}</b><br>" if title else "") + style.note(said[:1].upper() + said[1:], self)
        self.map_info.setText(info)
        self._changed()

    def _on_config_activated(self, index):
        if self.config_box.itemData(index) != BROWSE:
            return
        path, _ = QFileDialog.getOpenFileName(self, "Scenario yaml", "",
                                              "Scenario yaml (*.yaml *.yml)")
        if not path:
            self.config_box.setCurrentIndex(0)
            return
        path = os.path.normpath(path)
        i = self.config_box.findData(path)
        if i < 0:
            self.config_box.insertItem(self.config_box.count() - 1,
                                       os.path.basename(path), path)
            i = self.config_box.findData(path)
        self.config_box.setCurrentIndex(i)

    def _config(self):
        data = self.config_box.currentData()
        return None if data == BROWSE else data

    def request(self):
        """The form as a RunRequest. With a saved setup open, only what differs
        from it is passed - so an untouched setup runs as `--profile NAME` and
        nothing else, exactly as it would from a terminal."""
        app = self.app_box.currentData() or ""
        map_ = self.map_box.currentText().strip() or None
        config = self._config()
        sumo_gui = self.sumo_gui.isChecked()
        extra = dict(sumo_only=self.sumo_only.isChecked(),
                     engine=self.engine_box.currentData(),
                     fast=self.fast.isChecked(),
                     app_args=(self.app_args.text() if self.app_args.isEnabled()
                               and self.app_args.text().strip() else None),
                     log=self.log_file.isChecked())
        extra.update(self._extra_request())
        b = self.baseline
        ego, color, plate = (self.car["ego"], self.car["ego_color"], self.car.get("plate")) \
            if self.scen.get("ego_blueprint") else (None, None, None)
        if b is None:
            # A new setup shows SUMO's window unless told otherwise, so only the
            # "off" answer needs saying.
            return core.RunRequest(app=app, map=map_, config=config,
                                   sumo_gui=None if sumo_gui else False,
                                   ego=ego, ego_color=color, plate=plate, **extra)
        return core.RunRequest(
            setup=b["name"],
            app=app if app != b["app"] else None,
            map=map_ if (map_ or "") != b["map"] else None,
            config=config if config != b["config"] and config else None,
            sumo_gui=sumo_gui if sumo_gui != b["sumo_gui"] else None,
            ego=ego if ego and ego != b.get("ego") else None,
            ego_color=color if color and color != b.get("ego_color") else None,
            plate=plate if plate and plate != b.get("plate") else None,
            **extra)

    def _extra_request(self):
        """The custom route: passed when new, or when it differs from the saved setup's
        (an empty value clears a saved one)."""
        route, b = self.route_path, self.baseline
        if b is None:
            return {"ego_route": route}
        return {"ego_route": route if route and route != b.get("ego_route") else
                "" if not route and b.get("ego_route") else None}

    def _changed(self, *_):
        if self._loading:
            return
        self._refresh_loadout()
        req = self.request()
        self.command.setPlainText(core.format_command(
            [os.path.basename(self.runner.python), self.win.engine, *req.args()]))
        self.configChanged.emit(self._config() or "")

    def refresh(self):
        """Re-read the scenario yaml and the machine facts (after another tab changed them)."""
        if not self._loading and self.setups is not None:
            self._changed()

    # ------------------------------------------------------------------ loadout
    def _scenario_path(self):
        """The yaml to describe: the staged copy if it exists, else the app's own file."""
        cfg = self._config()
        if cfg and not os.path.isfile(cfg) and os.path.isfile(self.sources.get(cfg, "")):
            return self.sources[cfg]
        return cfg

    def _vehicle(self, bp):
        return next((v for v in self.vehicles if v["id"] == bp), {"id": bp, "title": bp,
                                                                  "stock": True} if bp else None)

    def _refresh_loadout(self):
        cfg = self._config()
        path = self._scenario_path()
        self.scen = core.scenario_summary(path)
        saved = core.car_choice(cfg) if cfg else {}
        b = self.baseline or {}
        self.car = {"ego": saved.get("ego") if saved else b.get("ego"),
                    "ego_color": saved.get("ego_color") if saved else b.get("ego_color"),
                    "plate": saved.get("plate") if saved else b.get("plate")}
        own = self.scen.get("ego_blueprint")
        if not cfg:
            self.car_text.setText(style.note("The scenario is generated for the map on the first run.", self))
            self.car_thumb.set_message("")
        elif self.scen.get("error"):
            self.car_text.setText(f"Could not read the scenario: {self.scen['error']}")
            self.car_thumb.set_message("")
        elif not own:
            self.car_text.setText(style.note("This scenario has no CARLA ego car "
                                             "(SUMO only, or the ego comes from another simulator).", self))
            self.car_thumb.set_message("no CARLA car")
        else:
            v = self._vehicle(self.car["ego"] or own)
            paint = self.car["ego_color"] or self.scen.get("ego_color")
            swatch = (f"<span style='background:rgb({paint});'>&nbsp;&nbsp;&nbsp;&nbsp;</span>&nbsp;"
                      if carview.parse_rgb(paint) else "")
            mark = ("" if self.car["ego"] in (None, own)
                    else "<br>" + style.note("chosen here, instead of the scenario's own", self))
            self.car_text.setText(
                f"<b>{v.get('title') or v['id']}</b>{mark}<br>{carview.subtitle(v)}<br>"
                f"Paint: {swatch}{paint or 'default'}" + self._plate_line())
            img = carview.preview_image(v, carview.parse_rgb(paint), plate=self.car.get("plate")) if v else None
            if img is not None:
                self.car_thumb.set_image(img)
            elif v.get("stock"):
                self.car_thumb.set_message("stock CARLA car - no preview")
            elif carview.can_render(v):
                self.car_thumb.set_message("Drawing the car from the library model …")
                carview.start_render(v, self.win.run_async)
                QTimer.singleShot(1500, self._refresh_car_soon)
            else:
                self.car_thumb.set_message("no preview: the car is downloaded on its first run")
        self.car_btn.setEnabled(bool(own) and not self.runner.running)
        self.car_thumb.set_clickable(self.car_btn.isEnabled())
        self._refresh_track(cfg)
        self.driver_text.setText(self.scen.get("driver") or style.note("-", self))
        self.sims_text.setText(self.scen.get("summary") or style.note("-", self))
        self.carla_text.setText(self.win.carla_summary())
        if self._sized and not self.runner.running:
            QTimer.singleShot(0, self._fit_log)

    def _map_info(self):
        name = self.map_box.currentText().strip()
        return next((m for m in self.maps if m["name"] == name), None)

    def _route(self):
        """The custom route for this scenario, if it was drawn on the current map."""
        if not self.route_path:
            return None
        try:
            from . import routing
            r = routing.EgoRoute.load(self.route_path)
        except Exception:
            return None
        m = self._map_info()
        return r if m and r.map == m["name"] else None

    def _refresh_track(self, cfg):
        from . import mapview
        saved = core.route_choice(cfg) if cfg else None
        b = self.baseline or {}
        self.route_path = saved if saved else b.get("ego_route")
        m = self._map_info()
        app = self._app() or {}
        route = self._route()
        if self.route_path and route is None:
            self.route_path = None
        editable = bool(app.get("custom_route"))
        if route is not None:
            self.route_text.setText(f"Route: <b>your own</b> - {route.summary()}")
        elif editable:
            self.route_text.setText("Route: <b>the app's own</b> " + style.note("(dashed). Edit route draws your own.", self))
        else:
            self.route_text.setText("Route: <b>the app's own</b> " + style.note("(dashed). This app does not take a custom route.", self))
        self.track_btn.setEnabled(bool(self.maps) and not self.runner.running)
        self.route_btn.setEnabled(bool(m and m.get("net")) and editable and not self.runner.running)
        self.route_btn.setToolTip("Draw the road the ego drives" if editable else
                                  "This application drives its own route; it does not take a custom one")
        if not m:
            self.track_thumb.set_message("Pick a map")
            return
        if not mapview.has_files(m):
            self.track_thumb.set_message(f"{m.get('title') or m['name']}\n{mapview.map_status(m)}"
                                         "\n(Open map… can download its road files)")
            return
        data = self._mapdata.get(m["name"])
        if data is None:
            self.track_thumb.set_message("Loading the map …")
            self._load_map(m)
            return
        if isinstance(data, Exception):
            self.track_thumb.set_message(f"Could not read the map files: {data}")
            return
        key = (m["name"], app.get("id"))
        if key not in self._thumbs:
            try:
                self._thumbs[key] = mapview.app_route_for(app, m)
            except Exception:
                self._thumbs[key] = None
        self.track_thumb.set_map(data, route, self._thumbs[key])

    def _load_map(self, m):
        if m["name"] in self._map_loading:
            return
        self._map_loading.add(m["name"])
        from . import mapview

        def done(res, name=m["name"]):
            self._map_loading.discard(name)
            self._mapdata[name] = res
            if self._map_info() and self._map_info()["name"] == name:
                self._refresh_track(self._config())
        self.win.run_async(lambda: mapview.map_data(m), done)

    def _open_map(self, mode):
        from . import mapview
        m = self._map_info() or (self.maps[0] if self.maps else None)
        if not m:
            return
        app = self._app() or {}
        data = self._mapdata.get(m["name"])
        res = (mapview.open_track if mode == "track" else mapview.edit_route)(
            m, self._route(), parent=self, data=data if not isinstance(data, Exception) else None,
            maps=self.maps, app_path=app.get("path"), route_editable=bool(app.get("custom_route")),
            engine=self.win.engine, run_async=self.win.run_async, data_cache=self._mapdata)
        if res.maps is not None:
            self.maps = list(res.maps)
            self._thumbs.clear()
            self._fill_maps(app)
        if not res.accepted:
            if res.maps is not None:
                self._changed()
            return
        if res.map_name and res.map_name != (m or {}).get("name"):
            self.map_box.setEditText(res.map_name)     # the run follows the map picked in the window
        current = self._route()
        if res.route is None:
            path = None
        elif current is not None and res.route.to_dict() == current.to_dict():
            path = self.route_path
        else:
            path = res.route.save()
        cfg = self._config()
        if cfg:
            core.set_route_choice(cfg, path)
        self.route_path = path
        self._changed()

    def _plate_line(self):
        plate = self.car.get("plate") or {}
        if not plate:
            return ""
        text = plate.get("text") or ("FIXS 01" if plate.get("style") else "own letters")
        style_name = {"generic": "plain", None: "the car's own design"}.get(plate.get("style"), plate.get("style"))
        return f"<br>Plate: {text} ({style_name}) " + style.note("- in CARLA on a car built with a plate part", self)

    def _refresh_car_soon(self):
        """Look again for a picture that was being drawn."""
        if not self._loading and self.car_thumb._image is None:
            self._refresh_loadout()

    def _pick_car(self):
        own = self.scen.get("ego_blueprint")
        if not own or not self.car_btn.isEnabled():
            return
        dlg = carview.CarDialog(self.vehicles, own, self.scen.get("ego_color"),
                                ego=self.car["ego"], color=self.car["ego_color"], plate=self.car.get("plate"),
                                scenario_owner=self.scen.get("ego_owner"),
                                run_async=self.win.run_async, parent=self)
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        ego, color, plate = dlg.result_choice(plate=True)
        core.set_car_choice(self._config(), ego, color, plate)
        self._changed()

    # ------------------------------------------------------------------ running
    def start(self):
        if self.runner.running:
            return
        req = self.request()
        if req.setup is None and not req.map:
            QMessageBox.warning(self, "FIXS", "Pick or type a map to run.")
            return
        try:
            argv = self.runner.start(req.args(), self.pipe.line.emit,
                                     self.pipe.exited.emit)
        except OSError as exc:
            QMessageBox.critical(self, "FIXS", f"Could not start the engine:\n{exc}")
            return
        self.log.note(f"=== {time.strftime('%H:%M:%S')}  {core.format_command(argv)}")
        self._set_running(True)
        self._fit_log()

    def stop(self):
        r = self.runner
        if not r.running:
            return
        if r.stop_requested_at is not None and \
                time.monotonic() - r.stop_requested_at >= STOP_GRACE_S:
            self.log.note("[gui] force-stopping the run and everything it started. "
                          "If anything is left over, use Machine > Clean up.")
            r.kill()
            return
        if r.request_stop():
            self.log.note("[gui] stop requested - the run is shutting its stack down.")
            self.stop_btn.setEnabled(False)
            self.stop_btn.setText("Stopping…")

    def _on_line(self, text):
        self.log.add(text)

    def _on_exit(self, rc):
        stopped = self.runner.stop_requested_at is not None or rc == 130
        verdict = ("stopped" if stopped else "finished" if rc == 0
                   else f"failed (exit {rc})")
        self.log.note(f"=== {time.strftime('%H:%M:%S')}  run {verdict}")
        self._set_running(False)
        self.status.setText(f"Run {verdict}.")
        # A run saves its setup (a new one under a new name), so the list moved.
        self.reload(select=None)

    def _run_widgets(self):
        return [self.run_btn, self.setup_list, self.setup_box, self.app_box, self.map_box,
                self.config_box, self.engine_box, self.app_args, self.sumo_gui,
                self.sumo_only, self.fast, self.log_file, self.car_btn, self.track_btn, self.route_btn]

    def _set_running(self, on):
        for w in self._run_widgets():
            w.setEnabled(not on)
        self.car_thumb.set_clickable(not on and bool(self.scen.get("ego_blueprint")))
        if not on:
            self._sync_app_args()
        self.stop_btn.setEnabled(on)
        self.stop_btn.setText("■  Stop")
        self.win.set_busy(on)
        if on:
            self._tick.start()
            self._update_status()
        else:
            self._tick.stop()

    def _update_status(self):
        r = self.runner
        if not r.running or r.started_at is None:
            return
        secs = int(time.monotonic() - r.started_at)
        clock = f"{secs // 3600:d}:{secs // 60 % 60:02d}:{secs % 60:02d}"
        if r.stop_requested_at is None:
            self.status.setText(f"Running  {clock}")
            return
        waited = time.monotonic() - r.stop_requested_at
        if waited >= STOP_GRACE_S:
            self.stop_btn.setText("Force stop")
            self.stop_btn.setEnabled(True)
            self.status.setText(f"Still stopping after {int(waited)} s - "
                                f"Force stop ends it now.")
        else:
            self.status.setText(f"Stopping …  {int(waited)} s")


# --------------------------------------------------------------------------- #
# Scenario tab
# --------------------------------------------------------------------------- #
class ScenarioTab(QWidget):
    """The scenario yaml the Run tab points at. The editor from #121 / #142 moves
    in here; until then this opens the file in the system's editor."""

    def __init__(self, win):
        super().__init__()
        self.path = ""
        intro = QLabel(
            "<b>Scenario editor - coming next.</b><br>"
            "The form-based editor for the scenario yaml (SimulationSetup, "
            "ApplicationSetup, XilSetup, CarlaSetup ...) will live in this tab "
            "(FIXS issue #142). Until then, open the yaml the Run tab points at in "
            "your editor. A run re-reads it, so saved edits apply to the next run.")
        intro.setWordWrap(True)
        self.label = QLabel()
        self.label.setFont(_mono())
        self.label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.label.setWordWrap(True)
        self.open_btn = QPushButton("Open in editor")
        self.open_btn.clicked.connect(lambda: _open_path(self.path))
        self.folder_btn = QPushButton("Show folder")
        self.folder_btn.clicked.connect(lambda: _open_path(os.path.dirname(self.path)))
        row = QHBoxLayout()
        row.addWidget(self.open_btn)
        row.addWidget(self.folder_btn)
        row.addStretch(1)
        lay = QVBoxLayout(self)
        lay.addWidget(intro)
        lay.addSpacing(12)
        lay.addWidget(QLabel("Scenario yaml of the current Run setup:"))
        lay.addWidget(self.label)
        lay.addLayout(row)
        lay.addStretch(1)
        self.show_path("")

    def show_path(self, path):
        self.path = path
        exists = bool(path) and os.path.isfile(path)
        if not path:
            self.label.setText("(automatic - the run generates one for the map)")
        elif exists:
            self.label.setText(path)
        else:
            self.label.setText(f"{path}\n(not created yet - the first run stages it)")
        self.open_btn.setEnabled(exists)
        self.folder_btn.setEnabled(bool(path) and os.path.isdir(os.path.dirname(path)))


# --------------------------------------------------------------------------- #
# Machine tab
# --------------------------------------------------------------------------- #
MODE_TEXT = {"source": "Source build", "packaged": "Packaged release",
             "client": "No CARLA on this machine"}
STATUS_RANK = {"OK": 0, "WARN": 1, "FAIL": 2}


class MachineRow(QFrame):
    """One part of the machine: a status dot, what it is, what is set, and (when it can be
    changed here) an Edit button that opens its editor under the row."""

    def __init__(self, title, sections=(), editor=None, parent=None):
        super().__init__(parent)
        self.sections = list(sections)
        self.setObjectName("mrow")
        self.setStyleSheet("QFrame#mrow { border-bottom: 1px solid palette(mid); }")
        self.dot = QLabel("●")
        self.dot.setFixedWidth(18)
        self.dot.setToolTip("Not checked yet - press Check this machine")
        self.title = QLabel(f"<b>{title}</b>")
        self.title.setMinimumWidth(130)
        self.value = QLabel(wordWrap=True)
        self.value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.problem = QLabel(wordWrap=True)
        self.problem.setVisible(False)
        self.edit_btn = QPushButton("Edit")
        self.edit_btn.setCheckable(True)
        self.edit_btn.toggled.connect(self.open_editor)
        self.editor = None
        head = QHBoxLayout()
        head.setContentsMargins(0, 0, 0, 0)
        head.addWidget(self.dot, 0, Qt.AlignmentFlag.AlignTop)
        head.addWidget(self.title, 0, Qt.AlignmentFlag.AlignTop)
        texts = QVBoxLayout()
        texts.setSpacing(2)
        texts.addWidget(self.value)
        texts.addWidget(self.problem)
        head.addLayout(texts, 1)
        head.addWidget(self.edit_btn, 0, Qt.AlignmentFlag.AlignTop)
        self.lay = QVBoxLayout(self)
        self.lay.setContentsMargins(4, 8, 4, 10)
        self.lay.addLayout(head)
        self.set_editor(editor)
        self.set_status(None)

    def set_editor(self, editor, label="Edit"):
        """The widget the Edit button opens under the row (None: the row is read-only)."""
        self.editor, self.edit_label = editor, label
        self.edit_btn.setVisible(editor is not None)
        self.edit_btn.setText(label)
        if editor is not None:
            editor.setVisible(False)
            ed = QHBoxLayout()
            ed.setContentsMargins(18 + 6, 6, 0, 0)
            ed.addWidget(editor)
            self.lay.addLayout(ed)

    def open_editor(self, on):
        if self.editor is not None:
            self.editor.setVisible(on)
            self.edit_btn.setText("Close" if on else self.edit_label)
        if self.edit_btn.isChecked() != on:
            self.edit_btn.setChecked(on)

    def set_status(self, status, problems=()):
        color = {"OK": style.ok_color(self), "WARN": style.warn_color(self),
                 "FAIL": style.bad_color(self)}.get(status, style.muted(self))
        self.dot.setStyleSheet(f"color: {color.name()};")
        self.dot.setToolTip({"OK": "All checks passed", "WARN": "Works, with warnings",
                             "FAIL": "A check failed"}.get(status, "Not checked yet - press Check this machine"))
        lines = [f"{label}: {detail}" for label, detail in problems]
        self.problem.setText(style.span("<br>".join(lines), color) if lines else "")
        self.problem.setVisible(bool(lines))


class MachineTab(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.runner = core.Runner(engine=win.engine)
        self.pipe = _Pipe()
        self.pipe.line.connect(lambda t: self.log.add(t))
        self.pipe.exited.connect(self._task_done)
        self.task_name = None
        self.saved = {}                  # what carla.json says, from the last fingerprint
        self.known = {}                  # {mode: {carla_root, ue4_root}} used before or found
        self._filling = False
        self._build()

    # ------------------------------------------------------------------ layout
    def _build(self):
        self.doctor_btn = QPushButton("Check this machine")
        self.doctor_btn.setToolTip("run_cosim --doctor: the checks a run depends on")
        self.doctor_btn.clicked.connect(self.run_doctor)
        self.verdict = QLabel(wordWrap=True)
        self.cleanup_btn = QPushButton("Clean up leftover processes")
        self.cleanup_btn.setToolTip("run_cosim --cleanup: ends SUMO, TrafficLayer, "
                                    "bridges and CARLA left behind by a crashed run")
        self.cleanup_btn.clicked.connect(lambda: self._task("cleanup", ["--cleanup"]))
        top = QHBoxLayout()
        top.addWidget(style.heading("This machine", 2))
        top.addWidget(self.verdict, 1)
        top.addWidget(self.doctor_btn)
        top.addWidget(self.cleanup_btn)

        self.rows = {}
        self.rows_box = QVBoxLayout()
        self.rows_box.setSpacing(0)
        self.add_row("fixs", "FIXS", ["FIXS"])
        self.add_row("carla", "CARLA", ["CARLA", "Peer"], self._carla_editor())
        self.add_row("python", "Python", ["Python"], self._python_editor())
        self.add_row("sumo", "SUMO", ["SUMO"])
        self.add_row("maps", "Maps", ["Maps", "Digital-Twin-Library"])
        from .library import LibraryPanel
        self.library = LibraryPanel(run_async=self.win.run_async, engine=self.win.engine,
                                    check_now=False, heading=False)
        self.library.statusChanged.connect(self._library_status)
        self.rows["maps"].set_editor(self.library, "Map library…")
        self.info = self.rows                   # filled once the machine has been read

        # The full Doctor report, folded away until asked for
        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(["Check", "Status"])
        hdr = self.tree.header()
        hdr.setStretchLastSection(False)
        hdr.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        hdr.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        self.tree.setMinimumHeight(220)
        self.detail = QLabel(wordWrap=True)
        self.detail.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.tree.currentItemChanged.connect(self._show_detail)
        self.report_toggle = QPushButton("▸  Every check")
        self.report_toggle.setCheckable(True)
        self.report_toggle.setFlat(True)
        self.report_toggle.setStyleSheet("text-align: left; padding: 4px 0;")
        self.report = QWidget()
        rl = QVBoxLayout(self.report)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.addWidget(self.tree)
        rl.addWidget(self.detail)
        self.report.setVisible(False)
        self.report_toggle.toggled.connect(self._show_report)

        self.log = LogView(max_lines=5000)
        self.out = QWidget()
        ol = QVBoxLayout(self.out)
        ol.setContentsMargins(0, 8, 0, 0)
        ol.addWidget(style.caption("OUTPUT OF THE LAST TASK"))
        ol.addWidget(self.log, 1)
        self.log.setMinimumHeight(160)
        self.out.setVisible(False)                # shown once a task runs

        page = QWidget()
        pl = QVBoxLayout(page)
        pl.setContentsMargins(4, 4, 10, 4)
        pl.addLayout(top)
        pl.addSpacing(6)
        pl.addLayout(self.rows_box)
        pl.addSpacing(8)
        pl.addWidget(self.report_toggle)
        pl.addWidget(self.report)
        pl.addWidget(self.out)
        pl.addStretch(1)
        page.setMaximumWidth(1000)
        holder = QWidget()
        hl = QHBoxLayout(holder)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.addWidget(page, 1)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setWidget(holder)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(scroll)

    def add_row(self, key, title, sections=(), editor=None):
        row = MachineRow(title, sections, editor)
        self.rows[key] = row
        self.rows_box.addWidget(row)
        return row

    def _carla_editor(self):
        self.mode_group = QButtonGroup(self)
        modes = QHBoxLayout()
        for i, mode in enumerate(("source", "packaged", "client")):
            rb = QRadioButton(MODE_TEXT[mode])
            rb.setProperty("mode", mode)
            self.mode_group.addButton(rb, i)
            modes.addWidget(rb)
        modes.addStretch(1)
        self.mode_group.buttonToggled.connect(self._mode_toggled)
        self.mode_help = style.help_label("")
        self.carla_root = QLineEdit()
        self.ue4_root = QLineEdit()
        for e in (self.carla_root, self.ue4_root):
            e.textEdited.connect(self._edited)
        self.carla_row = self._with_browse(self.carla_root, dir_=True)
        self.ue4_row = self._with_browse(self.ue4_root, dir_=True)
        self.setup_state = QLabel(wordWrap=True)
        self.setup_btn = QPushButton("Save")
        self.setup_btn.setToolTip("Write ~/.fixs/carla.json (run_cosim --setup)")
        self.setup_btn.clicked.connect(self.save_setup)
        self.revert_btn = QPushButton("Revert")
        self.revert_btn.setToolTip("Back to what this machine uses now")
        self.revert_btn.clicked.connect(lambda: self._fill_from(self.saved))
        form = QFormLayout()
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)
        form.addRow("CARLA folder:", self.carla_row)
        form.addRow("Unreal Engine root:", self.ue4_row)
        srow = QHBoxLayout()
        srow.addWidget(self.setup_state, 1)
        srow.addWidget(self.revert_btn)
        srow.addWidget(self.setup_btn)
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addLayout(modes)
        lay.addWidget(self.mode_help)
        lay.addLayout(form)
        lay.addLayout(srow)
        return w

    def _python_editor(self):
        self.env_python = QLineEdit()
        self.env_python.setPlaceholderText("default: the FIXS conda env, if it exists")
        self.env_python.textEdited.connect(self._edited)
        self.python_save = QPushButton("Use this python")
        self.python_save.setToolTip("Save it in ~/.fixs/carla.json; the CARLA paths are kept")
        self.python_save.clicked.connect(self.save_setup)
        self.python_btn = QPushButton("Find it again")
        self.python_btn.setToolTip("run_cosim --update-python: pick the env again, keep the CARLA paths")
        self.python_btn.clicked.connect(lambda: self._task("update-python", ["--update-python"]))
        btns = QHBoxLayout()
        btns.addStretch(1)
        btns.addWidget(self.python_btn)
        btns.addWidget(self.python_save)
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self._with_browse(self.env_python, dir_=False))
        lay.addLayout(btns)
        return w

    def _with_browse(self, edit, dir_):
        btn = QPushButton("Browse…")

        def pick():
            if dir_:
                path = QFileDialog.getExistingDirectory(self, "Select folder", edit.text())
            else:
                path, _ = QFileDialog.getOpenFileName(self, "Select python", edit.text())
            if path:
                edit.setText(os.path.normpath(path))
                self._edited()
        btn.clicked.connect(pick)
        row = QWidget()
        h = QHBoxLayout(row)
        h.setContentsMargins(0, 0, 0, 0)
        h.addWidget(edit, 1)
        h.addWidget(btn)
        return row

    def _library_status(self, st):
        """The Maps row's library line, from the library panel's last check."""
        st = st or {}
        if st.get("can_list"):
            text = style.note(f"Map library: {st.get('repo')} - signed in"
                              + (f" as {st['account']}" if st.get("account") else "")
                              + (f", {st['releases']} maps published" if st.get("releases") else ""), self)
        else:
            text = style.span("Map library not reachable - Map library… shows what is missing.",
                              style.warn_color(self))
        self.rows["maps"].problem.setText(text)
        self.rows["maps"].problem.setVisible(True)

    def _show_report(self, on):
        self.report.setVisible(on)
        self.report_toggle.setText(("▾" if on else "▸") + "  Every check")

    # ------------------------------------------------------------------ CARLA setup
    def _mode(self):
        b = self.mode_group.checkedButton()
        return b.property("mode") if b else None

    def _mode_toggled(self, button, on):
        if not on:
            return
        mode = self._mode()
        if not self._filling:
            # Each mode keeps its own folder, so switching back and forth loses neither.
            known = dict(self.known.get(mode) or {})
            if mode == self.saved.get("mode"):
                known = {"carla_root": self.saved.get("carla_root"), "ue4_root": self.saved.get("ue4_root")}
            self.carla_root.setText(os.path.normpath(known["carla_root"]) if known.get("carla_root") else "")
            if mode == "source":
                src = known.get("ue4_root") or (self.known.get("source") or {}).get("ue4_root")
                self.ue4_root.setText(os.path.normpath(src) if src else self.ue4_root.text())
        self.carla_row.setEnabled(mode in ("source", "packaged"))
        self.ue4_row.setEnabled(mode == "source")
        self.carla_root.setPlaceholderText(
            "the CARLA checkout (has Unreal/CarlaUE4/CarlaUE4.uproject)" if mode == "source" else
            "the unzipped release (has CarlaUE4.exe)" if mode == "packaged" else "")
        self.mode_help.setText({
            "source": "CARLA built from source and run in the Unreal editor. Needed to cook new maps and cars.",
            "packaged": "A CARLA release downloaded from carla.org. Runs maps and cars someone else cooked.",
            "client": "This computer runs traffic and apps only; CARLA runs on another machine (the peer)."
        }.get(mode, ""))
        self._edited()

    def _pending(self):
        """Whether the form differs from what carla.json says."""
        mode = self._mode()
        if not self.saved or mode != self.saved.get("mode"):
            return mode is not None
        norm = lambda p: os.path.normcase(os.path.normpath(p)) if p else ""
        if mode in ("source", "packaged") and norm(self.carla_root.text().strip()) != norm(self.saved.get("carla_root")):
            return True
        if mode == "source" and norm(self.ue4_root.text().strip()) != norm(self.saved.get("ue4_root")):
            return True
        return bool(self.env_python.text().strip()) and \
            norm(self.env_python.text().strip()) != norm(self.saved.get("python"))

    def _edited(self, *_):
        if self._filling:
            return
        pending = self._pending()
        if pending:
            self.setup_state.setText(style.span("Not saved: the window still uses "
                                                + self.win.carla_summary(plain=True) + ".",
                                                style.warn_color(self)))
        else:
            self.setup_state.setText(style.note("In use.", self))
        for b in (self.setup_btn, self.python_save):
            b.setEnabled(pending and not self.runner.running)
        self.revert_btn.setEnabled(pending)

    def _fill_from(self, saved):
        self._filling = True
        for b in self.mode_group.buttons():
            if b.property("mode") == saved.get("mode"):
                b.setChecked(True)
        self.carla_root.setText(os.path.normpath(saved["carla_root"]) if saved.get("carla_root") else "")
        self.ue4_root.setText(os.path.normpath(saved["ue4_root"]) if saved.get("ue4_root") else "")
        self.env_python.setText(saved.get("python") or "")
        self._filling = False
        b = self.mode_group.checkedButton()
        if b is not None:
            self._mode_toggled(b, True)
        self._edited()

    def show_fingerprint(self, fp):
        if isinstance(fp, Exception):
            self.rows["fixs"].value.setText(f"Could not read this machine's setup: {fp}")
            return
        missing = [m for m, ok in (fp.get("modules") or {}).items() if not ok]
        self.rows["fixs"].value.setText(
            f"{fp.get('fixs')}<br>{style.note(fp.get('fixs_root') or '', self)}"
            + (f"<br>{style.note('Application repo: ' + str(fp.get('app_root')), self)}" if fp.get("app_root") else ""))
        carla = self.win.carla_summary()
        if fp.get("carla_mode"):
            carla += "<br>" + style.note(f"Server endpoint {fp.get('carla_host')}:{fp.get('carla_port')}", self)
        others = [f"{MODE_TEXT[m]}: {os.path.normpath(k['carla_root'])}" for m, k in (fp.get("carla_known") or {}).items()
                  if m != fp.get("carla_mode") and m in MODE_TEXT and k.get("carla_root")]
        if others:
            carla += "<br>" + style.note("Also known - " + "; ".join(others), self)
        self.rows["carla"].value.setText(carla)
        self.rows["python"].value.setText(
            f"{fp.get('python')}<br>" + (style.note("carla, traci, yaml, pandas, shapely all import", self) if not missing
                                         else style.span("missing: " + ", ".join(missing), style.bad_color(self))))
        self.rows["sumo"].value.setText(fp.get("sumo") or style.span("not on PATH", style.bad_color(self)))
        if not self.rows["maps"].value.text():
            self.rows["maps"].value.setText(style.note("Check this machine lists the maps and the library.", self))
        edited = bool(self.saved) and self._pending()       # unsaved edits, against the old setup
        self.saved = {"mode": fp.get("carla_mode"), "carla_root": fp.get("carla_root"),
                      "ue4_root": fp.get("ue4_root"), "python": fp.get("python")}
        self.known = dict(fp.get("carla_known") or {})
        if not edited or self.task_name in ("setup", "update-python"):
            self._fill_from(self.saved)
        self._edited()

    # ------------------------------------------------------------------ doctor
    def run_doctor(self):
        self.doctor_btn.setEnabled(False)
        self.verdict.setText(style.note("Checking …", self))
        self.tree.clear()
        engine = self.win.engine
        self.win.run_async(lambda: self.win.backend.doctor(engine=engine),
                           self._doctor_done)

    def _doctor_done(self, rep):
        self.doctor_btn.setEnabled(True)
        if isinstance(rep, Exception):
            self.verdict.setText(style.span("The checks could not run - see the output.", style.bad_color(self)))
            self.out.setVisible(True)
            self.log.note(f"[gui] doctor failed: {rep}")
            return
        colors = {"OK": style.ok_color(self), "WARN": style.warn_color(self), "FAIL": style.bad_color(self)}
        sections, by_sec = {}, {}
        first_problem = None
        for row in rep.get("rows", []):
            by_sec.setdefault(row["section"], []).append(row)
            sec = sections.get(row["section"])
            if sec is None:
                sec = sections[row["section"]] = QTreeWidgetItem([row["section"]])
                f = sec.font(0)
                f.setWeight(QFont.Weight.DemiBold)
                sec.setFont(0, f)
                self.tree.addTopLevelItem(sec)
                sec.setExpanded(True)
            it = QTreeWidgetItem([row["label"], row["status"]])
            it.setForeground(1, colors.get(row["status"], style.muted(self)))
            it.setData(0, Qt.ItemDataRole.UserRole, row["detail"])
            it.setToolTip(0, row["detail"])
            it.setToolTip(1, row["detail"])
            sec.addChild(it)
            if row["status"] != "OK" and first_problem is None:
                first_problem = it
        self.tree.setCurrentItem(first_problem or self.tree.topLevelItem(0))
        for r in self.rows.values():
            got = [x for s in r.sections for x in by_sec.get(s, [])]
            if not got:
                continue
            worst = max((x["status"] for x in got), key=lambda st: STATUS_RANK.get(st, 0))
            r.set_status(worst, [(x["label"], x["detail"]) for x in got if x["status"] != "OK"])
        maps = by_sec.get("Maps", [])
        if maps:
            self.rows["maps"].value.setText(f"{len(maps)} maps ready on this machine: "
                                            + ", ".join(x["label"] for x in maps))
        worst = rep.get("worst")
        self.verdict.setText({"OK": style.span("Ready to run.", style.ok_color(self)),
                              "WARN": style.span("Ready, with warnings.", style.warn_color(self)),
                              "FAIL": style.span("Problems found.", style.bad_color(self))}.get(worst, str(worst)))

    def _show_detail(self, it, _prev=None):
        detail = it.data(0, Qt.ItemDataRole.UserRole) if it else None
        self.detail.setText(f"<b>{it.text(0)}</b> - {detail}" if detail else
                            style.note("Click a check to see its detail.", self))

    # ------------------------------------------------------------------ tasks
    def save_setup(self):
        mode = self._mode()
        if not mode:
            QMessageBox.warning(self, "FIXS", "Choose which CARLA this machine has.")
            return
        args = ["--setup", "--carla-mode", mode]
        if mode in ("source", "packaged"):
            if not self.carla_root.text().strip():
                QMessageBox.warning(self, "FIXS", "Select the CARLA folder.")
                return
            args += ["--carla-root", self.carla_root.text().strip()]
        if mode == "source":
            if not self.ue4_root.text().strip():
                QMessageBox.warning(self, "FIXS", "Select the Unreal Engine root.")
                return
            args += ["--ue4-root", self.ue4_root.text().strip()]
        if self.env_python.text().strip():
            args += ["--env-python", self.env_python.text().strip()]
        self._task("setup", args)

    def _task(self, name, args):
        if self.runner.running:
            return
        if self.win.busy and name in ("cleanup", "setup"):
            QMessageBox.information(self, "FIXS", "A run is in progress. Stop the run first.")
            return
        self.task_name = name
        self.out.setVisible(True)
        argv = self.runner.start(args, self.pipe.line.emit, self.pipe.exited.emit,
                                 stoppable=False)
        self.log.note(f"=== {core.format_command(argv)}")
        for b in (self.setup_btn, self.python_save, self.cleanup_btn, self.python_btn):
            b.setEnabled(False)

    def _task_done(self, rc):
        self.log.note(f"=== {self.task_name} {'done' if rc == 0 else f'failed (exit {rc})'}")
        for b in (self.cleanup_btn, self.python_btn):
            b.setEnabled(True)
        if self.task_name in ("setup", "update-python"):
            if rc != 0:
                self.task_name = None            # keep the form as typed, to fix and retry
                QMessageBox.warning(self, "FIXS", "The setup was not saved - the output "
                                    "below says why. The window keeps using the previous setup.")
            self.win.refresh_fingerprint()
        else:
            self.task_name = None
        self._edited()


# --------------------------------------------------------------------------- #
# Window
# --------------------------------------------------------------------------- #
class MainWindow(QMainWindow):
    machineChanged = Signal()            # carla.json changed: what is installed may differ

    def __init__(self, engine=None, backend=None):
        super().__init__()
        self.engine = engine or core.ENGINE
        self.backend = backend or core
        self.busy = False
        self.fp = {}
        self._async = _Async()
        self.setWindowTitle("FIXS")

        self.header = QLabel("Reading this machine's setup …")
        self.header.setWordWrap(True)
        self.header.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.tabs = QTabWidget()
        self.run_tab = RunTab(self)
        self.scenario_tab = ScenarioTab(self)
        self.machine_tab = MachineTab(self)
        self.tabs.addTab(self.run_tab, "Run")
        self.tabs.addTab(self.scenario_tab, "Scenario")
        self.tabs.addTab(self.machine_tab, "Machine")
        self.run_tab.configChanged.connect(self.scenario_tab.show_path)
        self.machineChanged.connect(lambda: self.run_tab.reload(select=self.run_tab._current_setup()))
        # Coming back to the Run tab re-reads what the other tabs may have changed.
        self.tabs.currentChanged.connect(self._tab_shown)

        central = QWidget()
        lay = QVBoxLayout(central)
        lay.addWidget(self.header)
        lay.addWidget(self.tabs)
        self.setCentralWidget(central)

        self.refresh_fingerprint()
        self.run_tab.reload()

    def run_async(self, fn, cb):
        self._async.run(fn, cb)

    def _tab_shown(self, i):
        w = self.tabs.widget(i)
        if w is self.run_tab:
            self.run_tab.refresh()           # re-read what the other tabs may have changed
        elif w is self.machine_tab and self.machine_tab.library.status is None:
            self.machine_tab.library.check()

    def set_busy(self, on):
        self.busy = on

    def carla_summary(self, plain=False):
        """Which CARLA this machine uses, in words, for the Run and Machine tabs."""
        fp = self.fp or {}
        mode = fp.get("carla_mode")
        if not mode:
            return "not configured yet - set it up in the Machine tab"
        text = MODE_TEXT.get(mode, mode)
        if mode == "client":
            where = f"another computer runs CARLA ({fp.get('carla_host')}:{fp.get('carla_port')})"
            return f"{text}: {where}"
        root = os.path.normpath(fp["carla_root"]) if fp.get("carla_root") else ""
        if plain:
            return f"{text} at {root}" if root else text
        return f"{text}<br>{style.note(root, self)}" if root else text

    def refresh_fingerprint(self):
        engine = self.engine
        self.run_async(lambda: self.backend.version(engine=engine), self._fingerprint)

    def _fingerprint(self, fp):
        before = {k: self.fp.get(k) for k in ("carla_mode", "carla_root", "ue4_root", "python")}
        self.fp = {} if isinstance(fp, Exception) else dict(fp)
        self.machine_tab.show_fingerprint(fp)
        self.machine_tab.task_name = None
        if isinstance(fp, Exception):
            self.header.setText(f"<b>FIXS</b> - could not read this machine's setup: {fp}")
            return
        missing = [m for m, ok in (fp.get("modules") or {}).items() if not ok]
        warn = ("  ·  " + style.span(f"missing python modules: {', '.join(missing)}", style.bad_color(self))
                if missing else "")
        self.header.setText(f"<b>FIXS {fp.get('fixs')}</b> &nbsp;·&nbsp; {fp.get('host')}{warn}")
        self.header.setToolTip(f"Engine: {self.engine}\nCARLA: {self.carla_summary(plain=True)}")
        after = {k: self.fp.get(k) for k in before}
        if any(before.values()) and after != before:
            self.machineChanged.emit()
        self.run_tab.refresh()

    def closeEvent(self, event):
        r = self.run_tab.runner
        if r.running:
            ans = QMessageBox.question(
                self, "FIXS", "A run is in progress. Stop it and quit?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
            if ans != QMessageBox.StandardButton.Yes:
                event.ignore()
                return
            r.request_stop()
            deadline = time.monotonic() + STOP_GRACE_S
            while r.running and time.monotonic() < deadline:
                QApplication.processEvents()
                time.sleep(0.1)
            if r.running:
                r.kill()
        core.set_ui_pref("window", bytes(self.saveGeometry().toHex()).decode())
        event.accept()

    def place(self):
        """Where the window was last closed, else 90 % of the screen, centred."""
        saved = core.ui_pref("window")
        if isinstance(saved, str) and self.restoreGeometry(QByteArray.fromHex(saved.encode())):
            return
        avail = (self.screen() or QApplication.primaryScreen()).availableGeometry()
        w, h = int(avail.width() * 0.9), int(avail.height() * 0.9)
        self.resize(w, h)
        self.move(avail.center().x() - w // 2, avail.center().y() - h // 2)


def main(engine=None, backend=None):
    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setApplicationName("FIXS")
    style.apply(app)
    win = MainWindow(engine=engine, backend=backend)
    win.place()
    win.show()
    return app.exec()
