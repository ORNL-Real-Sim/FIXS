"""
gui/carview.py - the car picker of the FIXS window: pick the ego car, its paint and plate.

Laid out like CarMaker's vehicle data set: a header to choose by (picture, paint,
headline numbers), then one short page per subsystem for the data set you pick. Each
backend keeps its own model of a car, so the pages show the chosen backend's numbers.
"""
import math
import os
import sys

from PySide6.QtCore import QPointF, QRectF, QRegularExpression, QSize, Qt, QTimer, Signal
from PySide6.QtGui import (QColor, QFont, QIcon, QImage, QPainter, QPainterPath, QPen, QPixmap,
                           QRegularExpressionValidator)
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QButtonGroup, QColorDialog,
                               QComboBox, QDialog, QDialogButtonBox, QFrame, QGridLayout,
                               QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget,
                               QListWidgetItem, QPushButton, QScrollArea, QSizePolicy, QSlider,
                               QTabWidget, QToolButton, QToolTip, QVBoxLayout, QWidget)

from . import style

PAGES = ["Powertrain", "Battery & energy", "Brakes & regen", "Tires", "Aero & road load", "Body"]


def vehicles_modules():
    """Carla/vehicles (preview renderer), importable from the window's process."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if here not in sys.path:
        sys.path.insert(0, here)
    import fixs_paths
    fixs_paths.use_carla_modules(here)
    from vehicles import preview
    return preview


def parse_rgb(text):
    try:
        parts = [int(p) for p in str(text).replace(" ", "").split(",")]
        return parts if len(parts) == 3 and all(0 <= p <= 255 for p in parts) else None
    except (TypeError, ValueError):
        return None


def rgb_text(rgb):
    return ",".join(str(int(c)) for c in rgb) if rgb else None


def _qimage(arr):
    h, w = arr.shape[:2]
    if arr.shape[2] == 3:
        return QImage(arr.tobytes(), w, h, 3 * w, QImage.Format.Format_RGB888).copy()
    return QImage(arr.tobytes(), w, h, 4 * w, QImage.Format.Format_RGBA8888).copy()


def preview_image(v, rgb=None, plate=None, frame=None):
    """The vehicle's cached still (or turntable frame `frame`) with `rgb` paint and `plate`
    (None, a text, or {"text", "style"}) as a QImage, or None if none is cached."""
    preview = vehicles_modules()
    if frame is None:
        d = preview.cached(v) if v.get("cached") else None
    else:
        d = (preview.turntable(v) or [None])[0] if v.get("cached") else None
    if not d:
        return None
    return _qimage(preview.compose(d, rgb, plate, frame))


def plate_image(v, plate=None):
    """The car's licence plate for choice `plate` (None: its own) as a QImage, or None."""
    preview = vehicles_modules()
    d = preview.cached(v) if v.get("cached") else None
    arr = preview.plate_image(d, plate) if d else None
    return _qimage(arr) if arr is not None else None


def can_render(v):
    return v.get("cached") and vehicles_modules().can_render(v)


# Renders in flight and their progress, by blueprint id: they outlive a closed dialog, so a
# reopened one picks the progress up instead of starting a second render.
JOBS = {}


def start_render(v, run_async):
    """Render `v`'s still and turntable off the UI thread unless that is running already."""
    bp = v["id"]
    if bp in JOBS:
        return
    job = JOBS[bp] = {"done": 0, "total": vehicles_modules().TURN_FRAMES, "error": None}

    def finished(res):
        if isinstance(res, Exception):
            job["error"] = str(res)
        job["finished"] = True

    run_async(lambda: vehicles_modules().render_all(v, progress=lambda d, t: job.update(done=d, total=t)),
              finished)


def kpis(v):
    """[(label, value, unit)] headline numbers of a vehicle summary."""
    out = []
    if v.get("peak_power"):
        out.append(("Peak power", f"{int(v['peak_power'])}", "kW"))
    if v.get("peak_torque"):
        out.append(("Peak torque", f"{v['peak_torque']:.0f}", "N·m"))
    bat = (v.get("kpis") or {}).get("battery_kwh")
    if bat:
        out.append(("Battery", f"{bat:g}", "kWh"))
    drive = v.get("drive") or ""
    if drive:
        out.append(("Drive", "AWD" if "4w" in drive else drive.replace("_", " "), ""))
    return out


def subtitle(v):
    """One line about a vehicle for lists and the Run tab."""
    if v.get("stock"):
        return "stock CARLA vehicle"
    if not v.get("cached"):
        return "vehicle library · downloaded on its first run"
    bits = [f"{int(v['peak_power'])} kW" if v.get("peak_power") else None,
            "AWD" if "4w" in (v.get("drive") or "") else None,
            f"{v['kpis']['battery_kwh']:g} kWh" if (v.get("kpis") or {}).get("battery_kwh") else None,
            "installed in CARLA" if v.get("installed") else "installed on its first run"]
    return " · ".join(b for b in bits if b)


# --------------------------------------------------------------------------- #
class TorqueChart(QWidget):
    """Combined motor torque against vehicle speed, from a data set's torque curve."""

    def __init__(self, curve, ratio, radius, parent=None):
        super().__init__(parent)
        self.setMouseTracking(True)
        self.setMinimumHeight(200)
        self.setMaximumWidth(620)
        self.k = 2 * math.pi / 60 * float(radius or 0.35) / float(ratio or 1.0) * 3.6   # km/h per rpm
        self.pts = [(float(r) * self.k, float(t)) for r, t in curve]
        self.vmax = max(50.0, math.ceil(max(p[0] for p in self.pts) / 50) * 50)
        self.tmax = max(100.0, math.ceil(max(p[1] for p in self.pts) * 1.15 / 100) * 100)
        self.hover = None

    def _geom(self):
        r = self.rect().adjusted(48, 28, -44, -26)
        return r, (lambda v: r.left() + v / self.vmax * r.width()), \
            (lambda t: r.bottom() - t / self.tmax * r.height())

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r, x, y = self._geom()
        dark = style.is_dark(self)
        ink = style.muted(self)
        grid = QColor("#3a3f47" if dark else "#e5e7eb")
        p.setPen(self.palette().windowText().color())
        p.drawText(r.left(), 16, "Combined motor torque vs vehicle speed")
        for t in range(0, int(self.tmax) + 1, 200):
            p.setPen(grid)
            p.drawLine(QPointF(r.left(), y(t)), QPointF(r.right(), y(t)))
            p.setPen(ink)
            p.drawText(QRectF(0, y(t) - 9, 42, 18), Qt.AlignmentFlag.AlignRight, str(t))
        for v in range(0, int(self.vmax) + 1, 50):
            p.drawText(QRectF(x(v) - 34, r.bottom() + 4, 68, 18), Qt.AlignmentFlag.AlignCenter,
                       f"{v} km/h" if v == self.vmax else str(v))
        path = QPainterPath(QPointF(x(self.pts[0][0]), y(self.pts[0][1])))
        for v, t in self.pts[1:]:
            path.lineTo(x(v), y(t))
        p.setPen(QPen(QColor("#3987e5" if dark else "#2a78d6"), 2))
        p.drawPath(path)
        if self.hover:
            v, t = self.hover
            p.setBrush(QColor("#2a78d6"))
            p.drawEllipse(QPointF(x(v), y(t)), 4, 4)

    def mouseMoveEvent(self, e):
        r, x, _y = self._geom()
        v = (e.position().x() - r.left()) / r.width() * self.vmax
        v = max(self.pts[0][0], min(self.pts[-1][0], v))
        for a, b in zip(self.pts, self.pts[1:]):
            if a[0] <= v <= b[0]:
                f = (v - a[0]) / ((b[0] - a[0]) or 1)
                t = a[1] + f * (b[1] - a[1])
                kw = t * (v / self.k) * 2 * math.pi / 60 / 1000
                self.hover = (v, t)
                QToolTip.showText(e.globalPosition().toPoint(),
                                  f"{v:.0f} km/h · {t:.0f} N·m · {kw:.0f} kW", self)
                break
        self.update()

    def leaveEvent(self, _e):
        self.hover = None
        self.update()


# --------------------------------------------------------------------------- #
def _field_rows(groups):
    """A page body from data-set groups: one box per group, label / value / unit rows."""
    w = QWidget()
    grid = QGridLayout(w)
    grid.setContentsMargins(0, 0, 0, 0)
    grid.setHorizontalSpacing(14)
    col = 0
    row = 0
    for g in groups:
        box = QGroupBox(str(g.get("group", "")))
        lay = QGridLayout(box)
        lay.setColumnStretch(0, 1)
        for i, fld in enumerate(g.get("fields") or []):
            label, value, unit = (list(fld) + ["", "", ""])[:3]
            est = len(fld) > 3 and fld[3] == "estimate"
            lab = QLabel(str(label))
            lab.setWordWrap(True)
            val = QLabel(str(value))
            val.setFrameShape(QFrame.Shape.StyledPanel)
            val.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            val.setMinimumWidth(140)
            mono = QFont("Consolas")
            mono.setStyleHint(QFont.StyleHint.Monospace)
            val.setFont(mono)
            val.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            u = QLabel(str(unit) + ("  <span style='background:#fef9c3;color:#854d0e;"
                                    "font-weight:600'>&nbsp;estimate&nbsp;</span>" if est else ""))
            lay.addWidget(lab, i, 0)
            lay.addWidget(val, i, 1)
            lay.addWidget(u, i, 2)
        lay.setRowStretch(len(g.get("fields") or []), 1)
        grid.addWidget(box, row, col, Qt.AlignmentFlag.AlignTop)
        col += 1
        if col == 2:
            col, row = 0, row + 1
    grid.setRowStretch(row + 1, 1)
    return w


class DataSetView(QWidget):
    """The pages of one data set, as tabs (CarMaker style)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.tabs = QTabWidget()
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self.tabs)
        self.current = PAGES[0]
        self.tabs.currentChanged.connect(
            lambda i: setattr(self, "current", PAGES[i]) if 0 <= i < len(PAGES) else None)

    def show_dataset(self, ds):
        keep = self.current
        self.tabs.blockSignals(True)
        self.tabs.clear()
        pages = (ds or {}).get("pages") or {}
        notes = dict((ds or {}).get("notes") or {})
        for name in PAGES:
            body = QWidget()
            lay = QVBoxLayout(body)
            groups = pages.get(name) or []
            if groups:
                lay.addWidget(_field_rows(groups))
            else:
                msg = style.help_label(notes.get(name) or "Nothing in this data set.")
                lay.addWidget(msg)
            if name == "Powertrain" and ds and ds.get("torque_curve"):
                lay.addWidget(TorqueChart(ds["torque_curve"], ds.get("final_ratio"), ds.get("wheel_radius")))
            lay.addStretch(1)
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setFrameShape(QFrame.Shape.NoFrame)
            scroll.setWidget(body)
            self.tabs.addTab(scroll, name.replace("&", "&&"))      # a bare & is a mnemonic
        self.tabs.blockSignals(False)
        i = PAGES.index(keep) if keep in PAGES else 0
        self.tabs.setCurrentIndex(i)


# --------------------------------------------------------------------------- #
class Swatch(QToolButton):
    def __init__(self, rgb, tip, parent=None):
        super().__init__(parent)
        self.rgb = rgb
        self.setCheckable(True)
        self.setFixedSize(30, 30)
        self.setToolTip(tip)
        self._style()

    def _style(self):
        c = "rgb({},{},{})".format(*self.rgb) if self.rgb else "transparent"
        ring = style.muted(self).name()
        sel = style.accent(self).name()
        self.setStyleSheet(
            f"QToolButton {{ background: {c}; border: 2px solid {ring}; border-radius: 15px; }}"
            f"QToolButton:checked {{ border: 4px solid {sel}; }}")


class Turntable(QLabel):
    """The car picture: drag sideways, scroll, or press the arrow keys to turn the car."""

    turned = Signal(int)
    STEP_PX = 14

    def __init__(self, parent=None):
        super().__init__(parent, alignment=Qt.AlignmentFlag.AlignCenter)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.drag_x = None
        self.can_turn = False

    def set_turnable(self, on):
        self.can_turn = on
        self.setCursor(Qt.CursorShape.OpenHandCursor if on else Qt.CursorShape.ArrowCursor)
        self.setToolTip("Drag sideways to turn the car" if on else "")

    def mousePressEvent(self, e):
        if self.can_turn and e.button() == Qt.MouseButton.LeftButton:
            self.drag_x = e.position().x()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self.drag_x is not None:
            steps = int((e.position().x() - self.drag_x) / self.STEP_PX)
            if steps:
                self.drag_x += steps * self.STEP_PX
                self.turned.emit(steps)
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if self.drag_x is not None:
            self.drag_x = None
            self.setCursor(Qt.CursorShape.OpenHandCursor)
        super().mouseReleaseEvent(e)

    def wheelEvent(self, e):
        if self.can_turn and e.angleDelta().y():
            self.turned.emit(1 if e.angleDelta().y() < 0 else -1)
            return
        super().wheelEvent(e)

    def keyPressEvent(self, e):
        if self.can_turn and e.key() in (Qt.Key.Key_Left, Qt.Key.Key_Right):
            self.turned.emit(-1 if e.key() == Qt.Key.Key_Left else 1)
            return
        super().keyPressEvent(e)


class CarDialog(QDialog):
    """Choose the ego car, paint and plate. result_choice() -> (ego id or None, "R,G,B" or
    None); result_choice(plate=True) adds the plate: None for the car's own, else
    {"text": str or None, "style": PLATE_STYLES key or None} (None style: the car's own design,
    None text: its own characters, or DEFAULT_PLATE_TEXT on a state style). None means
    "the scenario's own"."""

    def __init__(self, vehicles, own_ego, own_color, ego=None, color=None, scenario_owner=None,
                 run_async=None, parent=None, plate=None):
        super().__init__(parent)
        self.setWindowTitle("FIXS - choose the ego car")
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1180, int(avail.width() * 0.9)), min(820, int(avail.height() * 0.88)))
        self.vehicles = [v for v in vehicles]
        self.own_ego, self.own_color = own_ego, parse_rgb(own_color)
        self.pick = ego or own_ego
        self.rgb = parse_rgb(color) or None
        self.color_set = color is not None
        self.run_async = run_async
        self.owner = scenario_owner
        self.plate_text, self.plate_style = vehicles_modules().plate_spec(plate)
        self.frame = 0
        self.turn = None                 # (preview dir, rendered frames, frame count) of the pick
        self.pixmaps = {}
        self.poll = QTimer(self, interval=300)
        self.poll.timeout.connect(self._poll)
        self.warm = QTimer(self, singleShot=True, interval=0)
        self.warm.timeout.connect(self._warm_next)
        self._build()
        self._select(self.pick)

    # ------------------------------------------------------------------ layout
    def _build(self):
        self.list = QListWidget()
        self.list.setIconSize(QSize(112, 58))
        self.list.setMinimumWidth(300)
        self.list.setWordWrap(True)
        self.list.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        for v in self._ordered():
            it = QListWidgetItem(self._list_text(v))
            it.setData(Qt.ItemDataRole.UserRole, v["id"])
            it.setSizeHint(QSize(280, self.fontMetrics().lineSpacing() * 5 + 14))
            it.setToolTip(f"{v.get('title') or v['id']}\n{v['id']}")
            icon = thumbnail(v, self.own_color if v["id"] == self.own_ego else None,
                             QSize(112, 58), self.devicePixelRatioF())
            if icon is not None:
                it.setIcon(QIcon(icon))
            self.list.addItem(it)
        self.list.currentItemChanged.connect(lambda it, _p: it and self._select(it.data(Qt.ItemDataRole.UserRole)))
        left = QVBoxLayout()
        left.addWidget(style.caption("CARS"))
        left.addWidget(self.list, 1)
        left.addWidget(style.help_label("Library cars are installed into CARLA on their first run. "
                                        "Stock cars ship with CARLA."))

        self.picture = Turntable()
        self.picture.setMinimumSize(360, 200)
        self.picture.setWordWrap(True)
        self.picture.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.picture.turned.connect(lambda n: self._turn_to(self.frame + n))
        self.left_btn = QToolButton(arrowType=Qt.ArrowType.LeftArrow, autoRepeat=True)
        self.right_btn = QToolButton(arrowType=Qt.ArrowType.RightArrow, autoRepeat=True)
        self.left_btn.setToolTip("Turn the car")
        self.right_btn.setToolTip("Turn the car")
        self.left_btn.clicked.connect(lambda: self._turn_to(self.frame - 1))
        self.right_btn.clicked.connect(lambda: self._turn_to(self.frame + 1))
        self.angle = QSlider(Qt.Orientation.Horizontal)
        self.angle.setRange(0, vehicles_modules().TURN_FRAMES - 1)
        self.angle.setPageStep(3)
        self.angle.valueChanged.connect(self._turn_to)
        self.turn_note = QLabel()
        self.turn_bar = QWidget()
        turnbar = QHBoxLayout(self.turn_bar)
        turnbar.setContentsMargins(0, 0, 0, 0)
        turnbar.addWidget(self.left_btn)
        turnbar.addWidget(self.angle, 1)
        turnbar.addWidget(self.right_btn)
        turnbar.addWidget(self.turn_note)
        stage = QVBoxLayout()
        stage.addWidget(self.picture, 1)
        stage.addWidget(self.turn_bar)
        self.name = QLabel()
        f = self.name.font()
        f.setPointSizeF(f.pointSizeF() * 1.5)
        f.setBold(True)
        self.name.setFont(f)
        self.name.setWordWrap(True)
        self.ident = QLabel(wordWrap=True)
        self.ident.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.kpi_row = QHBoxLayout()
        self.swatch_row = QHBoxLayout()
        self.swatch_group = QButtonGroup(self)
        self.swatch_group.setExclusive(True)
        self.paint_label = QLabel(wordWrap=True)
        self.plate_edit = QLineEdit()
        self.plate_edit.setMaxLength(vehicles_modules().PLATE_CHARS)
        self.plate_edit.setValidator(QRegularExpressionValidator(QRegularExpression("[A-Za-z0-9 -]*")))
        self.plate_edit.setText(self.plate_text or "")
        self.plate_edit.setFixedWidth(self.fontMetrics().horizontalAdvance("M") * 9)
        self.plate_edit.setToolTip("Up to {} letters, digits, spaces and dashes".format(
            vehicles_modules().PLATE_CHARS))
        self.plate_edit.textEdited.connect(self._plate_typed)
        self.plate_style_box = QComboBox()
        self.plate_style_box.setToolTip("The plate: the car's own, a real state plate with your text, or a plain one")
        self._fill_styles()
        self.plate_style_box.currentIndexChanged.connect(lambda _i: self._plate_changed())
        self._fetching_plates = False
        if self.run_async is not None and len(vehicles_modules().available_styles()) < 2:
            self._fetch_plates()
        self.plate_edit.setPlaceholderText(vehicles_modules().DEFAULT_PLATE_TEXT if self.plate_style
                                           else "its own")
        self.plate_own = QPushButton("Own plate")
        self.plate_own.setAutoDefault(False)
        self.plate_own.setToolTip("The plate the car comes with")
        self.plate_own.clicked.connect(self._own_plate)
        self.plate_pic = QLabel()
        self.plate_note = style.help_label("")
        plate_row = QHBoxLayout()
        plate_row.addWidget(QLabel("Plate"))
        plate_row.addWidget(self.plate_edit)
        plate_row.addWidget(self.plate_style_box)
        plate_row.addWidget(self.plate_own)
        plate_row.addStretch(1)
        self.plate_box = QWidget()
        pl = QVBoxLayout(self.plate_box)
        pl.setContentsMargins(0, 0, 0, 0)
        pl.addLayout(plate_row)
        pl.addWidget(self.plate_pic)
        pl.addWidget(self.plate_note)
        self.plate_timer = QTimer(self, singleShot=True, interval=200)
        self.plate_timer.timeout.connect(self._plate_changed)
        info = QVBoxLayout()
        info.addWidget(self.name)
        info.addWidget(self.ident)
        info.addSpacing(6)
        info.addLayout(self.kpi_row)
        info.addSpacing(8)
        info.addLayout(self.swatch_row)
        info.addWidget(self.paint_label)
        info.addSpacing(8)
        info.addWidget(self.plate_box)
        info.addStretch(1)
        head = QHBoxLayout()
        head.addLayout(stage, 3)
        head.addLayout(info, 2)

        self.ds_box = style.wide_combo(QComboBox(), 20)
        self.ds_box.currentIndexChanged.connect(self._show_ds)
        self.ds_note = QLabel(wordWrap=True)
        dsbar = QHBoxLayout()
        dsbar.addWidget(QLabel("Data set:"))
        dsbar.addWidget(self.ds_box, 2)
        dsbar.addWidget(self.ds_note, 3)
        self.pages = DataSetView()
        self.credit = style.help_label("")

        right = QVBoxLayout()
        right.addLayout(head, 0)
        right.addLayout(dsbar)
        right.addWidget(self.pages, 1)
        right.addWidget(self.credit)

        buttons = QDialogButtonBox()
        self.own_btn = buttons.addButton("Use the scenario's own", QDialogButtonBox.ButtonRole.ResetRole)
        self.own_btn.clicked.connect(self._use_own)
        buttons.addButton(QDialogButtonBox.StandardButton.Cancel)
        ok = buttons.addButton("Use this car", QDialogButtonBox.ButtonRole.AcceptRole)
        ok.setDefault(True)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)

        body = QHBoxLayout()
        body.addLayout(left, 0)
        body.addLayout(right, 1)
        lay = QVBoxLayout(self)
        lay.addLayout(body, 1)
        lay.addWidget(buttons)

    def _ordered(self):
        lib = [v for v in self.vehicles if not v.get("stock")]
        stock = [v for v in self.vehicles if v.get("stock")]
        if self.own_ego and not any(v["id"] == self.own_ego for v in self.vehicles):
            stock.insert(0, {"id": self.own_ego, "title": self.own_ego, "stock": True})
        return lib + stock

    def _list_text(self, v):
        own = "the scenario's own · " if v["id"] == self.own_ego else ""
        return f"{v.get('title') or v['id']}\n{own}{subtitle(v)}"

    def _vehicle(self, bp):
        return next((v for v in self._ordered() if v["id"] == bp), None)

    # ------------------------------------------------------------------ selection
    def _select(self, bp):
        v = self._vehicle(bp) or (self._ordered() or [None])[0]
        if v is None:
            return
        self.pick = v["id"]
        for i in range(self.list.count()):
            it = self.list.item(i)
            if it.data(Qt.ItemDataRole.UserRole) == v["id"] and self.list.currentItem() is not it:
                self.list.blockSignals(True)
                self.list.setCurrentItem(it)
                self.list.blockSignals(False)
        self.name.setText(v.get("title") or v["id"])
        tag = ("stock CARLA" if v.get("stock") else
               "vehicle library" + (" · installed in CARLA" if v.get("installed") else ""))
        self.ident.setText(f"<span style='font-family:Consolas'>{v['id']}</span> &nbsp;·&nbsp; {tag}")
        self._fill_kpis(v)
        self._fill_swatches(v)
        self._fill_plate(v)
        self.ds_box.blockSignals(True)
        self.ds_box.clear()
        for ds in v.get("datasets") or []:
            label = ds.get("title") or ds.get("id")
            if self.owner and ds.get("backend") == self.owner.lower():
                label += "   (this scenario's)"
            self.ds_box.addItem(label, ds)
        want = next((i for i in range(self.ds_box.count())
                     if self.owner and (self.ds_box.itemData(i) or {}).get("backend") == self.owner.lower()), 0)
        self.ds_box.setCurrentIndex(want)
        self.ds_box.blockSignals(False)
        self._show_ds()
        notice = ((v.get("credit") or {}).get("notice") or "").split(". ")[0].strip().rstrip(".")
        lic = (v.get("credit") or {}).get("license")
        self.credit.setText(f"Model licence: {lic or 'see the bundle README'}"
                            + (f". {notice}." if notice else "") if (notice or lic) else "")
        self._refresh_picture()

    def _fill_kpis(self, v):
        while self.kpi_row.count():
            w = self.kpi_row.takeAt(0).widget()
            if w:
                w.deleteLater()
        for label, value, unit in kpis(v):
            w = QLabel(f"{style.note(label, self)}<br><span style='font-size:17pt;font-weight:700'>{value}</span>"
                       f" {style.note(unit, self)}")
            self.kpi_row.addWidget(w)
        self.kpi_row.addStretch(1)

    def _fill_swatches(self, v):
        while self.swatch_row.count():
            w = self.swatch_row.takeAt(0).widget()
            if w:
                self.swatch_group.removeButton(w) if isinstance(w, QToolButton) else None
                w.deleteLater()
        self.swatch_row.addWidget(QLabel("Paint"))
        if v.get("stock") and not v.get("cached"):
            self.swatch_row.addWidget(style.help_label("Stock cars keep CARLA's paint options; "
                                                       "a colour applies if the blueprint has one."))
        own = Swatch(self.own_color, "the scenario's own paint" if self.own_color
                     else "the scenario's own (CARLA's default)")
        own.setText("" if self.own_color else "·")
        own.clicked.connect(lambda: self._set_paint(None))
        self.swatch_group.addButton(own)
        self.swatch_row.addWidget(own)
        for rgb in v.get("colors") or []:
            sw = Swatch(list(rgb), "R,G,B {}".format(rgb_text(rgb)))
            sw.clicked.connect(lambda _=False, c=list(rgb): self._set_paint(c))
            self.swatch_group.addButton(sw)
            self.swatch_row.addWidget(sw)
        custom = QPushButton("Custom…")
        custom.setAutoDefault(False)
        custom.clicked.connect(self._custom)
        self.swatch_row.addWidget(custom)
        self.swatch_row.addStretch(1)
        self._mark_swatch()

    def _mark_swatch(self):
        target = self.rgb if self.color_set else None
        for b in self.swatch_group.buttons():
            b.setChecked((b.rgb == target) if target else (b.rgb == self.own_color and not self.color_set))
        shown = self.rgb if self.color_set else self.own_color
        self.paint_label.setText(style.note(
            "EgoColor: <span style='font-family:Consolas'>{}</span>{}".format(
                rgb_text(shown) or "CARLA's default",
                "" if self.color_set else " (the scenario's own)"), self))

    def _set_paint(self, rgb):
        self.color_set = rgb is not None
        self.rgb = rgb
        self._mark_swatch()
        self._refresh_picture()

    def _custom(self):
        start = QColor(*(self.rgb or self.own_color or [150, 150, 150]))
        c = QColorDialog.getColor(start, self, "Paint")
        if c.isValid():
            self._set_paint([c.red(), c.green(), c.blue()])

    def _use_own(self):
        self.pick = self.own_ego
        self.color_set, self.rgb = False, None
        self.accept()

    def _show_ds(self, *_):
        ds = self.ds_box.currentData()
        self.ds_note.setText(style.note((ds or {}).get('note') or '', self)
                             + (style.span("  ·  still being calibrated", style.warn_color(self))
                                if (ds or {}).get("status") == "in_progress" else ""))
        self.pages.show_dataset(ds)

    # ------------------------------------------------------------------ plate
    def _fill_plate(self, v):
        d = vehicles_modules().cached(v) if v.get("cached") else None
        has = bool(d) and os.path.isfile(os.path.join(d, "plate.png"))
        self.plate_box.setVisible(bool(v.get("cached")))
        for w in (self.plate_edit, self.plate_style_box, self.plate_own, self.plate_pic):
            w.setVisible(has)
        if has and getattr(self, "_fetching_plates", False):
            self.plate_note.setText("Fetching the state plates from the vehicle library …")
        elif has and len(vehicles_modules().available_styles()) < 2:
            self.plate_note.setText("State plates come with the vehicle library and could not be fetched "
                                    "(the Machine tab's map library row helps set up access).")
        elif has:
            self.plate_note.setText("CARLA letters it on a car built with a plate part; older builds keep their own.")
        elif v.get("cached") and can_render(v):
            self.plate_note.setText("The plate appears once the preview is rendered.")
        else:
            self.plate_note.setText("This car has no plate model to letter.")
        self._show_plate(v)

    def _show_plate(self, v):
        img = plate_image(v, self._plate_choice()) if v and not self.plate_pic.isHidden() else None
        if img is None:
            self.plate_pic.clear()
            return
        dpr = self.devicePixelRatioF()
        w = self.fontMetrics().horizontalAdvance("M") * 15
        pm = QPixmap.fromImage(img).scaledToWidth(int(w * dpr), Qt.TransformationMode.SmoothTransformation)
        pm.setDevicePixelRatio(dpr)
        self.plate_pic.setPixmap(pm)

    def _fill_styles(self):
        """Car's own, Plain, then the state plates on this machine (and the saved one if it is not)."""
        pv = vehicles_modules()
        box = self.plate_style_box
        box.blockSignals(True)
        box.clear()
        box.addItem("Car's own design", None)
        have = pv.available_styles()
        for key in have:
            box.addItem(pv.PLATE_STYLES[key]["name"], key)
        if self.plate_style and self.plate_style not in have:
            box.addItem(pv.PLATE_STYLES[self.plate_style]["name"] + " (not downloaded: plain)", self.plate_style)
        box.setCurrentIndex(max(0, box.findData(self.plate_style)))
        box.blockSignals(False)

    def _fetch_plates(self):
        """Bring the state plates from the vehicle library in the background."""
        def fetch():
            from vehicles import catalog
            return catalog.fetch_plates(catalog.resolve_repo())

        def done(_n):
            self._fetching_plates = False
            self._fill_styles()
            self._fill_plate(self._vehicle(self.pick))
            self._refresh_picture()
        self._fetching_plates = True
        self.run_async(fetch, done)

    def _plate_choice(self):
        if not self.plate_text and not self.plate_style:
            return None
        return {"text": self.plate_text, "style": self.plate_style}

    def _own_plate(self):
        self.plate_edit.setText("")
        self.plate_style_box.blockSignals(True)
        self.plate_style_box.setCurrentIndex(0)
        self.plate_style_box.blockSignals(False)
        self._plate_changed()

    def _plate_typed(self, text):
        pos = self.plate_edit.cursorPosition()
        self.plate_edit.setText(text.upper())
        self.plate_edit.setCursorPosition(pos)
        self.plate_timer.start()

    def _plate_changed(self):
        self.plate_text = vehicles_modules().clean_plate_text(self.plate_edit.text())
        self.plate_style = self.plate_style_box.currentData()
        self.plate_edit.setPlaceholderText(vehicles_modules().DEFAULT_PLATE_TEXT if self.plate_style
                                           else "its own")
        v = self._vehicle(self.pick)
        self._show_plate(v)
        self._refresh_picture()

    # ------------------------------------------------------------------ picture
    def _paint_rgb(self):
        return self.rgb if self.color_set else self.own_color

    def _shown_frame(self):
        """The rendered turntable frame nearest the chosen angle, or None for the still."""
        if not self.turn:
            return None
        done, n = self.turn[1], self.turn[2]
        return min(done, key=lambda k: min((k - self.frame) % n, (self.frame - k) % n))

    def _key(self, v, frame):
        rgb, size = self._paint_rgb(), self.picture.size()
        return (v["id"], frame, tuple(rgb) if rgb else None, self.plate_text, self.plate_style,
                size.width(), size.height(), self.picture.devicePixelRatioF())

    def _pixmap(self, v, frame):
        size, dpr, rgb = self.picture.size(), self.picture.devicePixelRatioF(), self._paint_rgb()
        key = self._key(v, frame)
        if key not in self.pixmaps:
            img = preview_image(v, rgb, self._plate_choice(), frame)
            if img is None:
                return None
            if len(self.pixmaps) > 120:
                self.pixmaps.clear()
            pm = QPixmap.fromImage(img).scaled(size * dpr, Qt.AspectRatioMode.KeepAspectRatio,
                                               Qt.TransformationMode.SmoothTransformation)
            pm.setDevicePixelRatio(dpr)
            self.pixmaps[key] = pm
        return self.pixmaps[key]

    def _turn_to(self, frame):
        n = self.angle.maximum() + 1
        frame %= n
        if frame == self.frame and self.angle.value() == frame:
            return
        self.frame = frame
        self.angle.blockSignals(True)
        self.angle.setValue(frame)
        self.angle.blockSignals(False)
        self._refresh_picture()

    def _refresh_picture(self):
        v = self._vehicle(self.pick)
        self.turn = vehicles_modules().turntable(v) if v and v.get("cached") else None
        turnable = bool(self.turn)
        if turnable and self.angle.maximum() != self.turn[2] - 1:
            self.angle.blockSignals(True)
            self.angle.setRange(0, self.turn[2] - 1)
            self.angle.blockSignals(False)
            self.frame %= self.turn[2]
        for w in (self.left_btn, self.right_btn, self.angle):
            w.setEnabled(turnable)
        self.picture.set_turnable(turnable)
        self.turn_bar.setVisible(turnable)
        pm = self._pixmap(v, self._shown_frame()) if v else None
        if pm is not None:
            self.picture.setPixmap(pm)
            self.warm.start()
        else:
            self.picture.setPixmap(QPixmap())
        job = JOBS.get(v["id"]) if v else None
        if job and job.get("finished") and not job.get("error"):
            job = JOBS.pop(v["id"]) and None
        if v and job is None and can_render(v) and self.run_async and vehicles_modules().needs_render(v):
            start_render(v, self.run_async)
            job = JOBS.get(v["id"])
        if job and not job.get("finished"):
            self._note(style.note(f"rendering views {job['done']} / {job['total']} …", self))
            if pm is None:
                self.picture.setText("Rendering a preview from the library mesh …")
            self.poll.start()
        elif job and job.get("error"):
            self._note(style.span("rendering failed", style.bad_color(self)), job["error"])
            if pm is None:
                self.picture.setText(f"Could not render a preview:\n{job['error']}")
        else:
            self._note("")
            if pm is None and v and v.get("stock"):
                self.picture.setText("Stock CARLA vehicle\n(its model lives inside CARLA; no preview here)")
            elif pm is None:
                self.picture.setText("No preview: the car is not downloaded yet.\nIt is installed on its first run.")

    def _note(self, text, tip=""):
        """Render progress beside the turning controls; the bar shows while there is any."""
        self.turn_note.setText(text)
        self.turn_note.setToolTip(tip)
        self.turn_note.setVisible(bool(text))
        if text:
            self.turn_bar.setVisible(True)

    def _poll(self):
        v = self._vehicle(self.pick)
        job = JOBS.get(v["id"]) if v else None
        if not job or job.get("finished"):
            self.poll.stop()
            if v:
                self._fill_plate(v)
        elif self.turn and len(self.turn[1]) == job["done"]:
            self._note(style.note(f"rendering views {job['done']} / {job['total']} …", self))
            return
        self._refresh_picture()

    def _warm_next(self):
        """Scale one more rendered frame for the current paint and plate, so turning is smooth."""
        v = self._vehicle(self.pick)
        if not v or not self.turn:
            return
        for k in self.turn[1]:
            if self._key(v, k) not in self.pixmaps:
                self._pixmap(v, k)
                self.warm.start()
                return

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._refresh_picture()

    def result_choice(self, plate=False):
        ego = None if self.pick == self.own_ego else self.pick
        out = (ego, rgb_text(self.rgb) if self.color_set else None)
        return out + (self._plate_choice(),) if plate else out


def thumbnail(v, rgb, size, dpr=1.0, plate=None):
    """A QPixmap of the vehicle `size` logical pixels big at pixel ratio `dpr`, or None."""
    img = preview_image(v, rgb, plate) if v else None
    if img is None:
        return None
    pm = QPixmap.fromImage(img).scaled(size * dpr, Qt.AspectRatioMode.KeepAspectRatio,
                                       Qt.TransformationMode.SmoothTransformation)
    pm.setDevicePixelRatio(dpr)
    return pm
