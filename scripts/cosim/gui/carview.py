"""
gui/carview.py - the car picker of the FIXS window: pick the ego car and its paint.

Laid out like CarMaker's vehicle data set: a header to choose by (picture, paint,
headline numbers), then one short page per subsystem for the data set you pick. Each
backend keeps its own model of a car, so the pages show the chosen backend's numbers.
"""
import math
import os
import sys

from PySide6.QtCore import QPointF, QRectF, QSize, Qt, Signal
from PySide6.QtGui import QColor, QFont, QIcon, QImage, QPainter, QPainterPath, QPen, QPixmap
from PySide6.QtWidgets import (QAbstractItemView, QApplication, QButtonGroup, QColorDialog,
                               QComboBox, QDialog, QDialogButtonBox, QFrame, QGridLayout,
                               QGroupBox, QHBoxLayout, QLabel, QListWidget, QListWidgetItem,
                               QPushButton, QScrollArea, QSizePolicy, QTabWidget, QToolButton,
                               QToolTip, QVBoxLayout, QWidget)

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


def preview_image(v, rgb=None):
    """The vehicle's cached preview with `rgb` paint as a QImage, or None if none is cached."""
    preview = vehicles_modules()
    d = preview.cached(v) if v.get("cached") else None
    if not d:
        return None
    arr = preview.compose(d, rgb)
    h, w = arr.shape[:2]
    return QImage(arr.tobytes(), w, h, 4 * w, QImage.Format.Format_RGBA8888).copy()


def render_preview(v):
    """Render (slow, off the UI thread) and return the preview dir."""
    return vehicles_modules().render(v)


def can_render(v):
    return v.get("cached") and vehicles_modules().can_render(v)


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


class CarDialog(QDialog):
    """Choose the ego car and paint. result_choice() -> (ego id or None, "R,G,B" or None);
    None means "the scenario's own"."""

    previewReady = Signal(str)

    def __init__(self, vehicles, own_ego, own_color, ego=None, color=None, scenario_owner=None,
                 run_async=None, parent=None):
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
        self.rendering = set()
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

        self.picture = QLabel(alignment=Qt.AlignmentFlag.AlignCenter)
        self.picture.setMinimumSize(360, 190)
        self.picture.setWordWrap(True)
        self.picture.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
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
        info = QVBoxLayout()
        info.addWidget(self.name)
        info.addWidget(self.ident)
        info.addSpacing(6)
        info.addLayout(self.kpi_row)
        info.addSpacing(8)
        info.addLayout(self.swatch_row)
        info.addWidget(self.paint_label)
        info.addStretch(1)
        head = QHBoxLayout()
        head.addWidget(self.picture, 3)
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
        self.previewReady.connect(self._preview_done)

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

    # ------------------------------------------------------------------ picture
    def _paint_rgb(self):
        return self.rgb if self.color_set else self.own_color

    def _refresh_picture(self):
        v = self._vehicle(self.pick)
        img = preview_image(v, self._paint_rgb()) if v else None
        if img is not None:
            dpr = self.picture.devicePixelRatioF()
            pm = QPixmap.fromImage(img).scaled(self.picture.size() * dpr, Qt.AspectRatioMode.KeepAspectRatio,
                                               Qt.TransformationMode.SmoothTransformation)
            pm.setDevicePixelRatio(dpr)
            self.picture.setPixmap(pm)
            return
        self.picture.setPixmap(QPixmap())
        if v and can_render(v) and self.run_async:
            self.picture.setText("Rendering a preview from the library mesh …")
            if v["id"] not in self.rendering:
                self.rendering.add(v["id"])
                self.run_async(lambda: render_preview(v), lambda res, bp=v["id"]: self.previewReady.emit(bp))
        elif v and v.get("stock"):
            self.picture.setText("Stock CARLA vehicle\n(its model lives inside CARLA; no preview here)")
        else:
            self.picture.setText("No preview: the car is not downloaded yet.\nIt is installed on its first run.")

    def _preview_done(self, bp):
        self.rendering.discard(bp)
        if bp == self.pick:
            self._refresh_picture()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._refresh_picture()

    def result_choice(self):
        ego = None if self.pick == self.own_ego else self.pick
        return ego, (rgb_text(self.rgb) if self.color_set else None)


def thumbnail(v, rgb, size, dpr=1.0):
    """A QPixmap of the vehicle `size` logical pixels big at pixel ratio `dpr`, or None."""
    img = preview_image(v, rgb) if v else None
    if img is None:
        return None
    pm = QPixmap.fromImage(img).scaled(size * dpr, Qt.AspectRatioMode.KeepAspectRatio,
                                       Qt.TransformationMode.SmoothTransformation)
    pm.setDevicePixelRatio(dpr)
    return pm
