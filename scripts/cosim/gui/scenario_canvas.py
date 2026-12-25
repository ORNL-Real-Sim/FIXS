"""
gui/scenario_canvas.py - the Scenario tab (#142): the scenario yaml drawn as blocks and
wires, an inspector for what is selected, the checks, and the yaml Save writes.

Every edit goes through scenario_model, which owns the yaml; this file is widgets only.
"""
import html
import os

from PySide6.QtCore import QMimeData, QPointF, QRectF, QSize, QSizeF, Qt, QTimer, Signal
from PySide6.QtGui import (QColor, QDrag, QFont, QFontDatabase, QFontMetricsF,
                           QKeySequence, QPainter, QPainterPath, QPainterPathStroker, QPalette,
                           QPen, QShortcut, QTextCursor, QTextFormat)
from PySide6.QtWidgets import (QAbstractButton, QCheckBox, QComboBox, QFileDialog, QFrame,
                               QGraphicsItem, QGraphicsObject, QGraphicsPathItem,
                               QGraphicsScene, QGraphicsView, QHBoxLayout, QLabel, QLineEdit,
                               QListWidget, QListWidgetItem, QMenu, QMessageBox,
                               QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy,
                               QSplitter, QStackedWidget, QStyle, QStyledItemDelegate,
                               QTabWidget, QTextEdit, QToolButton, QVBoxLayout, QWidget)

from . import scenario_model as sm
from . import style

MIME = "application/x-fixs-block"
KIND_COLOR = {"traffic": "#0E7490", "hub": "#64748B", "app": "#7C3AED", "carla": "#2563EB",
              "carmaker": "#C2410C", "xil": "#CA8A04", "datalog": "#0F766E", "view": "#DB2777"}
SUB_GROUP = {
    "VehicleSubscription": ("Vehicles", "a vehicle subscription",
                            "ego: vehicles by id (radius adds the ones around them; all: every "
                            "vehicle). link, point, vehicleType: by road, place or type."),
    "SignalSubscription": ("Traffic signals", "a signal subscription",
                           "intersection: by name or id, or all."),
    "DetectorSubscription": ("Detectors", "a detector subscription",
                             "detector: by name pattern, name or id."),
}
GLYPH = {"error": "✕", "warning": "!", "info": "i", "ok": "✓"}


def _mono():
    f = QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont)
    f.setStyleHint(QFont.StyleHint.Monospace)
    f.setPointSizeF(max(f.pointSizeF(), style.BASE_PT))
    return f


def _level_color(level, widget=None):
    return {"error": style.bad_color, "warning": style.warn_color,
            "ok": style.ok_color}.get(level, lambda w=None: style._pal(w).color(
                QPalette.ColorRole.WindowText))(widget)


def _parse_list(text):
    return [t.strip() for t in text.split(",") if t.strip()]


def _parse_value(t, like=None):
    """A typed scalar from text; keeps strings strings when the original was one."""
    if isinstance(like, str):
        return t
    for cast in (int, float):
        try:
            return cast(t)
        except ValueError:
            pass
    return t


def attr_to_text(attr):
    if not isinstance(attr, dict):
        return ""
    parts = []
    for k, v in attr.items():
        vals = v if isinstance(v, list) else [v]
        parts.append(f"{k}: " + ", ".join(str(x) for x in vals))
    return "; ".join(parts)


def text_to_attr(text, old=None):
    """'id: ego, ego2; radius: 0' -> {'id': ['ego', 'ego2'], 'radius': [0]}."""
    old = old if isinstance(old, dict) else {}
    out = {}
    for part in text.split(";"):
        if ":" not in part:
            continue
        k, _, v = part.partition(":")
        k = k.strip()
        if not k:
            continue
        like = old.get(k)
        like = like[0] if isinstance(like, list) and like else like
        out[k] = [_parse_value(x, like) for x in _parse_list(v)]
    return out


# --------------------------------------------------------------------------- #
# Geometry: block size from the font, wire routes, label spots
# --------------------------------------------------------------------------- #
class Metrics:
    def __init__(self, font):
        self.font = QFont(font)
        self.bold = QFont(font)
        self.bold.setBold(True)
        self.bold.setPointSizeF(font.pointSizeF() + 1)
        fm, fb = QFontMetricsF(self.font), QFontMetricsF(self.bold)
        self.pad = 9
        self.bw = max(190, round(fm.averageCharWidth() * 25))
        self.title_h, self.sub_h = fb.height(), fm.height()
        self.bh = round(2 * self.pad + self.title_h + 2 + self.sub_h)

    def layout(self, blocks, wires):
        return sm.auto_layout(blocks, wires, self.bw, self.bh, gap_x=round(self.bw * 0.75))


def route(a, b, others, offset=26, left=False):
    """A wire path from block rect `a` to `b`. Stacked blocks join bottom to top when
    nothing sits between them, else by a bracket on the outer side; others side to side."""
    path = QPainterPath()
    if abs(a.center().x() - b.center().x()) < a.width() / 2:
        down = b.center().y() > a.center().y()
        top, bot = (a, b) if down else (b, a)
        lane = QRectF(min(a.left(), b.left()), top.bottom(), max(a.right(), b.right())
                      - min(a.left(), b.left()), bot.top() - top.bottom())
        if bot.top() > top.bottom() + 8 and not any(lane.intersects(o) for o in others):
            p1 = QPointF(a.center().x(), a.bottom() if down else a.top())
            p2 = QPointF(b.center().x(), b.top() if down else b.bottom())
            my = (p1.y() + p2.y()) / 2
            path.moveTo(p1)
            path.cubicTo(QPointF(p1.x(), my), QPointF(p2.x(), my), p2)
            return path
        r, s = 10, (1 if down else -1)
        d = -1 if left else 1
        x = (min(a.left(), b.left()) - offset) if left else (max(a.right(), b.right()) + offset)
        ax, bx = (a.left(), b.left()) if left else (a.right(), b.right())
        path.moveTo(ax, a.center().y())
        path.lineTo(x - d * r, a.center().y())
        path.quadTo(x, a.center().y(), x, a.center().y() + s * r)
        path.lineTo(x, b.center().y() - s * r)
        path.quadTo(x, b.center().y(), x - d * r, b.center().y())
        path.lineTo(bx, b.center().y())
        return path
    right = b.center().x() >= a.center().x()
    p1 = QPointF(a.right() if right else a.left(), a.center().y())
    p2 = QPointF(b.left() if right else b.right(), b.center().y())
    mx = (p1.x() + p2.x()) / 2
    path.moveTo(p1)
    path.cubicTo(QPointF(mx, p1.y()), QPointF(mx, p2.y()), p2)
    return path


def place_label(path, size, avoid):
    """A rect of `size` on `path` that overlaps nothing in `avoid`; the middle if it can."""
    w, h = size.width(), size.height()
    for t in (0.5, 0.42, 0.58, 0.34, 0.66, 0.26, 0.74, 0.18, 0.82):
        c = path.pointAtPercent(t)
        r = QRectF(c.x() - w / 2, c.y() - h / 2, w, h)
        if not any(r.intersects(o.adjusted(-4, -3, 4, 3)) for o in avoid):
            return r
    c = path.pointAtPercent(0.5)
    for dy in range(1, 8):
        for sgn in (-1, 1):
            r = QRectF(c.x() - w / 2, c.y() - h / 2 + sgn * dy * (h + 4), w, h)
            if not any(r.intersects(o.adjusted(-4, -3, 4, 3)) for o in avoid):
                return r
    return QRectF(c.x() - w / 2, c.y() - h / 2, w, h)


# --------------------------------------------------------------------------- #
# Board items
# --------------------------------------------------------------------------- #
class BlockItem(QGraphicsObject):
    def __init__(self, canvas, block):
        super().__init__()
        self.canvas, self.block = canvas, block
        self.setFlags(QGraphicsItem.GraphicsItemFlag.ItemIsMovable
                      | QGraphicsItem.GraphicsItemFlag.ItemIsSelectable
                      | QGraphicsItem.GraphicsItemFlag.ItemSendsGeometryChanges)
        self.setCursor(Qt.CursorShape.OpenHandCursor)
        self.setZValue(2)

    def rect(self):
        m = self.canvas.m
        return QRectF(self.pos(), QSizeF(m.bw, m.bh))

    def boundingRect(self):
        m = self.canvas.m
        return QRectF(-3, -3, m.bw + 6, m.bh + 6)

    def paint(self, p, _opt, _w=None):
        b, m, cv = self.block, self.canvas.m, self.canvas
        pal = cv.palette()
        dark = style.is_dark(cv)
        color = QColor(KIND_COLOR.get(b.kind, "#64748B"))
        hub, sel = b.kind == "hub", self.isSelected()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setOpacity(1.0 if b.enabled else 0.55)
        fill = QColor("#334155" if dark else "#1F2937") if hub else pal.color(QPalette.ColorRole.Base)
        pen = QPen(style.accent(cv) if sel else color, 3 if sel else 1.6)
        if not b.enabled:
            pen.setStyle(Qt.PenStyle.DashLine)
        p.setPen(pen)
        p.setBrush(fill)
        p.drawRoundedRect(QRectF(0, 0, m.bw, m.bh), 9, 9)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(QRectF(8, 8, 5, m.bh - 16), 2.5, 2.5)
        x = 22
        badge = None
        if not b.enabled:
            badge = "OFF"
        p.setFont(m.font)
        bw_ = p.fontMetrics().horizontalAdvance(badge) + 12 if badge else 0
        p.setFont(m.bold)
        p.setPen(QColor("white") if hub else pal.color(QPalette.ColorRole.Text))
        avail = m.bw - x - 10 - (bw_ + 6 if badge else 0)
        p.drawText(QRectF(x, m.pad, avail, m.title_h), Qt.AlignmentFlag.AlignVCenter,
                   p.fontMetrics().elidedText(b.title, Qt.TextElideMode.ElideRight, int(avail)))
        p.setFont(m.font)
        p.setPen(QColor("#CBD5E1") if hub else style.muted(cv))
        sub_r = QRectF(x, m.pad + m.title_h + 2, m.bw - x - 10, m.sub_h)
        p.drawText(sub_r, Qt.AlignmentFlag.AlignVCenter, p.fontMetrics().elidedText(
            b.subtitle, Qt.TextElideMode.ElideRight, int(sub_r.width())))
        if badge:
            p.setOpacity(1.0)
            r = QRectF(m.bw - 10 - bw_, m.pad + (m.title_h - m.sub_h) / 2, bw_, m.sub_h)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(style.warn_color(cv))
            p.drawRoundedRect(r, r.height() / 2, r.height() / 2)
            p.setPen(QColor("#1F1300"))
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, badge)

    def itemChange(self, change, value):
        if change == QGraphicsItem.GraphicsItemChange.ItemPositionHasChanged:
            self.canvas.block_moved(self.block.id, self.pos())
        return super().itemChange(change, value)

    def mouseReleaseEvent(self, ev):
        super().mouseReleaseEvent(ev)
        self.canvas.save_layout()

    def contextMenuEvent(self, ev):
        self.canvas.block_menu(self.block.id, ev.screenPos())


class Pill(QGraphicsItem):
    """A wire's label: text on a rounded patch of the board colour, above every wire."""

    def __init__(self, wire, canvas):
        super().__init__()
        self.wire_item, self.canvas, self.text, self.size = wire, canvas, "", QSizeF()
        self.setAcceptedMouseButtons(Qt.MouseButton.NoButton)
        self.setZValue(1.5)

    def set_text(self, text):
        self.prepareGeometryChange()
        self.text = text
        fm = QFontMetricsF(self.canvas.m.font)
        self.size = QSizeF(fm.horizontalAdvance(text) + 14, fm.height() + 4) if text else QSizeF()

    def boundingRect(self):
        return QRectF(QPointF(0, 0), self.size)

    def paint(self, p, _opt, _w=None):
        if not self.text:
            return
        wire = self.wire_item
        cv = self.canvas
        pal = cv.palette()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        sel = wire.isSelected()
        p.setPen(QPen(style.accent(cv) if sel else pal.color(QPalette.ColorRole.Mid), 1.2))
        p.setBrush(pal.color(QPalette.ColorRole.Base))
        r = self.boundingRect().adjusted(0.5, 0.5, -0.5, -0.5)
        p.drawRoundedRect(r, r.height() / 2, r.height() / 2)
        p.setFont(cv.m.font)
        p.setPen(pal.color(QPalette.ColorRole.Text) if wire.wire.enabled else style.muted(cv))
        p.drawText(r, Qt.AlignmentFlag.AlignCenter, self.text)


class WireItem(QGraphicsPathItem):
    def __init__(self, canvas, wire):
        super().__init__()
        self.canvas, self.wire = canvas, wire
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setZValue(1)
        self.label = Pill(self, canvas)
        canvas.scene.addItem(self.label)
        self.label.set_text(wire.label)
        self.restyle()

    def set_route(self, path, label_pos=None):
        self.prepareGeometryChange()
        self.setPath(path)
        if label_pos is not None:
            self.label.setPos(label_pos)
        self.restyle()

    def restyle(self):
        cv = self.canvas
        sel = self.isSelected()
        base = cv.palette().color(QPalette.ColorRole.Text)
        color = style.accent(cv) if sel else (style._mix(base, cv.palette().color(
            QPalette.ColorRole.Base), 0.35 if self.wire.enabled else 0.6))
        pen = QPen(color, 3 if sel else 2)
        if not self.wire.enabled:
            pen.setStyle(Qt.PenStyle.DashLine)
        self.setPen(pen)
        self.label.update()

    def paint(self, p, opt, w=None):
        opt.state &= ~QStyle.StateFlag.State_Selected    # no dotted selection box
        super().paint(p, opt, w)

    def shape(self):
        s = QPainterPathStroker()
        s.setWidth(14)
        out = s.createStroke(self.path())
        if self.label.text:
            out.addRect(QRectF(self.label.pos(), self.label.size))
        return out

    def boundingRect(self):
        r = super().boundingRect().adjusted(-8, -8, 8, 8)
        return r.united(QRectF(self.label.pos(), self.label.size)) if self.label.text else r

    def itemChange(self, change, value):
        if change == QGraphicsItem.GraphicsItemChange.ItemSelectedHasChanged:
            self.restyle()
        return super().itemChange(change, value)


class Board(QGraphicsView):
    dropped = Signal(str, QPointF)
    deleteRequested = Signal()
    navigated = Signal()
    resized = Signal()

    def __init__(self, scene):
        super().__init__(scene)
        self.setAcceptDrops(True)
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setDragMode(QGraphicsView.DragMode.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setFrameShape(QFrame.Shape.StyledPanel)
        self.setToolTip("")
        self.toast = QLabel(self)
        self.toast.setWordWrap(True)
        self.toast.hide()
        self._toast_timer = QTimer(self, singleShot=True, interval=6000)
        self._toast_timer.timeout.connect(self.toast.hide)

    def show_toast(self, text):
        warn = style.warn_color(self)
        self.toast.setStyleSheet(
            f"background:{self.palette().color(QPalette.ColorRole.Window).name()};"
            f"color:{self.palette().color(QPalette.ColorRole.WindowText).name()};"
            f"border:1px solid {warn.name()}; border-radius:6px; padding:6px 10px;")
        self.toast.setText(text)
        w = min(self.viewport().width() - 24, 460)
        self.toast.setFixedWidth(max(w, 120))
        self.toast.adjustSize()
        self.toast.move((self.width() - self.toast.width()) // 2, 10)
        self.toast.show()
        self.toast.raise_()
        self._toast_timer.start()

    def drawBackground(self, p, rect):
        pal = self.palette()
        p.fillRect(rect, pal.color(QPalette.ColorRole.Base).darker(104 if style.is_dark(self) else 102))
        p.setPen(QPen(pal.color(QPalette.ColorRole.Mid), 1.2))
        step = 18
        x0, y0 = int(rect.left()) - int(rect.left()) % step, int(rect.top()) - int(rect.top()) % step
        for x in range(x0, int(rect.right()) + step, step):
            for y in range(y0, int(rect.bottom()) + step, step):
                p.drawPoint(x, y)

    def zoom(self, f):
        s = self.transform().m11() * f
        if 0.3 <= s <= 2.5:
            self.scale(f, f)
            self.navigated.emit()

    def wheelEvent(self, ev):
        if ev.modifiers() & Qt.KeyboardModifier.ControlModifier:
            self.zoom(1.15 if ev.angleDelta().y() > 0 else 1 / 1.15)
        else:
            super().wheelEvent(ev)
            self.navigated.emit()

    def mouseMoveEvent(self, ev):
        super().mouseMoveEvent(ev)
        if ev.buttons() & Qt.MouseButton.LeftButton and self.scene().mouseGrabberItem() is None:
            self.navigated.emit()

    def keyPressEvent(self, ev):
        if ev.key() in (Qt.Key.Key_Delete, Qt.Key.Key_Backspace):
            self.deleteRequested.emit()
        elif ev.key() == Qt.Key.Key_Escape:
            self.scene().clearSelection()
        else:
            super().keyPressEvent(ev)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self.resized.emit()

    def dragEnterEvent(self, ev):
        if ev.mimeData().hasFormat(MIME):
            ev.acceptProposedAction()

    def dragMoveEvent(self, ev):
        if ev.mimeData().hasFormat(MIME):
            ev.acceptProposedAction()

    def dropEvent(self, ev):
        kind = bytes(ev.mimeData().data(MIME)).decode()
        self.dropped.emit(kind, self.mapToScene(ev.position().toPoint()))
        ev.acceptProposedAction()


# --------------------------------------------------------------------------- #
# Small widgets
# --------------------------------------------------------------------------- #
class Switch(QAbstractButton):
    """The one on/off control every switchable block shows."""

    def __init__(self, on, tip=""):
        super().__init__()
        self.setCheckable(True)
        self.setChecked(on)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip(tip)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

    def sizeHint(self):
        fm = self.fontMetrics()
        h = fm.height() + 6
        return QSize(round(h * 1.9) + 8 + max(fm.horizontalAdvance("On"), fm.horizontalAdvance("Off")) + 4,
                     h + 4)

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        fm = self.fontMetrics()
        h = fm.height() + 6
        tw = round(h * 1.9)
        y = (self.height() - h) / 2
        track = QRectF(1, y, tw, h)
        on = self.isChecked()
        pal = self.palette()
        p.setPen(QPen(style.accent(self) if self.hasFocus() else pal.color(QPalette.ColorRole.Mid), 1.2))
        p.setBrush(style.ok_color(self).darker(130) if on else pal.color(QPalette.ColorRole.Button))
        p.drawRoundedRect(track, h / 2, h / 2)
        k = h - 6
        kx = track.right() - k - 3 if on else track.left() + 3
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("white") if on else pal.color(QPalette.ColorRole.WindowText))
        p.drawEllipse(QRectF(kx, y + 3, k, k))
        p.setPen(pal.color(QPalette.ColorRole.WindowText))
        p.drawText(QRectF(tw + 8, 0, self.width() - tw - 8, self.height()),
                   Qt.AlignmentFlag.AlignVCenter, "On" if on else "Off")


class Chip(QWidget):
    def __init__(self, color):
        super().__init__()
        self.color = QColor(color)
        s = self.fontMetrics().height()
        self.setFixedSize(round(s * 0.45), s + 4)

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(self.color)
        p.drawRoundedRect(QRectF(self.rect()), 2.5, 2.5)


class ClickLabel(QLabel):
    """A wrapped caption that toggles its check box when clicked."""

    def __init__(self, text, box):
        super().__init__(text)
        self.box = box
        self.setWordWrap(True)
        self.setCursor(Qt.CursorShape.PointingHandCursor)

    def mousePressEvent(self, ev):
        if ev.button() == Qt.MouseButton.LeftButton and self.box.isEnabled():
            self.box.toggle()


class PathLabel(QWidget):
    """The file name in bold and its folder muted, elided in the middle to fit."""

    def __init__(self):
        super().__init__()
        self.path = ""
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)

    def set_path(self, path):
        self.path = path or ""
        self.setToolTip(self.path)
        self.update()

    def sizeHint(self):
        return QSize(300, self.fontMetrics().height() + 4)

    def minimumSizeHint(self):
        return QSize(80, self.fontMetrics().height() + 4)

    def paintEvent(self, _ev):
        p = QPainter(self)
        name = os.path.basename(self.path) if self.path else "(not saved yet)"
        folder = os.path.dirname(self.path)
        bold = QFont(self.font())
        bold.setBold(True)
        p.setFont(bold)
        fm = p.fontMetrics()
        w = self.width()
        name_t = fm.elidedText(name, Qt.TextElideMode.ElideMiddle, w)
        p.setPen(self.palette().color(QPalette.ColorRole.WindowText))
        p.drawText(0, 0, w, self.height(), Qt.AlignmentFlag.AlignVCenter, name_t)
        x = fm.horizontalAdvance(name_t) + 10
        if folder and x < w - 40:
            p.setFont(self.font())
            p.setPen(style.muted(self))
            p.drawText(x, 0, w - x, self.height(), Qt.AlignmentFlag.AlignVCenter,
                       p.fontMetrics().elidedText("in " + folder, Qt.TextElideMode.ElideMiddle, w - x))


class PaletteDelegate(QStyledItemDelegate):
    """Palette entries drawn like the blocks: colour bar, title, purpose."""
    PAD = 6

    def _text_w(self, width):
        return width - 8 - 22 - self.PAD

    def sizeHint(self, opt, idx):
        view = self.parent()
        width = view.viewport().width()
        fm = view.fontMetrics()
        bold = QFont(view.font())
        bold.setBold(True)
        th = QFontMetricsF(bold).height()
        purpose = idx.data(Qt.ItemDataRole.UserRole + 2) or ""
        ph = fm.boundingRect(0, 0, max(40, self._text_w(width)), 1000,
                             Qt.TextFlag.TextWordWrap, purpose).height()
        return QSize(width, round(2 * self.PAD + th + 1 + ph + 6))

    def paint(self, p, opt, idx):
        view = self.parent()
        p.save()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        pal = view.palette()
        r = QRectF(opt.rect).adjusted(4, 3, -4, -3)
        hover = bool(opt.state & QStyle.StateFlag.State_MouseOver)
        sel = bool(opt.state & QStyle.StateFlag.State_Selected)
        base = pal.color(QPalette.ColorRole.Base)
        fill = style._mix(base, pal.color(QPalette.ColorRole.Highlight), 0.18) if (hover or sel) else base
        p.setPen(QPen(pal.color(QPalette.ColorRole.Mid), 1))
        p.setBrush(fill)
        p.drawRoundedRect(r, 7, 7)
        color = QColor(KIND_COLOR.get(idx.data(Qt.ItemDataRole.UserRole + 3), "#64748B"))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(QRectF(r.left() + 7, r.top() + 7, 5, r.height() - 14), 2.5, 2.5)
        x = r.left() + 22
        tw = r.right() - x - self.PAD
        bold = QFont(view.font())
        bold.setBold(True)
        p.setFont(bold)
        th = p.fontMetrics().height()
        status = idx.data(Qt.ItemDataRole.UserRole + 4) or ""
        p.setFont(view.font())
        sw = p.fontMetrics().horizontalAdvance(status) if status else 0
        if status:
            p.setPen(style.muted(view))
            p.drawText(QRectF(r.right() - self.PAD - sw, r.top() + self.PAD, sw, th),
                       Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight, status)
        p.setFont(bold)
        p.setPen(pal.color(QPalette.ColorRole.Text))
        title = idx.data(Qt.ItemDataRole.UserRole + 1) or ""
        avail = tw - (sw + 8 if status else 0)
        p.drawText(QRectF(x, r.top() + self.PAD, avail, th), Qt.AlignmentFlag.AlignVCenter,
                   p.fontMetrics().elidedText(title, Qt.TextElideMode.ElideRight, int(avail)))
        p.setFont(view.font())
        p.setPen(style.muted(view))
        p.drawText(QRectF(x, r.top() + self.PAD + th + 1, tw, r.height()),
                   Qt.TextFlag.TextWordWrap, idx.data(Qt.ItemDataRole.UserRole + 2) or "")
        p.restore()


class Palette(QListWidget):
    activatedKind = Signal(str)

    def __init__(self):
        super().__init__()
        self.setDragEnabled(True)
        self.setMouseTracking(True)
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setVerticalScrollMode(QListWidget.ScrollMode.ScrollPerPixel)
        self.setItemDelegate(PaletteDelegate(self))
        self.viewport().setAutoFillBackground(False)
        for kind, block_kind, title, purpose in sm.PALETTE:
            it = QListWidgetItem()
            it.setData(Qt.ItemDataRole.UserRole, kind)
            it.setData(Qt.ItemDataRole.UserRole + 1, title)
            it.setData(Qt.ItemDataRole.UserRole + 2, purpose)
            it.setData(Qt.ItemDataRole.UserRole + 3, block_kind)
            it.setToolTip(f"<b>{title}</b>: {sm.PURPOSE.get(block_kind, purpose)}<br>"
                          f"Drag onto the board, or double-click, to add it.")
            self.addItem(it)
        self.itemDoubleClicked.connect(lambda it: self.activatedKind.emit(
            it.data(Qt.ItemDataRole.UserRole)))

    def set_status(self, status):
        for i in range(self.count()):
            it = self.item(i)
            it.setData(Qt.ItemDataRole.UserRole + 4, status.get(it.data(Qt.ItemDataRole.UserRole), ""))
        self.viewport().update()

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self.scheduleDelayedItemsLayout()

    def startDrag(self, _actions):
        it = self.currentItem()
        if it is None:
            return
        md = QMimeData()
        md.setData(MIME, it.data(Qt.ItemDataRole.UserRole).encode())
        drag = QDrag(self)
        drag.setMimeData(md)
        drag.setPixmap(self.viewport().grab(self.visualItemRect(it)))
        drag.exec(Qt.DropAction.CopyAction)


# --------------------------------------------------------------------------- #
# The canvas
# --------------------------------------------------------------------------- #
class ScenarioCanvas(QWidget):
    saved = Signal(str)                  # the yaml was written to this path
    useInRun = Signal(str)
    dirtyChanged = Signal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.model = None
        self.m = Metrics(self.font())
        self.positions = {}
        self.items, self.wire_items = {}, {}
        self.selected = None
        self._syncing = False
        self._auto_fit = True
        self._run_path = None
        self._open_groups = set()
        self._shown_changes = set()
        self._build()
        self.show_empty("No scenario yaml yet.")

    # ------------------------------------------------------------------ layout
    def _build(self):
        self.title_label = style.heading("Scenario", 2)
        self.title_label.setWordWrap(False)
        self.path_label = PathLabel()
        self.modified = QLabel("● Unsaved changes")
        self.modified.setStyleSheet(f"color:{style.warn_color(self).name()};")
        self.open_btn = self._button("Open...", self.open_dialog, "Open another scenario yaml",
                                     flat=True)
        self.saveas_btn = self._button("Save as...", self.save_as,
                                       "Write the edited scenario to a new file", flat=True)
        self.editor_btn = self._button("Text editor", self._open_in_editor,
                                       "Open the yaml in your text editor", flat=True)
        self.revert_btn = self._button("Revert", self.revert, "")
        self.save_btn = self._button("Save", self.save, "")
        self.save_btn.setObjectName("primary")
        acc, txt = style.accent(self), self.palette().color(QPalette.ColorRole.HighlightedText)
        self.save_btn.setStyleSheet(
            f"QPushButton#primary:enabled {{ background:{acc.name()}; color:{txt.name()};"
            f" border:1px solid {acc.darker(120).name()}; border-radius:4px; padding:4px 18px;"
            f" font-weight:600; }}"
            f"QPushButton#primary:enabled:hover {{ background:{acc.lighter(115).name()}; }}")
        self.use_btn = self._button("Use in Run tab", self.use_in_run,
                                    "Save, then make this the scenario the Run tab runs")
        self.run_note = QLabel()
        sep = self.sep = QFrame()
        sep.setFrameShape(QFrame.Shape.VLine)
        sep.setFrameShadow(QFrame.Shadow.Sunken)
        top = QHBoxLayout()
        top.setSpacing(6)
        top.addWidget(self.title_label)
        top.addSpacing(6)
        top.addWidget(self.path_label, 1)
        top.addStretch(0)
        top.addWidget(self.modified)
        top.addSpacing(8)
        for w in (self.open_btn, self.saveas_btn, self.editor_btn, sep, self.revert_btn,
                  self.save_btn, self.use_btn, self.run_note):
            top.addWidget(w)
        QShortcut(QKeySequence.StandardKey.Save, self, self.save,
                  context=Qt.ShortcutContext.WidgetWithChildrenShortcut)

        self.scene = QGraphicsScene(self)
        self.scene.selectionChanged.connect(self._on_selection)
        self.board = Board(self.scene)
        self.board.dropped.connect(self._on_drop)
        self.board.deleteRequested.connect(self.delete_selected)
        self.board.navigated.connect(self._on_navigated)
        self.board.resized.connect(self._on_board_resized)
        self._build_zoom_bar()

        self.palette_list = Palette()
        self.palette_list.activatedKind.connect(lambda k: self._on_drop(k, None))
        pal_box = QWidget()
        pl = QVBoxLayout(pal_box)
        pl.setContentsMargins(0, 0, 0, 0)
        cap = style.caption("Drag onto the board to add")
        cap.setWordWrap(True)
        cap.setToolTip("Or double-click a component")
        pl.addWidget(cap)
        pl.addWidget(self.palette_list, 1)
        pal_box.setMinimumWidth(160)

        self.inspector = QScrollArea()
        self.inspector.setWidgetResizable(True)
        self.inspector.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.inspector.setFrameShape(QFrame.Shape.NoFrame)
        self.inspector.setMinimumWidth(290)

        self.preview = QPlainTextEdit(readOnly=True)
        self.preview.setFont(_mono())
        self.preview.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.checks_list = QListWidget()
        self.checks_list.setWordWrap(True)
        self.checks_list.itemClicked.connect(
            lambda it: self.select(it.data(Qt.ItemDataRole.UserRole)))
        prev = QWidget()
        pvl = QVBoxLayout(prev)
        pvl.setContentsMargins(4, 4, 4, 4)
        pvl.addWidget(style.help_label("What Save writes. The lines your edits change are "
                                       "highlighted; every other line, comments included, "
                                       "stays exactly as it was."))
        pvl.addWidget(self.preview, 1)
        self.bottom = QTabWidget()
        self.bottom.setDocumentMode(True)
        self.bottom.addTab(self.checks_list, "Checks")
        self.bottom.addTab(prev, "YAML that Save writes")
        self.fold_btn = QToolButton()
        self.fold_btn.setText("Hide")
        self.fold_btn.setToolTip("Hide or show the checks and the yaml, to give the board room")
        self.fold_btn.setAutoRaise(True)
        self.fold_btn.clicked.connect(lambda: self._fold_bottom(not self._bottom_folded))
        self.bottom.setCornerWidget(self.fold_btn, Qt.Corner.TopRightCorner)
        self.bottom.tabBarClicked.connect(lambda _i: self._bottom_folded and self._fold_bottom(False))
        self.bottom.currentChanged.connect(self._on_bottom_tab)
        self._bottom_folded = False
        self.bottom.setMinimumHeight(90)

        self.mid = QSplitter(Qt.Orientation.Horizontal)
        self.mid.addWidget(pal_box)
        self.mid.addWidget(self.board)
        self.mid.setStretchFactor(1, 1)
        self.mid.setCollapsible(1, False)
        self.mid.setSizes([185, 600])
        self.split = QSplitter(Qt.Orientation.Vertical)
        self.split.addWidget(self.mid)
        self.split.addWidget(self.bottom)
        self.split.setStretchFactor(0, 1)
        self.split.setCollapsible(0, False)
        self.split.setCollapsible(1, False)
        self.split.setSizes([560, 140])
        self.outer = QSplitter(Qt.Orientation.Horizontal)
        self.outer.addWidget(self.split)
        self.outer.addWidget(self.inspector)
        self.outer.setStretchFactor(0, 1)
        self.outer.setCollapsible(0, False)
        self.outer.setSizes([780, 330])

        self.editor = QWidget()
        el = QVBoxLayout(self.editor)
        el.setContentsMargins(0, 0, 0, 0)
        el.addWidget(self.outer)

        self.empty = QWidget()
        eml = QVBoxLayout(self.empty)
        self.empty_title = style.heading("", 3)
        self.empty_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.empty_label = style.help_label("")
        self.empty_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.empty_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        open2 = self._button("Open a scenario yaml...", self.open_dialog, "")
        eml.addStretch(1)
        eml.addWidget(self.empty_title)
        eml.addWidget(self.empty_label)
        eml.addSpacing(8)
        eml.addWidget(open2, 0, Qt.AlignmentFlag.AlignHCenter)
        eml.addStretch(2)

        self.stack = QStackedWidget()
        self.stack.addWidget(self.empty)
        self.stack.addWidget(self.editor)
        lay = QVBoxLayout(self)
        lay.addLayout(top)
        lay.addWidget(self.stack, 1)

    def _button(self, text, slot, tip, flat=False):
        b = QPushButton(text)
        b.clicked.connect(lambda _c=False: slot())
        b.setToolTip(tip)
        b.setFlat(flat)
        return b

    def _build_zoom_bar(self):
        bar = self.zoom_bar = QFrame(self.board)
        bar.setFrameShape(QFrame.Shape.StyledPanel)
        bar.setAutoFillBackground(True)
        h = QHBoxLayout(bar)
        h.setContentsMargins(4, 2, 4, 2)
        h.setSpacing(2)
        for text, tip, slot in (("−", "Zoom out (Ctrl+wheel)", lambda: self.board.zoom(1 / 1.2)),
                                ("+", "Zoom in (Ctrl+wheel)", lambda: self.board.zoom(1.2))):
            b = QToolButton()
            b.setText(text)
            b.setToolTip(tip)
            b.setAutoRaise(True)
            b.clicked.connect(slot)
            h.addWidget(b)
            if text == "−":
                self.zoom_label = QLabel("100 %")
                self.zoom_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
                self.zoom_label.setMinimumWidth(self.zoom_label.fontMetrics().horizontalAdvance("100 %") + 8)
                h.addWidget(self.zoom_label)
        for text, tip, slot in (("Fit", "Show every block", self.fit_board),
                                ("Tidy", "Put every block back in the default layout", self.tidy)):
            b = QToolButton()
            b.setText(text)
            b.setToolTip(tip)
            b.setAutoRaise(True)
            b.clicked.connect(slot)
            h.addWidget(b)
        bar.adjustSize()

    def _place_zoom_bar(self):
        bar = self.zoom_bar
        bar.adjustSize()
        bar.move(self.board.width() - bar.width() - 10, self.board.height() - bar.height() - 10)
        bar.raise_()

    def _on_board_resized(self):
        self._place_zoom_bar()
        if self._auto_fit and self.model is not None:
            QTimer.singleShot(0, self.fit_board)

    def _on_navigated(self):
        self._auto_fit = False
        self._update_zoom_label()

    def _update_zoom_label(self):
        self.zoom_label.setText(f"{round(self.board.transform().m11() * 100)} %")

    def _on_bottom_tab(self, i):
        """The yaml needs more room than the checks: grow the panel when it is opened."""
        total = sum(self.split.sizes())
        if i == 1 and not self._bottom_folded and self.split.sizes()[1] < total * 0.4:
            self.split.setSizes([round(total * 0.55), round(total * 0.45)])

    def _fold_bottom(self, fold):
        self._bottom_folded = fold
        bar_h = self.bottom.tabBar().sizeHint().height() + 2
        total = sum(self.split.sizes())
        if fold:
            self._bottom_h = self.split.sizes()[1]
            self.bottom.setMinimumHeight(bar_h)
            self.bottom.setMaximumHeight(bar_h)
            self.split.setSizes([total - bar_h, bar_h])
        else:
            self.bottom.setMaximumHeight(16777215)
            self.bottom.setMinimumHeight(90)
            h = max(getattr(self, "_bottom_h", 140), 110)
            self.split.setSizes([total - h, h])
        self.fold_btn.setText("Show" if fold else "Hide")

    # ------------------------------------------------------------------ loading
    def show_empty(self, text):
        self.model = None
        self._run_path = None
        self.empty_title.setText(text if "<" not in text else "")
        self.empty_label.setText(("" if "<" not in text else f"<p>{text}</p>")
                                 + "Pick a scenario on the Run tab, or open any scenario yaml "
                                   "to see and edit it here.")
        self.stack.setCurrentWidget(self.empty)
        self._update_bar()

    def load(self, path, as_run=True):
        """Show `path`. `as_run`: it is the Run tab's scenario (else opened by hand)."""
        try:
            model = sm.ScenarioModel.load(path)
        except (OSError, sm.ModelError) as exc:
            if as_run or self.model is None:
                self.show_empty(f"Could not read {html.escape(os.path.basename(path))}: "
                                f"{html.escape(str(exc))}")
            else:
                QMessageBox.warning(self, "FIXS", f"Could not read {path}:\n{exc}")
            return False
        self.model = model
        if as_run:
            self._run_path = path
        blocks, wires = self.model.graph()
        self.positions = self.m.layout(blocks, wires)
        self.positions.update(sm.load_layout(path))
        self.scene.clear()
        self.items, self.wire_items, self.selected = {}, {}, None
        self._shown_changes = set()
        self.stack.setCurrentWidget(self.editor)
        self.refresh(rebuild_inspector=True)
        self._auto_fit = True
        QTimer.singleShot(0, self._size_panes)
        QTimer.singleShot(0, self.fit_board)
        return True

    def tidy(self):
        if self.model is None:
            return
        self.positions = self.m.layout(*self.model.graph())
        self.save_layout()
        self.refresh()
        self.fit_board()

    def _size_panes(self):
        """First real layout: a short checks strip and a 330 px inspector."""
        if getattr(self, "_sized", False) or self.split.height() < 300:
            return
        self._sized = True
        total = sum(self.split.sizes())
        self.split.setSizes([total - 140, 140])
        w = sum(self.outer.sizes())
        self.outer.setSizes([w - 330, 330])
        if self._auto_fit:
            self.fit_board()

    def fit_board(self):
        """Show every block; shrink to fit but never zoom past 100 %."""
        if not self.items:
            return
        rect = self.scene.itemsBoundingRect().adjusted(-24, -24, 24, 24 + self.zoom_bar.height())
        self.board.resetTransform()
        self.board.fitInView(rect, Qt.AspectRatioMode.KeepAspectRatio)
        if self.board.transform().m11() > 1:
            self.board.resetTransform()
        self.board.centerOn(rect.center())
        self._auto_fit = True
        self._update_zoom_label()
        self._place_zoom_bar()

    def showEvent(self, ev):
        super().showEvent(ev)
        QTimer.singleShot(0, self._size_panes)
        if self.model is not None:
            QTimer.singleShot(0, self.fit_board if self._auto_fit else self._place_zoom_bar)

    def open_dialog(self):
        start = os.path.dirname(self.model.path) if self.model and self.model.path else ""
        path, _ = QFileDialog.getOpenFileName(self, "Scenario yaml", start,
                                              "Scenario yaml (*.yaml *.yml)")
        if path and self.confirm_discard():
            self.load(os.path.normpath(path), as_run=False)

    @property
    def dirty(self):
        return bool(self.model and self.model.dirty)

    def confirm_discard(self):
        if not self.dirty:
            return True
        ans = QMessageBox.question(
            self, "FIXS", f"Discard the unsaved changes to {os.path.basename(self.model.path)}?",
            QMessageBox.StandardButton.Discard | QMessageBox.StandardButton.Cancel)
        return ans == QMessageBox.StandardButton.Discard

    # ------------------------------------------------------------------ refresh
    def refresh(self, select=None, rebuild_inspector=False):
        """Redraw the board, preview and checks from the model."""
        if self.model is None:
            return
        if select is not None:
            self.selected = select
        blocks, wires = self.model.graph()
        ids = {b.id for b in blocks}
        gone = [k for k in self.items if k not in ids]
        for b in blocks:
            if b.id not in self.positions:
                twin = next((g for g in gone if self.items[g].block.kind == b.kind), None)
                self.positions[b.id] = self.positions.get(twin) or self._free_spot()
        self._syncing = True
        for k in gone:
            self.scene.removeItem(self.items.pop(k))
        for w in self.wire_items.values():
            self.scene.removeItem(w.label)
            self.scene.removeItem(w)
        self.wire_items = {}
        for b in blocks:
            it = self.items.get(b.id)
            if it is None:
                it = self.items[b.id] = BlockItem(self, b)
                self.scene.addItem(it)
            it.block = b
            it.setPos(QPointF(*self.positions[b.id]))
            it.setToolTip(self._block_tip(b))
            it.update()
        for w in wires:
            if w.a in self.items and w.b in self.items:
                wi = self.wire_items[w.id] = WireItem(self, w)
                wi.setToolTip(self._wire_tip(w))
                self.scene.addItem(wi)
        self._route_all()
        for k, it in {**self.items, **self.wire_items}.items():
            it.setSelected(k == self.selected)
        self._syncing = False
        if self.selected not in self.items and self.selected not in self.wire_items:
            self.selected = None
            rebuild_inspector = True
        r = self.scene.itemsBoundingRect()
        self.scene.setSceneRect(r.adjusted(-1500, -1000, 1500, 1000))
        self._refresh_text()
        self._refresh_palette(blocks)
        if rebuild_inspector:
            self._build_inspector()
        self._update_bar()

    def _block_tip(self, b):
        state = ("Switched off: kept in the yaml, unused by a run." if not b.enabled else
                 "Always part of a scenario." if b.fixed else "On.")
        return (f"<b>{html.escape(b.title)}</b> · {html.escape(b.subtitle)}<br>"
                f"{sm.PURPOSE.get(b.kind, '')}<br>{state}")

    def _wire_tip(self, w):
        if w.side:
            return "A fixed link"
        kinds = sorted({r[1] for r in w.refs}, key=sm.SUB_KEYS.index)
        what = ", ".join(SUB_GROUP[k][0].lower() for k in kinds) or "nothing yet"
        name = self.items[w.b].block.title if w.b in self.items else w.b
        return (f"What {html.escape(name)} receives on port {w.port}: {what}. Click to edit." +
                ("" if w.enabled else "<br>Switched off: a run does not serve it."))

    def _refresh_palette(self, blocks):
        doc = self.model.doc
        sim = str(self.model.get("SimulationSetup", "SelectedTrafficSimulator", "SUMO")).lower()
        status = {sim: "in use"}
        for kind, key in (("carla", "CarlaSetup"), ("carmaker", "CarMakerSetup"),
                          ("datalog", "DataLogSetup")):
            if key in doc:
                status[kind] = "on board"
        self.palette_list.set_status(status)

    def _free_spot(self):
        col = self.m.bw * 1.8
        ys = [p[1] for p in self.positions.values() if abs(p[0] - col) < self.m.bw / 2] or [-90]
        return (col, max(ys) + self.m.bh + 28)

    def _route_all(self):
        rects = {k: it.rect() for k, it in self.items.items()}
        leftmost = min((r.center().x() for r in rects.values()), default=0)
        placed = []
        order = sorted(self.wire_items.values(),
                       key=lambda wi: (wi.wire.side, rects[wi.wire.b].top()))
        for wi in order:
            a, b = rects[wi.wire.a], rects[wi.wire.b]
            others = [r for k, r in rects.items() if k not in (wi.wire.a, wi.wire.b)]
            path = route(a, b, others, left=a.center().x() <= leftmost + 1)
            pos = None
            if wi.label.text:
                r = place_label(path, wi.label.size, list(rects.values()) + placed)
                placed.append(r)
                pos = r.topLeft()
            wi.set_route(path, pos)

    def block_moved(self, bid, pos):
        if self._syncing:
            return
        self.positions[bid] = (pos.x(), pos.y())
        self._route_all()

    def save_layout(self):
        if self.model and self.model.path:
            try:
                sm.save_layout(self.model.path, self.positions)
            except OSError:
                pass

    def _refresh_text(self):
        bar = self.preview.verticalScrollBar().value()
        try:
            text = self.model.rendered()
            changed = set(self.model.changed_lines())
            checks = self.model.checks()
        except sm.ModelError as exc:
            text, changed, checks = self.model.text, set(), [("error", str(exc), None)]
        self.preview.setPlainText(text)
        sels = []
        hl = QColor("#4A3B10") if style.is_dark(self) else QColor("#FFF3C4")
        doc = self.preview.document()
        for n in sorted(changed):
            blk = doc.findBlockByNumber(n)
            if not blk.isValid():
                continue
            s = QTextEdit.ExtraSelection()
            s.format.setBackground(hl)
            s.format.setProperty(QTextFormat.Property.FullWidthSelection, True)
            s.cursor = QTextCursor(blk)
            sels.append(s)
        self.preview.setExtraSelections(sels)
        self.preview.verticalScrollBar().setValue(bar)
        fresh = sorted(changed - self._shown_changes)
        self._shown_changes = changed
        if fresh:                         # bring the line just edited into view
            self.preview.setTextCursor(QTextCursor(doc.findBlockByNumber(fresh[0])))
            self.preview.centerCursor()
        self.checks = checks
        self.checks_list.clear()
        counts = {}
        for level, msg, target in checks:
            counts[level] = counts.get(level, 0) + 1
            it = QListWidgetItem(f"{GLYPH[level]}   {msg}")
            it.setForeground(_level_color(level, self))
            it.setData(Qt.ItemDataRole.UserRole, target)
            if target:
                it.setToolTip("Click to select what it is about")
            self.checks_list.addItem(it)
        parts = [f"{counts[k]} {k}{'s' if counts[k] != 1 else ''}"
                 for k in ("error", "warning") if counts.get(k)]
        self.bottom.setTabText(0, "Checks: " + (", ".join(parts) if parts else "no problems"))
        worst = "error" if counts.get("error") else "warning" if counts.get("warning") else "ok"
        self.bottom.tabBar().setTabTextColor(0, _level_color(worst, self))

    def _update_bar(self):
        m = self.model
        path = m.path if m else ""
        self.path_label.set_path(path)
        self.path_label.setVisible(m is not None)
        self.modified.setVisible(self.dirty)
        for b, why in ((self.save_btn, "Write your changes into the file, in place (Ctrl+S)"),
                       (self.revert_btn, "Throw your changes away and go back to the file")):
            b.setEnabled(self.dirty)
            b.setToolTip(why if self.dirty else "Nothing to do: no changes since the file was read")
        self.saveas_btn.setEnabled(m is not None)
        self.editor_btn.setEnabled(bool(path) and os.path.isfile(path))
        for w in (self.saveas_btn, self.editor_btn, self.revert_btn, self.save_btn, self.sep):
            w.setVisible(m is not None)
        same = bool(m and path and self._run_path
                    and os.path.normcase(os.path.abspath(path)) == os.path.normcase(os.path.abspath(self._run_path)))
        self.use_btn.setVisible(bool(m and path) and not same)
        self.run_note.setVisible(same)
        self.run_note.setText(style.span("✓", style.ok_color(self)) + " " +
                              style.note("The Run tab runs this file", self))
        self.dirtyChanged.emit(self.dirty)

    # ------------------------------------------------------------------ selection
    def select(self, item_id):
        if item_id is None:
            return
        self.selected = item_id
        self._syncing = True
        for k, it in {**self.items, **self.wire_items}.items():
            it.setSelected(k == item_id)
        self._syncing = False
        self._build_inspector()

    def _on_selection(self):
        if self._syncing:
            return
        sel = self.scene.selectedItems()
        new = None
        if sel:
            it = sel[-1]
            new = it.block.id if isinstance(it, BlockItem) else it.wire.id
        if new != self.selected:
            self.selected = new
            self._build_inspector()

    def block_menu(self, bid, screen_pos):
        if self.model is None:
            return
        self.select(bid)
        b = self.model.block(bid)
        menu = QMenu(self)
        if b.toggle:
            on = b.enabled
            menu.addAction("Switch off" if on else "Switch on",
                           lambda: self.set_enabled(bid, not on))
        for w in [w for w in self.model.graph()[1] if not w.side and w.b == bid]:
            menu.addAction(f"Edit what it receives (port {w.port})", lambda wid=w.id: self.select(wid))
        if b.deletable:
            menu.addAction("Remove from scenario...", self.delete_selected)
        else:
            act = menu.addAction("Cannot be removed")
            act.setEnabled(False)
        menu.exec(screen_pos)

    # ------------------------------------------------------------------ edits
    def edited(self, select=None, rebuild=False):
        self.refresh(select=select)
        if rebuild or select is not None:
            QTimer.singleShot(0, self._build_inspector)

    def set_enabled(self, bid, on):
        if self.model is not None and self.model.set_enabled(bid, on):
            self.edited(rebuild=True)

    def _on_drop(self, kind, pos):
        if self.model is None:
            return
        target = self.model.add_block(kind)
        blocks = {b.id for b in self.model.graph()[0]}
        new = target if target in blocks else next(
            (w.b for w in self.model.graph()[1] if w.id == target), None)
        if new and new not in self.positions and pos is not None:
            self.positions[new] = (pos.x() - self.m.bw / 2, pos.y() - self.m.bh / 2)
        self.edited(select=new if new in blocks else target)

    def _name(self, item_id):
        blocks, wires = self.model.graph()
        names = {b.id: b.title for b in blocks}
        if item_id in names:
            return names[item_id]
        w = next((x for x in wires if x.id == item_id), None)
        return f"the link to {names.get(w.b, w.b)} on port {w.port}" if w else item_id

    def _confirm(self, title, text):
        box = QMessageBox(QMessageBox.Icon.Question, title, text, parent=self)
        rm = box.addButton("Remove", QMessageBox.ButtonRole.DestructiveRole)
        box.addButton(QMessageBox.StandardButton.Cancel)
        box.setTextFormat(Qt.TextFormat.RichText)
        box.exec()
        return box.clickedButton() is rm

    def delete_selected(self):
        if self.model is None or self.selected is None:
            return
        sel = self.selected
        effects = self.model.delete_effects(sel)
        block = self.model.block(sel)
        if not effects:
            why = block.fixed if block is not None and block.fixed else \
                "This link is drawn from the blocks it joins; edit or remove those instead."
            self.board.show_toast(f"<b>{html.escape(self._name(sel))}</b> cannot be removed. {why}")
            return
        name = self._name(sel)
        items = "".join(f"<li>{html.escape(e)}</li>" for e in effects)
        tail = ("<p>To keep its settings but not run it, switch it off instead.</p>"
                if block is not None and block.toggle and block.enabled else "")
        if not self._confirm(f"Remove {name}",
                             f"<p>Remove <b>{html.escape(name)}</b> from the scenario?</p>"
                             f"<p>This takes out of the yaml:</p><ul>{items}</ul>{tail}"):
            return
        if self.model.delete(sel):
            self.edited(rebuild=True)

    def save(self):
        if self.model is None or not self.model.path:
            return self.save_as()
        if not self.dirty:
            return self.model.path
        try:
            path = self.model.save()
        except (OSError, sm.ModelError) as exc:
            QMessageBox.critical(self, "FIXS", f"Could not save:\n{exc}")
            return None
        self.save_layout()
        self.refresh()
        self.saved.emit(path)
        return path

    def save_as(self):
        if self.model is None:
            return None
        start = self.model.path or ""
        path, _ = QFileDialog.getSaveFileName(self, "Save scenario as", start,
                                              "Scenario yaml (*.yaml *.yml)")
        if not path:
            return None
        try:
            path = self.model.save(os.path.normpath(path))
        except (OSError, sm.ModelError) as exc:
            QMessageBox.critical(self, "FIXS", f"Could not save:\n{exc}")
            return None
        self.save_layout()
        self.refresh()
        self.saved.emit(path)
        return path

    def revert(self):
        if self.model is not None:
            self.model.revert()
            self.edited(rebuild=True)

    def use_in_run(self):
        if self.model is None:
            return
        path = self.save() if self.dirty else self.model.path
        if path:
            self._run_path = path
            self._update_bar()
            self.useInRun.emit(path)

    def _open_in_editor(self):
        from PySide6.QtCore import QUrl
        from PySide6.QtGui import QDesktopServices
        if self.model and self.model.path:
            QDesktopServices.openUrl(QUrl.fromLocalFile(self.model.path))

    # ------------------------------------------------------------------ inspector
    def _build_inspector(self):
        keep = getattr(self, "_insp_for", None) == self.selected
        scroll = self.inspector.verticalScrollBar().value() if keep else 0
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(10, 4, 10, 10)
        lay.setSpacing(10)
        m = self.model
        if m is not None:
            blocks, wires = m.graph()
            block = next((b for b in blocks if b.id == self.selected), None)
            wire = next((x for x in wires if x.id == self.selected), None)
            if block is not None:
                self._block_inspector(lay, block)
            elif wire is not None:
                self._wire_inspector(lay, wire)
            else:
                self._scenario_inspector(lay)
        lay.addStretch(1)
        self.inspector.setWidget(w)
        self._insp_for = self.selected
        if keep:
            QTimer.singleShot(0, lambda: self.inspector.verticalScrollBar().setValue(scroll))

    def _header(self, lay, title, kind, keys, purpose, block=None):
        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(Chip(KIND_COLOR.get(kind, "#64748B")), 0, Qt.AlignmentFlag.AlignVCenter)
        row.addWidget(style.heading(html.escape(title), 3), 1)
        if block is not None and block.toggle:
            sec, key, _d = block.toggle
            sw = Switch(block.enabled, f"Switch {title} on or off ({sec}.{key})")
            sw.toggled.connect(lambda on, bid=block.id: self.set_enabled(bid, on))
            row.addWidget(sw, 0, Qt.AlignmentFlag.AlignVCenter)
        lay.addLayout(row)
        head = QVBoxLayout()
        head.setSpacing(4)
        if keys:
            k = style.help_label(html.escape(keys))
            head.addWidget(k)
        if purpose:
            p = QLabel(purpose)
            p.setWordWrap(True)
            head.addWidget(p)
        lay.addLayout(head)
        if block is not None:
            if block.toggle and not block.enabled:
                lay.addWidget(self._banner("Switched off. Its settings stay in the yaml; a run "
                                           "does not use it. Use the switch to turn it on."))
            if block.fixed:
                lay.addWidget(style.help_label("Always part of a scenario. " + block.fixed))
            if block.kind in sm.SHARED_TOGGLE:
                lay.addWidget(style.help_label(sm.SHARED_TOGGLE[block.kind]))

    def _banner(self, text, level="warning"):
        lab = QLabel(text)
        lab.setWordWrap(True)
        c = _level_color(level, self)
        lab.setStyleSheet(f"border:1px solid {c.name()}; border-radius:5px; padding:6px 8px;")
        return lab

    def _group(self, lay, title, fields=(), folded=False):
        """A titled box; `folded` groups open on a click and stay open across rebuilds."""
        box = QFrame()
        box.setFrameShape(QFrame.Shape.StyledPanel)
        v = QVBoxLayout(box)
        v.setContentsMargins(10, 8, 10, 10)
        v.setSpacing(4)
        body = QWidget()
        bl = QVBoxLayout(body)
        bl.setContentsMargins(0, 4, 0, 0)
        bl.setSpacing(4)
        if folded:
            btn = QToolButton()
            btn.setText(title)
            btn.setAutoRaise(True)
            btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            f = btn.font()
            f.setWeight(QFont.Weight.DemiBold)
            btn.setFont(f)
            opened = title.split(":")[0] in self._open_groups
            btn.setArrowType(Qt.ArrowType.DownArrow if opened else Qt.ArrowType.RightArrow)
            body.setVisible(opened)

            def flip(_c=False, b=btn, t=title.split(":")[0], bd=body):
                on = not bd.isVisible()
                b.setArrowType(Qt.ArrowType.DownArrow if on else Qt.ArrowType.RightArrow)
                bd.setVisible(on)
                (self._open_groups.add if on else self._open_groups.discard)(t)
            btn.clicked.connect(flip)
            v.addWidget(btn)
        else:
            v.addWidget(style.caption(title))
        for f in fields:
            self._field_row(bl, f)
        v.addWidget(body)
        lay.addWidget(box)
        return bl

    def _field_row(self, lay, f):
        m = self.model
        present = m.has(f.sec, f.key)
        val = m.get(f.sec, f.key)
        default = ", ".join(map(str, f.default)) if isinstance(f.default, list) else f.default
        tip = (f"{f.help}\n\n{f.sec}.{f.key}" +
               ("" if present else f"  (not set: uses {default if default not in ('', None) else 'nothing'})"))
        keytxt = html.escape(f.key + ("" if present else " · not set"))
        caption = (html.escape(f.label).replace(" ", "&nbsp;")    # the label never breaks
                   + f"&nbsp;&nbsp; {style.note(keytxt, self)}")
        if f.typ == "bool":
            box = QCheckBox()
            box.setChecked(sm._flag(val, f.default))
            box.setToolTip(tip)
            box.toggled.connect(lambda on, s=f.sec, k=f.key: self._set(s, k, on))
            cap = ClickLabel(caption, box)
            cap.setToolTip(tip)
            row = QHBoxLayout()
            row.setSpacing(6)
            row.addWidget(box, 0, Qt.AlignmentFlag.AlignTop)
            row.addWidget(cap, 1)
            lay.addLayout(row)
            lay.addSpacing(2)
            return box
        cap = QLabel(caption)
        cap.setWordWrap(True)
        cap.setToolTip(tip)
        lay.addWidget(cap)
        if f.typ == "enum":
            box = style.wide_combo(QComboBox(), min_chars=8)
            for c in f.choices:
                box.addItem(c or "(not set)", c)
            cur = str(val) if present else f.default
            i = box.findData(cur)
            if i < 0:
                box.addItem(str(cur), cur)
                i = box.count() - 1
            box.setCurrentIndex(i)
            box.setToolTip(tip)
            box.activated.connect(lambda _i, b=box, s=f.sec, k=f.key:
                                  self._set(s, k, b.currentData() or None))
            lay.addWidget(box)
            lay.addSpacing(4)
            return box
        edit = QLineEdit()
        if f.typ == "list":
            edit.setText(", ".join(map(str, val)) if isinstance(val, list) else (str(val) if present else ""))
            edit.setPlaceholderText(", ".join(map(str, f.default)) if f.default else "comma-separated")
        else:
            edit.setText("" if not present else str(val))
            edit.setPlaceholderText(f"default {f.default}" if f.default not in ("", None) else "not set")
        edit.setToolTip(tip)
        bad = style.bad_color(self).name()

        def commit(e=edit, typ=f.typ, s=f.sec, k=f.key, was=val if present else None):
            t = e.text().strip()
            if not t:
                value = None
            elif typ in ("int", "float"):
                try:
                    value = int(t) if typ == "int" else float(t)
                except ValueError:
                    e.setStyleSheet(f"color:{bad};")
                    e.setToolTip(f"Not a number. {tip}")
                    return
                if typ == "float" and value.is_integer() and isinstance(was, int):
                    value = int(value)
            elif typ == "list":
                value = _parse_list(t)
            else:
                value = t
            e.setStyleSheet("")
            if value != was:
                self._set(s, k, value)
        edit.editingFinished.connect(commit)
        lay.addWidget(edit)
        lay.addSpacing(4)
        return edit

    def _set(self, sec, key, value):
        self.model.set(sec, key, value)
        self.edited()

    def _scenario_inspector(self, lay):
        m = self.model
        blocks, wires = m.graph()
        self._header(lay, "Scenario", "hub", "", "")
        lay.addWidget(style.help_label(
            "Click a block or a wire on the board to edit it, or click empty board to come "
            "back here. Drag a component from the left to add it. Select a block and press "
            "Delete to remove it. Drag empty board to pan; Ctrl+wheel zooms."))
        counts = {}
        for level, _msg, _t in getattr(self, "checks", []):
            counts[level] = counts.get(level, 0) + 1
        links = len([w for w in wires if not w.side])
        bits = [f"{len(blocks)} blocks", f"{links} client link{'s' if links != 1 else ''}"]
        state = (style.span(f"{counts['error']} error{'s' if counts['error'] != 1 else ''}",
                            style.bad_color(self)) if counts.get("error") else
                 style.span(f"{counts['warning']} warning{'s' if counts['warning'] != 1 else ''}",
                            style.warn_color(self)) if counts.get("warning") else
                 style.span("no problems found", style.ok_color(self)))
        s = QLabel(" · ".join(bits) + " · " + state)
        s.setWordWrap(True)
        lay.addWidget(s)
        self._group(lay, "Run", sm.RUN_FIELDS)
        self._group(lay, "Ego vehicle", sm.EGO_FIELDS)
        lay.addWidget(style.help_label("The ego is described once (EgoSetup) for every "
                                       "component that drives or shows it."))

    def _block_inspector(self, lay, b):
        m = self.model
        keys = {"traffic": "SimulationSetup · SumoSetup", "hub": "SimulationSetup",
                "carla": "CarlaSetup · EgoSetup", "carmaker": "CarMakerSetup",
                "xil": "XilSetup", "app": "ApplicationSetup", "datalog": "DataLogSetup",
                "view": "ViewSetup"}
        self._header(lay, b.title, b.kind, keys.get(b.kind, ""), sm.PURPOSE.get(b.kind, ""), b)
        sumo = str(m.get("SimulationSetup", "SelectedTrafficSimulator", "SUMO")).upper() == "SUMO"
        for title, folded, fields in sm.GROUPS.get(b.kind, []):
            if b.kind == "traffic" and not sumo and fields and fields[0].sec == "SumoSetup":
                continue
            body = self._group(lay, title, fields, folded)
            if b.kind == "carla" and title.startswith("Server"):
                host = str(m.get("CarlaSetup", "CarlaServerIP", "127.0.0.1"))
                body.addWidget(style.help_label(
                    "On this machine: FIXS launches CARLA when the run starts." if sm.is_local(host)
                    else f"Remote: CARLA must already be running on {html.escape(host)}; "
                         f"FIXS connects to it."))
        if b.kind == "hub":
            self._fields_box(lay)
        elif b.kind == "view":
            self._views_box(lay)
        if b.kind == "carla":
            lay.addWidget(style.help_label("Views and the data log are blocks of their own; "
                                           "they attach to CARLA on the board."))
        clients = [w for w in m.graph()[1] if not w.side and w.b == b.id]
        if b.kind in ("app", "xil", "carla", "carmaker"):
            lay.addWidget(style.help_label(
                "What it receives from TrafficLayer (vehicles, signals, detectors) is set on "
                "its link." if clients else "It has no link to TrafficLayer yet."))
        for w in clients:
            lay.addWidget(self._button(f"Edit what it receives (port {w.port})  ›",
                                       lambda wid=w.id: self.select(wid), ""))
        if b.deletable:
            lay.addSpacing(6)
            dl = self._button("Remove from scenario...", self.delete_selected,
                              "Takes its section out of the yaml; asks first. Delete key on "
                              "the board does the same.")
            dl.setStyleSheet(f"color:{style.bad_color(self).name()};")
            lay.addWidget(dl, 0, Qt.AlignmentFlag.AlignLeft)

    def _fields_box(self, lay):
        have = set(self.model.fields())
        set_ = self.model.has("SimulationSetup", "VehicleMessageField")
        title = f"Vehicle message fields: {len(have)} of {len(sm.MESSAGE_FIELDS)}"
        bl = self._group(lay, title, (), folded=True)
        bl.addWidget(style.help_label(
            "VehicleMessageField: one list every client receives. id, speed and speedDesired "
            "or accelerationDesired are required." + ("" if set_ else
                                                      " Not set: the default five are used.")))
        for f in sm.MESSAGE_FIELDS:
            cb = QCheckBox(f)
            cb.setChecked(f in have)
            if f in ("id", "speed", "speedDesired", "accelerationDesired"):
                cb.setToolTip("required" if f in ("id", "speed") else
                              "speedDesired or accelerationDesired is required")
            cb.toggled.connect(lambda on, name=f: self._toggle_field(name, on))
            bl.addWidget(cb)

    def _toggle_field(self, name, on):
        f = self.model.fields()
        f = f + [name] if on and name not in f else [x for x in f if x != name or on]
        self.model.set_fields(f)
        self.edited()

    def _views_box(self, lay):
        views = self.model.get("ViewSetup", "Views")
        views = views if isinstance(views, list) else []
        for i, v in enumerate(views):
            if not isinstance(v, dict):
                continue
            box = QFrame()
            box.setFrameShape(QFrame.Shape.StyledPanel)
            vl = QVBoxLayout(box)
            vl.setContentsMargins(10, 8, 10, 10)
            head = QHBoxLayout()
            head.addWidget(style.caption(html.escape(f"View {i + 1}: {v.get('Name') or v.get('Type') or ''}")), 1)
            sw = Switch(sm._flag(v.get("Enable"), True), "Show this view in a run (Enable)")
            sw.toggled.connect(lambda on, n=i: self._set_view(n, "Enable", on, rebuild=True))
            head.addWidget(sw)
            vl.addLayout(head)
            for key, label, choices in (("Name", "Name", None),
                                        ("Simulator", "Drawn by", ("carla", "sumo")),
                                        ("Type", "Camera", ("spectator", "bev", "chase", "driver",
                                                            "follow", "fixed")),
                                        ("Target", "Follows vehicle", None)):
                cap = QLabel(f"{label}&nbsp;&nbsp;{style.note(key, self)}")
                cap.setWordWrap(True)
                vl.addWidget(cap)
                if choices:
                    w = style.wide_combo(QComboBox(), min_chars=8)
                    w.addItems(list(choices))
                    if str(v.get(key, "")) and w.findText(str(v.get(key))) < 0:
                        w.addItem(str(v.get(key)))
                    w.setCurrentText(str(v.get(key, choices[0])))
                    w.activated.connect(lambda _i, ww=w, k=key, n=i: self._set_view(n, k, ww.currentText()))
                else:
                    w = QLineEdit(str(v.get(key, "")))
                    w.editingFinished.connect(lambda ww=w, k=key, n=i: self._set_view(n, k, ww.text()))
                vl.addWidget(w)
            rm = self._button("Remove this view", lambda n=i: self._remove_view(n), "", flat=True)
            vl.addWidget(rm, 0, Qt.AlignmentFlag.AlignLeft)
            lay.addWidget(box)
        lay.addWidget(self._button("+ Add a view", lambda: (self.model.add_block("view"),
                                                            self.edited(rebuild=True)), ""),
                      0, Qt.AlignmentFlag.AlignLeft)

    def _set_view(self, n, key, value, rebuild=False):
        views = self.model.get("ViewSetup", "Views")
        if str(views[n].get(key)) == str(value) and key != "Enable":
            return
        views[n][key] = value
        self.model.set("ViewSetup", "Views", views)
        self.edited(rebuild=rebuild)

    def _remove_view(self, n):
        views = self.model.get("ViewSetup", "Views")
        views.pop(n)
        if views:
            self.model.set("ViewSetup", "Views", views)
        else:
            self.model.doc.pop("ViewSetup", None)
        self.edited(rebuild=True)

    def _wire_inspector(self, lay, w):
        m = self.model
        blocks = {b.id: b for b in m.graph()[0]}
        if w.side:
            if w.id == "w:traffic":
                self._header(lay, "Traffic simulator link", "traffic",
                             "SimulationSetup.TrafficSimulatorIP / TrafficSimulatorPort",
                             "How TrafficLayer reaches the traffic simulator. Every scenario "
                             "has this link.")
                self._group(lay, "Connection", sm.TRAFFIC_LINK)
            else:
                b = blocks.get(w.b)
                src = blocks.get(w.a)
                self._header(lay, f"{b.title} link", b.kind, "",
                             f"Shows that {src.title} is the component that runs the "
                             f"{b.title.lower()}. Nothing to set on the link itself.")
                lay.addWidget(self._button(f"Edit {b.title}  ›", lambda: self.select(w.b), ""),
                              0, Qt.AlignmentFlag.AlignLeft)
            return
        target = blocks.get(w.b)
        name = target.title if target else w.b
        self._header(lay, f"Link to {name}", target.kind if target else "app",
                     f"{w.section} subscriptions on port {w.port}",
                     f"What {name} receives from TrafficLayer on this port. Each row is one "
                     f"subscription entry in {w.section}.")
        if not w.enabled:
            lay.addWidget(self._banner(f"{w.section} is switched off, so a run does not serve "
                                       f"this link. It stays in the yaml."))
        bl = self._group(lay, "Client address")
        bl.addWidget(style.help_label("The ip and port written into every subscription of "
                                      "this link."))
        row = QHBoxLayout()
        ip = QLineEdit(w.ip)
        ip.setToolTip("ip of each subscription")
        port = QLineEdit(str(w.port))
        port.setToolTip("port of each subscription")
        port.setMaximumWidth(port.fontMetrics().horizontalAdvance("000000") + 24)
        bad = style.bad_color(self).name()

        def commit():
            try:
                p = int(port.text())
            except ValueError:
                port.setStyleSheet(f"color:{bad};")
                return
            if (ip.text().strip(), p) != (w.ip, w.port):
                new = m.set_endpoint(w.id, ip.text().strip(), p)
                self.edited(select=new)
        ip.editingFinished.connect(commit)
        port.editingFinished.connect(commit)
        row.addWidget(ip, 1)
        row.addWidget(QLabel(":"))
        row.addWidget(port)
        bl.addLayout(row)
        for sk in sm.SUB_KEYS:
            refs = [r for r in w.refs if r[1] == sk]
            title, noun, helptext = SUB_GROUP[sk]
            gl = self._group(lay, f"{title}")
            gl.addWidget(style.help_label(f"{sk} · {helptext}"))
            for ref in refs:
                sec, _sk, i, _j = ref
                sub = m.subs(sec, sk)[i]
                r = QHBoxLayout()
                typ = QComboBox()
                types = list(sm.SUB_TYPES[sk])
                if str(sub.get("type")) not in types:
                    types.append(str(sub.get("type")))
                typ.addItems(types)
                typ.setCurrentText(str(sub.get("type")))
                typ.setToolTip("Subscription type")
                attr = QLineEdit(attr_to_text(sub.get("attribute")))
                attr.setPlaceholderText("key: value, value; key: value")
                attr.setToolTip("key: value, value; key: value. Keys for this type: "
                                + ", ".join(sm.SUB_TYPES[sk].get(str(sub.get('type')), ())))
                attr.setCursorPosition(0)
                typ.activated.connect(lambda _i, t=typ, s=sec, k=sk, n=i: (
                    m.update_sub(s, k, n, sub_type=t.currentText()), self.edited()))
                attr.editingFinished.connect(lambda a=attr, s=sec, k=sk, n=i, old=sub.get("attribute"): (
                    m.update_sub(s, k, n, attribute=text_to_attr(a.text(), old))
                    if text_to_attr(a.text(), old) != old else None, self.edited()))
                rm = QToolButton()
                rm.setText("✕")
                rm.setAutoRaise(True)
                rm.setToolTip("Remove this subscription from this link")
                rm.clicked.connect(lambda _c=False, rf=ref: (m.remove_ref(rf), self.edited(rebuild=True)))
                r.addWidget(typ)
                r.addWidget(attr, 1)
                r.addWidget(rm)
                gl.addLayout(r)
                others = [p for p in (sub.get("port") or []) if p != w.port]
                if others:
                    warn = QLabel(f"Shared with port {', '.join(map(str, others))}: a change "
                                  f"here changes it there too.")
                    warn.setWordWrap(True)
                    warn.setStyleSheet(f"color:{style.warn_color(self).name()};")
                    gl.addWidget(warn)
            if not refs:
                gl.addWidget(QLabel(style.note("None.", self)))
            gl.addWidget(self._button(f"+ Add {noun}", lambda k=sk: (m.add_sub(w.id, k),
                                                                      self.edited(rebuild=True)),
                                      "", flat=True), 0, Qt.AlignmentFlag.AlignLeft)
        lay.addWidget(style.help_label("The vehicle message fields are one list for every "
                                       "client: set them on the TrafficLayer block."))
        dl = self._button("Remove this link...", self.delete_selected,
                          "Takes its subscriptions out of the yaml; asks first")
        dl.setStyleSheet(f"color:{style.bad_color(self).name()};")
        lay.addWidget(dl, 0, Qt.AlignmentFlag.AlignLeft)
