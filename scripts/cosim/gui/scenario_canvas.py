"""
gui/scenario_canvas.py - the Scenario tab's board (#142): the scenario yaml drawn as
blocks and wires, an inspector for what is selected, the yaml it saves, and checks.

Every edit goes through scenario_model, which owns the yaml; this file is widgets only.
"""
import os

from PySide6.QtCore import QMimeData, QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import (QBrush, QColor, QDrag, QFont, QFontDatabase, QPainter,
                           QPainterPath, QPainterPathStroker, QPalette, QPen, QTextCursor,
                           QTextFormat)
from PySide6.QtWidgets import (QCheckBox, QComboBox, QFileDialog, QFormLayout, QFrame,
                               QGraphicsItem, QGraphicsObject, QGraphicsPathItem,
                               QGraphicsScene, QGraphicsSimpleTextItem, QGraphicsView,
                               QGridLayout, QHBoxLayout, QLabel, QLineEdit, QListWidget,
                               QListWidgetItem, QMessageBox, QPlainTextEdit, QPushButton,
                               QScrollArea, QSplitter, QStackedWidget, QTextEdit,
                               QVBoxLayout, QWidget)

from . import scenario_model as sm

BW, BH = 160, 52
MIME = "application/x-fixs-block"
KIND_COLOR = {"traffic": "#0E7490", "hub": "#111827", "app": "#7C3AED", "carla": "#1F6FEB",
              "carla_server": "#1F6FEB", "carmaker": "#B45309", "xil": "#B45309",
              "datalog": "#4B5563", "view": "#4B5563"}
LEVEL = {"error": ("✕", "#C62828"), "warning": ("!", "#A15C00"), "info": ("i", "#5F6B7A"),
         "ok": ("✓", "#2E7D32")}
SUB_SHORT = {"VehicleSubscription": "Vehicle", "SignalSubscription": "Signal",
             "DetectorSubscription": "Detector"}


def _mono():
    f = QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont)
    f.setStyleHint(QFont.StyleHint.Monospace)
    return f


def _dark(w):
    return w.palette().color(QPalette.ColorRole.Window).lightness() < 128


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
# Board items
# --------------------------------------------------------------------------- #
class BlockItem(QGraphicsObject):
    def __init__(self, canvas, block):
        super().__init__()
        self.canvas, self.block = canvas, block
        self.setFlags(QGraphicsItem.GraphicsItemFlag.ItemIsMovable
                      | QGraphicsItem.GraphicsItemFlag.ItemIsSelectable
                      | QGraphicsItem.GraphicsItemFlag.ItemSendsGeometryChanges)
        self.setCursor(Qt.CursorShape.SizeAllCursor)
        self.setZValue(2)

    def boundingRect(self):
        return QRectF(-2, -2, BW + 4, BH + 4)

    def paint(self, p, _opt, _w=None):
        b, pal = self.block, self.canvas.palette()
        color = QColor(KIND_COLOR.get(b.kind, "#4B5563"))
        hub = b.kind == "hub"
        if not b.enabled:
            color = QColor("#9CA3AF")
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        fill = QColor("#111827") if hub else pal.color(QPalette.ColorRole.Base)
        pen = QPen(QColor("#D97706") if self.isSelected() else color, 3 if self.isSelected() else 1.6)
        if not b.enabled:
            pen.setStyle(Qt.PenStyle.DashLine)
        p.setPen(pen)
        p.setBrush(fill)
        p.drawRoundedRect(QRectF(0, 0, BW, BH), 10, 10)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(color)
        p.drawRoundedRect(QRectF(8, 8, 6, BH - 16), 3, 3)
        text = QColor("white") if hub else (pal.color(QPalette.ColorRole.Text) if b.enabled
                                            else QColor("#9CA3AF"))
        f = QFont(self.canvas.font())
        f.setBold(True)
        f.setPointSizeF(f.pointSizeF() + 1)
        p.setFont(f)
        p.setPen(text)
        fm = p.fontMetrics()
        p.drawText(QPointF(22, 22), fm.elidedText(b.title, Qt.TextElideMode.ElideRight, BW - 28))
        f2 = QFont(self.canvas.font())
        f2.setPointSizeF(max(7.0, f2.pointSizeF() - 1))
        p.setFont(f2)
        p.setPen(QColor("#CBD5E1") if hub else QColor("#6B7280"))
        p.drawText(QPointF(22, 40), p.fontMetrics().elidedText(b.subtitle, Qt.TextElideMode.ElideRight,
                                                               BW - 28))

    def itemChange(self, change, value):
        if change == QGraphicsItem.GraphicsItemChange.ItemPositionHasChanged:
            self.canvas.block_moved(self.block.id, self.pos())
        return super().itemChange(change, value)

    def mouseReleaseEvent(self, ev):
        super().mouseReleaseEvent(ev)
        self.canvas.save_layout()


class WireItem(QGraphicsPathItem):
    def __init__(self, canvas, wire):
        super().__init__()
        self.canvas, self.wire = canvas, wire
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setZValue(1)
        self.label = QGraphicsSimpleTextItem(self)
        f = QFont(canvas.font())
        f.setPointSizeF(max(7.0, f.pointSizeF() - 1))
        self.label.setFont(f)

    def route(self, a, b):
        """Stacked blocks join bottom to top; others side to side."""
        ac, bc = a + QPointF(BW / 2, BH / 2), b + QPointF(BW / 2, BH / 2)
        path = QPainterPath()
        if abs(bc.x() - ac.x()) < BW and abs(bc.y() - ac.y()) > BH:
            down = bc.y() > ac.y()
            p1 = QPointF(ac.x(), a.y() + (BH if down else 0))
            p2 = QPointF(bc.x(), b.y() + (0 if down else BH))
            my = (p1.y() + p2.y()) / 2
            path.moveTo(p1)
            path.cubicTo(QPointF(p1.x(), my), QPointF(p2.x(), my), p2)
            lab = QPointF(p1.x() + 8, my - 8)
            anchor_end = False
        else:
            right = bc.x() >= ac.x()
            p1 = QPointF(a.x() + (BW if right else 0), ac.y())
            p2 = QPointF(b.x() + (0 if right else BW), bc.y())
            mx = (p1.x() + p2.x()) / 2
            path.moveTo(p1)
            path.cubicTo(QPointF(mx, p1.y()), QPointF(mx, p2.y()), p2)
            if self.wire.side:
                lab, anchor_end = QPointF(mx, (p1.y() + p2.y()) / 2 + 4), False
            else:
                lab, anchor_end = QPointF(p2.x() - (6 if right else -6), p2.y() - 22), right
        self.setPath(path)
        self.label.setText(self.wire.label)
        w = self.label.boundingRect().width()
        self.label.setPos(lab - QPointF(w if anchor_end else (w / 2 if self.wire.side else 0), 0))
        self.restyle()

    def restyle(self):
        sel = self.isSelected()
        color = QColor("#D97706") if sel else QColor("#6B7280" if self.wire.enabled else "#B8BDC5")
        pen = QPen(color, 3 if sel else 2)
        if not self.wire.enabled:
            pen.setStyle(Qt.PenStyle.DashLine)
        self.setPen(pen)
        self.label.setBrush(QBrush(QColor("#B45309") if sel else self.canvas.palette().color(
            QPalette.ColorRole.Text)))

    def shape(self):
        s = QPainterPathStroker()
        s.setWidth(14)
        return s.createStroke(self.path())

    def itemChange(self, change, value):
        if change == QGraphicsItem.GraphicsItemChange.ItemSelectedHasChanged:
            self.restyle()
        return super().itemChange(change, value)


class Board(QGraphicsView):
    dropped = Signal(str, QPointF)
    deleteRequested = Signal()

    def __init__(self, scene):
        super().__init__(scene)
        self.setAcceptDrops(True)
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setDragMode(QGraphicsView.DragMode.RubberBandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)

    def drawBackground(self, p, rect):
        pal = self.palette()
        p.fillRect(rect, pal.color(QPalette.ColorRole.Base).darker(103))
        p.setPen(QPen(pal.color(QPalette.ColorRole.Mid), 1.2))
        step = 18
        x0, y0 = int(rect.left()) - int(rect.left()) % step, int(rect.top()) - int(rect.top()) % step
        for x in range(x0, int(rect.right()) + step, step):
            for y in range(y0, int(rect.bottom()) + step, step):
                p.drawPoint(x, y)

    def wheelEvent(self, ev):
        if ev.modifiers() & Qt.KeyboardModifier.ControlModifier:
            f = 1.15 if ev.angleDelta().y() > 0 else 1 / 1.15
            self.scale(f, f)
        else:
            super().wheelEvent(ev)

    def keyPressEvent(self, ev):
        if ev.key() in (Qt.Key.Key_Delete, Qt.Key.Key_Backspace):
            self.deleteRequested.emit()
        else:
            super().keyPressEvent(ev)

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


class Palette(QListWidget):
    activatedKind = Signal(str)

    def __init__(self):
        super().__init__()
        self.setDragEnabled(True)
        self.setSpacing(2)
        for kind, title, hint in sm.PALETTE:
            it = QListWidgetItem(f"{title}\n{hint}")
            it.setData(Qt.ItemDataRole.UserRole, kind)
            it.setToolTip(f"Drag onto the board, or double-click, to add {title}")
            self.addItem(it)
        self.itemDoubleClicked.connect(lambda it: self.activatedKind.emit(
            it.data(Qt.ItemDataRole.UserRole)))

    def startDrag(self, _actions):
        it = self.currentItem()
        if it is None:
            return
        md = QMimeData()
        md.setData(MIME, it.data(Qt.ItemDataRole.UserRole).encode())
        drag = QDrag(self)
        drag.setMimeData(md)
        drag.exec(Qt.DropAction.CopyAction)


# --------------------------------------------------------------------------- #
# The canvas
# --------------------------------------------------------------------------- #
class ScenarioCanvas(QWidget):
    saved = Signal(str)
    useInRun = Signal(str)
    dirtyChanged = Signal(bool)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.model = None
        self.positions = {}
        self.items, self.wire_items = {}, {}
        self.selected = None
        self._syncing = False
        self._build()
        self.show_empty("No scenario yaml yet.")

    # ------------------------------------------------------------------ layout
    def _build(self):
        self.path_label = QLabel()
        self.path_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.open_btn = QPushButton("Open...")
        self.open_btn.clicked.connect(self.open_dialog)
        self.save_btn = QPushButton("Save")
        self.save_btn.clicked.connect(self.save)
        self.saveas_btn = QPushButton("Save as...")
        self.saveas_btn.clicked.connect(self.save_as)
        self.revert_btn = QPushButton("Revert")
        self.revert_btn.clicked.connect(self.revert)
        self.editor_btn = QPushButton("Open in editor")
        self.editor_btn.clicked.connect(self._open_in_editor)
        self.use_btn = QPushButton("Use in Run tab")
        self.use_btn.setToolTip("Save, then point the Run tab at this yaml")
        self.use_btn.clicked.connect(self.use_in_run)
        top = QHBoxLayout()
        top.addWidget(QLabel("<b>Scenario</b>"))
        top.addWidget(self.path_label, 1)
        for b in (self.open_btn, self.editor_btn, self.revert_btn, self.save_btn,
                  self.saveas_btn, self.use_btn):
            top.addWidget(b)

        self.scene = QGraphicsScene(self)
        self.scene.selectionChanged.connect(self._on_selection)
        self.board = Board(self.scene)
        self.board.dropped.connect(self._on_drop)
        self.board.deleteRequested.connect(self.delete_selected)
        self.palette_list = Palette()
        self.palette_list.activatedKind.connect(lambda k: self._on_drop(k, None))
        self.palette_list.setMinimumWidth(180)
        pal_box = QWidget()
        pl = QVBoxLayout(pal_box)
        pl.setContentsMargins(0, 0, 0, 0)
        pl.addWidget(QLabel("Components"))
        pl.addWidget(self.palette_list)

        self.inspector = QScrollArea()
        self.inspector.setWidgetResizable(True)
        self.inspector.setMinimumWidth(320)

        self.preview = QPlainTextEdit(readOnly=True)
        self.preview.setFont(_mono())
        self.preview.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.checks_list = QListWidget()
        self.checks_list.itemClicked.connect(
            lambda it: self.select(it.data(Qt.ItemDataRole.UserRole)))
        chk = QWidget()
        cl = QVBoxLayout(chk)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.addWidget(QLabel("Checks"))
        cl.addWidget(self.checks_list)
        prev = QWidget()
        pvl = QVBoxLayout(prev)
        pvl.setContentsMargins(0, 0, 0, 0)
        self.preview_label = QLabel("The yaml Save writes (changed lines highlighted)")
        pvl.addWidget(self.preview_label)
        pvl.addWidget(self.preview)

        mid = QSplitter(Qt.Orientation.Horizontal)
        mid.addWidget(pal_box)
        mid.addWidget(self.board)
        mid.addWidget(self.inspector)
        mid.setStretchFactor(1, 1)
        mid.setSizes([150, 700, 340])
        bottom = QSplitter(Qt.Orientation.Horizontal)
        bottom.addWidget(prev)
        bottom.addWidget(chk)
        bottom.setSizes([760, 420])
        split = QSplitter(Qt.Orientation.Vertical)
        split.addWidget(mid)
        split.addWidget(bottom)
        split.setSizes([520, 240])

        self.editor = QWidget()
        el = QVBoxLayout(self.editor)
        el.setContentsMargins(0, 0, 0, 0)
        el.addWidget(split)

        self.empty = QWidget()
        eml = QVBoxLayout(self.empty)
        self.empty_label = QLabel()
        self.empty_label.setWordWrap(True)
        eml.addStretch(1)
        eml.addWidget(self.empty_label, 0, Qt.AlignmentFlag.AlignCenter)
        eml.addStretch(2)

        self.stack = QStackedWidget()
        self.stack.addWidget(self.empty)
        self.stack.addWidget(self.editor)
        lay = QVBoxLayout(self)
        lay.addLayout(top)
        lay.addWidget(self.stack)

    # ------------------------------------------------------------------ loading
    def show_empty(self, text):
        self.model = None
        self.empty_label.setText(f"<p style='font-size:13pt'>{text}</p><p>Pick a scenario on the "
                                 f"Run tab, or use <b>Open...</b> to edit any scenario yaml.</p>")
        self.stack.setCurrentWidget(self.empty)
        self._update_bar()

    def load(self, path):
        try:
            self.model = sm.ScenarioModel.load(path)
        except (OSError, sm.ModelError) as exc:
            self.show_empty(f"Could not read {os.path.basename(path)}: {exc}")
            return False
        blocks, wires = self.model.graph()
        self.positions = sm.auto_layout(blocks, wires)
        self.positions.update({k: v for k, v in sm.load_layout(path).items()})
        self.scene.clear()
        self.items, self.wire_items, self.selected = {}, {}, None
        self.stack.setCurrentWidget(self.editor)
        self.refresh(rebuild_inspector=True)
        QTimer.singleShot(0, self.fit_board)
        return True

    def fit_board(self):
        """Show every block; shrink to fit but never zoom past 100 %."""
        rect = self.scene.itemsBoundingRect().adjusted(-30, -30, 30, 30)
        self.board.resetTransform()
        self.board.fitInView(rect, Qt.AspectRatioMode.KeepAspectRatio)
        if self.board.transform().m11() > 1:
            self.board.resetTransform()
        self.board.centerOn(rect.center())

    def showEvent(self, ev):
        super().showEvent(ev)
        if self.model is not None and not getattr(self, "_fitted", False):
            self._fitted = True
            QTimer.singleShot(0, self.fit_board)

    def open_dialog(self):
        start = os.path.dirname(self.model.path) if self.model and self.model.path else ""
        path, _ = QFileDialog.getOpenFileName(self, "Scenario yaml", start,
                                              "Scenario yaml (*.yaml *.yml)")
        if path and self.confirm_discard():
            self.load(os.path.normpath(path))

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
            self.scene.removeItem(w)
        self.wire_items = {}
        for b in blocks:
            it = self.items.get(b.id)
            if it is None:
                it = self.items[b.id] = BlockItem(self, b)
                self.scene.addItem(it)
            it.block = b
            it.setPos(QPointF(*self.positions[b.id]))
            it.update()
        for w in wires:
            if w.a in self.items and w.b in self.items:
                wi = self.wire_items[w.id] = WireItem(self, w)
                self.scene.addItem(wi)
        self._route_all()
        for k, it in {**self.items, **self.wire_items}.items():
            it.setSelected(k == self.selected)
        self._syncing = False
        if self.selected not in self.items and self.selected not in self.wire_items:
            self.selected = None
            rebuild_inspector = True
        self.scene.setSceneRect(self.scene.itemsBoundingRect().adjusted(-200, -150, 300, 200))
        self._refresh_text()
        if rebuild_inspector:
            self._build_inspector()
        self._update_bar()

    def _free_spot(self):
        ys = [p[1] for p in self.positions.values()] or [0]
        return (540, max(ys) + 90)

    def _route_all(self):
        for wi in self.wire_items.values():
            wi.route(self.items[wi.wire.a].pos(), self.items[wi.wire.b].pos())

    def block_moved(self, bid, pos):
        if self._syncing:
            return
        self.positions[bid] = (pos.x(), pos.y())
        for wi in self.wire_items.values():
            if bid in (wi.wire.a, wi.wire.b):
                wi.route(self.items[wi.wire.a].pos(), self.items[wi.wire.b].pos())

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
        hl = QColor("#4A3B10") if _dark(self) else QColor("#FFF3C4")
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
        fresh = sorted(changed - getattr(self, "_shown_changes", set()))
        self._shown_changes = changed
        if fresh:                         # bring the line just edited into view
            self.preview.setTextCursor(QTextCursor(doc.findBlockByNumber(fresh[0])))
            self.preview.centerCursor()
        self.checks_list.clear()
        for level, msg, target in checks:
            sym, color = LEVEL[level]
            it = QListWidgetItem(f"{sym}  {msg}")
            it.setForeground(QColor(color))
            it.setData(Qt.ItemDataRole.UserRole, target)
            self.checks_list.addItem(it)

    def _update_bar(self):
        m = self.model
        path = m.path if m else ""
        self.path_label.setText((path or "(no file)") + ("   • modified" if self.dirty else ""))
        for b in (self.save_btn, self.revert_btn):
            b.setEnabled(self.dirty)
        self.saveas_btn.setEnabled(m is not None)
        self.use_btn.setEnabled(bool(m and m.path))
        self.editor_btn.setEnabled(bool(path) and os.path.isfile(path))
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

    # ------------------------------------------------------------------ edits
    def edited(self, select=None, rebuild=False):
        self.refresh(select=select, rebuild_inspector=rebuild or select is not None)

    def _on_drop(self, kind, pos):
        if self.model is None:
            return
        target = self.model.add_block(kind)
        blocks = {b.id for b in self.model.graph()[0]}
        new = target if target in blocks else next(
            (w.b for w in self.model.graph()[1] if w.id == target), None)
        if new and new not in self.positions and pos is not None:
            self.positions[new] = (pos.x() - BW / 2, pos.y() - BH / 2)
        self.edited(select=target)

    def delete_selected(self):
        if self.model is None or self.selected is None:
            return
        if self.model.delete(self.selected):
            self.edited(select=None, rebuild=True)

    def save(self):
        if self.model is None or not self.model.path:
            return self.save_as()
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
            self.useInRun.emit(path)

    def _open_in_editor(self):
        from PySide6.QtCore import QUrl
        from PySide6.QtGui import QDesktopServices
        if self.model and self.model.path:
            QDesktopServices.openUrl(QUrl.fromLocalFile(self.model.path))

    # ------------------------------------------------------------------ inspector
    def _build_inspector(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        m = self.model
        if m is None:
            self.inspector.setWidget(w)
            return
        blocks, wires = m.graph()
        block = next((b for b in blocks if b.id == self.selected), None)
        wire = next((x for x in wires if x.id == self.selected), None)
        if block is not None:
            self._block_inspector(lay, block)
        elif wire is not None:
            self._wire_inspector(lay, wire)
        else:
            lay.addWidget(self._title("Nothing selected",
                                      "Click a block or a wire. Drag components in from the left."))
        lay.addStretch(1)
        self.inspector.setWidget(w)

    def _title(self, title, sub=""):
        lab = QLabel(f"<b style='font-size:12pt'>{title}</b>"
                     + (f"<br><span style='color:#6B7280'>{sub}</span>" if sub else ""))
        lab.setWordWrap(True)
        return lab

    def _field(self, spec):
        """A widget for one (section, key, label, type, default, choices) spec."""
        sec, key, label, typ, default, choices = spec
        m = self.model
        present = m.has(sec, key)
        val = m.get(sec, key)
        hint = f"{sec}.{key}"
        if typ == "bool":
            box = QCheckBox(label)
            box.setChecked(sm._flag(val, default))
            box.setToolTip(hint + ("" if present else "  (not set: default)"))
            box.toggled.connect(lambda on: self._set(sec, key, on))
            return None, box
        if typ == "enum":
            box = QComboBox()
            for c in choices:
                box.addItem(c or "(unset)", c)
            cur = str(val) if present else default
            i = box.findData(cur)
            if i < 0:
                box.addItem(str(cur), cur)
                i = box.count() - 1
            box.setCurrentIndex(i)
            box.setToolTip(hint)
            box.activated.connect(lambda _i, b=box: self._set(sec, key, b.currentData() or None))
            return label, box
        edit = QLineEdit()
        if typ == "list":
            edit.setText(", ".join(map(str, val)) if isinstance(val, list) else (str(val) if present else ""))
            edit.setPlaceholderText(", ".join(map(str, default)) if default else "comma-separated")
        else:
            edit.setText("" if not present else str(val))
            edit.setPlaceholderText(f"default {default}" if default not in ("", None) else "not set")
        edit.setToolTip(hint)

        def commit(e=edit):
            t = e.text().strip()
            if not t:
                value = None
            elif typ == "int":
                try:
                    value = int(t)
                except ValueError:
                    e.setStyleSheet("color:#C62828")
                    return
            elif typ == "float":
                try:
                    value = float(t)
                except ValueError:
                    e.setStyleSheet("color:#C62828")
                    return
                value = int(value) if value.is_integer() and isinstance(val, int) else value
            elif typ == "list":
                value = _parse_list(t)
            else:
                value = t
            e.setStyleSheet("")
            if value != (val if present else None):
                self._set(sec, key, value)
        edit.editingFinished.connect(commit)
        return label, edit

    def _set(self, sec, key, value):
        self.model.set(sec, key, value)
        self.edited()

    def _form(self, lay, specs, title=None):
        box = QFrame()
        box.setFrameShape(QFrame.Shape.StyledPanel)
        form = QFormLayout(box)
        if title:
            form.addRow(QLabel(f"<b>{title}</b>"))
        for spec in specs:
            label, widget = self._field(spec)
            if label is None:
                form.addRow(widget)
            else:
                form.addRow(label + ":", widget)
        lay.addWidget(box)

    def _block_inspector(self, lay, b):
        m = self.model
        keys = {"traffic": "SimulationSetup · SumoSetup", "hub": "SimulationSetup (global)",
                "carla": "CarlaSetup · EgoSetup", "carla_server": "CarlaSetup server",
                "carmaker": "CarMakerSetup", "xil": "XilSetup", "app": "ApplicationSetup",
                "datalog": "DataLogSetup", "view": "ViewSetup"}
        lay.addWidget(self._title(b.title, keys.get(b.kind, "")))
        if b.kind == "traffic":
            sumo = str(m.get("SimulationSetup", "SelectedTrafficSimulator", "SUMO")).upper() == "SUMO"
            specs = [s for s in sm.FIELDS["traffic"] if sumo or s[0] != "SumoSetup"]
            self._form(lay, specs)
        elif b.kind == "hub":
            self._form(lay, sm.FIELDS["hub"])
            self._fields_box(lay)
        elif b.kind == "carla":
            self._form(lay, sm.FIELDS["carla"])
            self._form(lay, sm.EGO_FIELDS, "Ego  (EgoSetup)")
            lay.addWidget(QLabel("<span style='color:#6B7280'>Its TrafficLayer port is the "
                                 "wire's port: set it on the wire.</span>", wordWrap=True))
        elif b.kind == "view":
            self._views_box(lay)
        elif b.kind in sm.FIELDS:
            self._form(lay, sm.FIELDS[b.kind])
            if b.kind in ("app", "xil"):
                lay.addWidget(QLabel("<span style='color:#6B7280'>Its subscriptions are on its "
                                     "wire to TrafficLayer.</span>", wordWrap=True))
        clients = [w for w in m.graph()[1] if not w.side and w.b == b.id]
        for w in clients:
            btn = QPushButton(f"Edit the link on :{w.port}")
            btn.clicked.connect(lambda _c=False, wid=w.id: self.select(wid))
            lay.addWidget(btn)
        if b.deletable:
            on = b.enabled and b.kind in ("carla", "carmaker")
            dl = QPushButton("Switch off" if on else "Delete")
            dl.setToolTip("Delete key on the board does the same")
            dl.clicked.connect(self.delete_selected)
            lay.addWidget(dl)

    def _fields_box(self, lay):
        box = QFrame()
        box.setFrameShape(QFrame.Shape.StyledPanel)
        g = QGridLayout(box)
        g.addWidget(QLabel("<b>Vehicle message fields</b>  <span style='color:#6B7280'>"
                           "VehicleMessageField, one list for every client</span>",
                           wordWrap=True), 0, 0, 1, 2)
        have = set(self.model.fields())
        for i, f in enumerate(sm.MESSAGE_FIELDS):
            cb = QCheckBox(f)
            cb.setChecked(f in have)
            if f in ("id", "speed"):
                cb.setToolTip("required")
            cb.toggled.connect(lambda on, name=f: self._toggle_field(name, on))
            g.addWidget(cb, 1 + i // 2, i % 2)
        lay.addWidget(box)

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
            form = QFormLayout(box)
            for key, label, choices in (("Name", "Name", None),
                                        ("Simulator", "Simulator", ("carla", "sumo")),
                                        ("Type", "Type", ("spectator", "bev", "chase", "driver",
                                                          "follow", "fixed")),
                                        ("Target", "Target", None)):
                if choices:
                    w = QComboBox()
                    w.addItems(list(choices))
                    if str(v.get(key, "")) and w.findText(str(v.get(key))) < 0:
                        w.addItem(str(v.get(key)))
                    w.setCurrentText(str(v.get(key, choices[0])))
                    w.activated.connect(lambda _i, ww=w, k=key, n=i: self._set_view(n, k, ww.currentText()))
                else:
                    w = QLineEdit(str(v.get(key, "")))
                    w.editingFinished.connect(lambda ww=w, k=key, n=i: self._set_view(n, k, ww.text()))
                form.addRow(label + ":", w)
            en = QCheckBox("Enabled")
            en.setChecked(sm._flag(v.get("Enable"), True))
            en.toggled.connect(lambda on, n=i: self._set_view(n, "Enable", on))
            rm = QPushButton("Remove this view")
            rm.clicked.connect(lambda _c=False, n=i: self._remove_view(n))
            form.addRow(en)
            form.addRow(rm)
            lay.addWidget(box)
        add = QPushButton("+ Add a view")
        add.clicked.connect(lambda: (self.model.add_block("view"), self.edited(rebuild=True)))
        lay.addWidget(add)

    def _set_view(self, n, key, value):
        views = self.model.get("ViewSetup", "Views")
        if str(views[n].get(key)) == str(value) and key != "Enable":
            return
        views[n][key] = value
        self.model.set("ViewSetup", "Views", views)
        self.edited()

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
        names = {b.id: b.title for b in m.graph()[0]}
        if w.side:
            if w.id == "w:traffic":
                lay.addWidget(self._title(f"{names['traffic']} ↔ TrafficLayer",
                                          "SimulationSetup.TrafficSimulatorIP / Port"))
                self._form(lay, sm.FIELDS["traffic"][1:3])
            elif w.id == "w:carla_server":
                lay.addWidget(self._title("CARLA bridge ↔ CARLA server", "CarlaSetup.CarlaServerIP / Port"))
                self._form(lay, sm.FIELDS["carla_server"])
            else:
                lay.addWidget(self._title(w.label.title(), "written by the bridge"))
            return
        lay.addWidget(self._title(f"Link to {names.get(w.b, w.b)}", f"{w.section} · one client port"))
        row = QHBoxLayout()
        ip = QLineEdit(w.ip)
        port = QLineEdit(str(w.port))
        port.setMaximumWidth(90)

        def commit():
            try:
                p = int(port.text())
            except ValueError:
                port.setStyleSheet("color:#C62828")
                return
            if (ip.text().strip(), p) != (w.ip, w.port):
                new = m.set_endpoint(w.id, ip.text().strip(), p)
                self.edited(select=new)
        ip.editingFinished.connect(commit)
        port.editingFinished.connect(commit)
        row.addWidget(QLabel("Client address:"))
        row.addWidget(ip, 1)
        row.addWidget(port)
        lay.addLayout(row)
        for sk in sm.SUB_KEYS:
            refs = [r for r in w.refs if r[1] == sk]
            box = QFrame()
            box.setFrameShape(QFrame.Shape.StyledPanel)
            bl = QVBoxLayout(box)
            bl.addWidget(QLabel(f"<b>{SUB_SHORT[sk]} subscriptions</b>  "
                                f"<span style='color:#6B7280'>{sk}</span>"))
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
                attr = QLineEdit(attr_to_text(sub.get("attribute")))
                attr.setToolTip("key: value, value; key: value   - keys for this type: "
                                + ", ".join(sm.SUB_TYPES[sk].get(str(sub.get('type')), ())))
                typ.activated.connect(lambda _i, t=typ, s=sec, k=sk, n=i: (
                    m.update_sub(s, k, n, sub_type=t.currentText()), self.edited()))
                attr.editingFinished.connect(lambda a=attr, s=sec, k=sk, n=i, old=sub.get("attribute"): (
                    m.update_sub(s, k, n, attribute=text_to_attr(a.text(), old))
                    if text_to_attr(a.text(), old) != old else None, self.edited()))
                rm = QPushButton("✕")
                rm.setMaximumWidth(28)
                rm.setToolTip("Remove this subscription from this link")
                rm.clicked.connect(lambda _c=False, rf=ref: (m.remove_ref(rf), self.edited(rebuild=True)))
                r.addWidget(typ)
                r.addWidget(attr, 1)
                r.addWidget(rm)
                bl.addLayout(r)
                others = [p for p in (sub.get("port") or []) if p != w.port]
                if others:
                    bl.addWidget(QLabel(f"<span style='color:#A15C00'>shared with port "
                                        f"{', '.join(map(str, others))}: type and attributes "
                                        f"change there too</span>", wordWrap=True))
            if not refs:
                bl.addWidget(QLabel("<span style='color:#6B7280'>none</span>"))
            add = QPushButton(f"+ {SUB_SHORT[sk].lower()} subscription")
            add.clicked.connect(lambda _c=False, k=sk: (m.add_sub(w.id, k), self.edited(rebuild=True)))
            bl.addWidget(add)
            lay.addWidget(box)
        if not w.enabled:
            lay.addWidget(QLabel("<span style='color:#A15C00'>This link's section is switched off: "
                                 "kept in the yaml, unused by a run.</span>", wordWrap=True))
        lay.addWidget(QLabel("<span style='color:#6B7280'>Message fields are one global list: set "
                             "them on the TrafficLayer block.</span>", wordWrap=True))
        dl = QPushButton("Delete this link")
        dl.clicked.connect(self.delete_selected)
        lay.addWidget(dl)
