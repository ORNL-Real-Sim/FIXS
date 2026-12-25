"""
gui/mapview.py - the map widget behind the track view and the route editor (#78).

One MapView draws a map's OpenDRIVE roads over an optional OSM or satellite underlay,
zooms around the cursor and pans by dragging. Its mode decides what clicks do:
'track' only looks; 'route' edits the ego route with start / via / end pins, re-routed
on the SUMO network on every change. MapDialog wraps it for the Run tab.
"""
import math
import os

from . import prefer_system_icu

prefer_system_icu()

import numpy as np  # noqa: E402
from PySide6.QtCore import QObject, QPointF, QRectF, Qt, QTimer, Signal  # noqa: E402
from PySide6.QtGui import (QBrush, QColor, QFont, QPainter, QPainterPath,  # noqa: E402
                           QPen, QPixmap)
from PySide6.QtWidgets import (QButtonGroup, QDialog, QFrame, QGraphicsItem,  # noqa: E402
                               QGraphicsPathItem, QGraphicsPixmapItem, QGraphicsScene,
                               QGraphicsView, QHBoxLayout, QLabel, QMessageBox,
                               QPlainTextEdit, QPushButton, QToolButton, QVBoxLayout,
                               QWidget)

from . import routing, tiles, xodr  # noqa: E402

LANE_FILL = {"driving": "#50545B", "bidirectional": "#50545B", "onRamp": "#50545B",
             "offRamp": "#50545B", "entry": "#50545B", "exit": "#50545B",
             "connectingRamp": "#50545B", "slipLane": "#50545B", "stop": "#50545B",
             "parking": "#5E626A", "shoulder": "#6E737A", "border": "#8B9097",
             "median": "#9AA39A", "sidewalk": "#C9CCCF", "walking": "#C9CCCF",
             "biking": "#4F6F5C", "bike": "#4F6F5C", "restricted": "#7A7F86",
             "curb": "#B5B8BC"}
MARK = {"white": "#F5F5F5", "yellow": "#F2C94C"}
BACKGROUND = "#E8EAE4"
PIN_COLOR = {"start": "#16A34A", "via": "#7C3AED", "end": "#111827"}
ROUTE_COLOR = "#1F6FEB"
ROAD_OPACITY = {"none": 1.0, "osm": 0.55, "sat": 0.62}


# --------------------------------------------------------------------------- #
# Data: one map's roads and network in display coordinates
# --------------------------------------------------------------------------- #
class MapData:
    """A map's xodr roads and SUMO network, projected into one display frame:
    Web Mercator metres when the files are geo-referenced (so tiles line up), else the
    files' own frame (DT exports share it between xodr and net)."""

    def __init__(self, xodr_path=None, net_path=None, name=None, title=None, place=None):
        self.name, self.title, self.place = name, title, place
        self.roads = xodr.load(xodr_path) if xodr_path and os.path.isfile(xodr_path) else None
        self.network = routing.RouteNetwork(net_path) if net_path and os.path.isfile(net_path) else None
        if self.roads is None and self.network is None:
            raise ValueError("this map has neither an OpenDRIVE file nor a SUMO network here")
        self.geo = False
        try:
            import pyproj  # noqa: F401
            self.geo = (self.roads.georeferenced() if self.roads is not None
                        else self.network.has_geo())
        except ImportError:
            pass
        self.lanes, self.marks, self.crosswalks = self._project_roads()
        pts = [lane[1] for lane in self.lanes]
        allp = np.vstack(pts)
        self.lo, self.hi = allp.min(axis=0), allp.max(axis=0)
        self.origin = (self.lo + self.hi) / 2
        self.center_lonlat = self.disp_to_lonlat(*self.origin) if self.geo else None
        self.k = (1.0 / math.cos(math.radians(self.center_lonlat[1]))) if self.geo else 1.0

    def _project_roads(self):
        if self.roads is None:
            lanes = []
            for info in self.network.edges.values():
                sh = np.array(info["shape"], dtype=float)
                if self.geo:
                    sh = self._net_to_disp_arr(sh)
                lanes.append(("sumo", sh, info["lanes"]))
            return lanes, [], []
        arrays = [p for _t, p in self.roads.lanes] + [p for _c, p in self.roads.marks] + self.roads.crosswalks
        if self.geo and arrays:
            flat = np.vstack(arrays)
            ll = self.roads.to_lonlat(flat)
            mx, my = _merc_arr(ll)
            flat = np.column_stack([mx, my])
            out, i = [], 0
            for a in arrays:
                out.append(flat[i:i + len(a)])
                i += len(a)
            arrays = out
        n1, n2 = len(self.roads.lanes), len(self.roads.marks)
        lanes = [(t, arrays[i]) for i, (t, _p) in enumerate(self.roads.lanes)]
        marks = [(c, arrays[n1 + i]) for i, (c, _p) in enumerate(self.roads.marks)]
        return lanes, marks, arrays[n1 + n2:]

    # display <-> SUMO / lon-lat
    def _net_to_disp_arr(self, a):
        ll = np.array([self.network.to_lonlat(x, y) for x, y in a])
        mx, my = _merc_arr(ll)
        return np.column_stack([mx, my])

    def net_to_disp(self, x, y):
        if self.geo and self.network is not None and self.network.has_geo():
            lon, lat = self.network.to_lonlat(x, y)
            return tiles.merc(lon, lat)
        return x, y

    def disp_to_net(self, X, Y):
        if self.geo and self.network is not None and self.network.has_geo():
            lon, lat = self.disp_to_lonlat(X, Y)
            return self.network.net.convertLonLat2XY(lon, lat)
        return X, Y

    def disp_to_lonlat(self, X, Y):
        return math.degrees(X / tiles.R), math.degrees(2 * math.atan(math.exp(Y / tiles.R)) - math.pi / 2)

    # display <-> scene (origin-shifted, y down)
    def to_scene(self, X, Y):
        return QPointF(X - self.origin[0], -(Y - self.origin[1]))

    def from_scene(self, p):
        return p.x() + self.origin[0], -p.y() + self.origin[1]


def _merc_arr(lonlat):
    lon, lat = lonlat[:, 0], lonlat[:, 1]
    return tiles.R * np.radians(lon), tiles.R * np.log(np.tan(np.pi / 4 + np.radians(lat) / 2))


# --------------------------------------------------------------------------- #
# Items
# --------------------------------------------------------------------------- #
class _Pin(QGraphicsItem):
    R = 8

    def __init__(self, kind):
        super().__init__()
        self.kind = kind
        self.edge = None
        self.net_xy = (0.0, 0.0)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setZValue(20)
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def boundingRect(self):
        return QRectF(-40, -30, 80, 42)

    def paint(self, p, _opt, _w=None):
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        col = QColor(PIN_COLOR[self.kind])
        p.setPen(QPen(QColor("white"), 2.5))
        p.setBrush(col)
        p.drawEllipse(QPointF(0, 0), self.R, self.R)
        f = QFont()
        f.setBold(True)
        f.setPointSize(8)
        p.setFont(f)
        label = self.kind.upper()
        path = QPainterPath()
        w = p.fontMetrics().horizontalAdvance(label)
        path.addText(-w / 2, -13, f, label)
        p.setPen(QPen(QColor("white"), 3))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(path)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(col)
        p.drawPath(path)


class _Dot(QGraphicsItem):
    def __init__(self, color="#E5484D", r=4.5):
        super().__init__()
        self.color, self.r = QColor(color), r
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setZValue(8)

    def boundingRect(self):
        return QRectF(-self.r - 2, -self.r - 2, 2 * self.r + 4, 2 * self.r + 4)

    def paint(self, p, _opt, _w=None):
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QPen(QColor("white"), 1.5))
        p.setBrush(self.color)
        p.drawEllipse(QPointF(0, 0), self.r, self.r)


class _TileBridge(QObject):
    """Tile arrivals from worker threads, re-emitted on the UI thread."""
    ready = Signal(str, int, int, int, bytes)


# --------------------------------------------------------------------------- #
# The view
# --------------------------------------------------------------------------- #
class MapView(QGraphicsView):
    """Scroll to zoom around the cursor, drag to pan. mode 'track' | 'route'."""
    routeChanged = Signal(object)          # EgoRoute, or None when it has no route
    message = Signal(str)                  # a problem to show ('' clears it)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setScene(QGraphicsScene(self))
        self.setRenderHints(QPainter.RenderHint.Antialiasing | QPainter.RenderHint.SmoothPixmapTransform)
        self.setViewportUpdateMode(QGraphicsView.ViewportUpdateMode.FullViewportUpdate)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.NoAnchor)
        self.setResizeAnchor(QGraphicsView.ViewportAnchor.AnchorViewCenter)
        self.setBackgroundBrush(QColor(BACKGROUND))
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.setMouseTracking(True)
        self.data = None
        self.mode = "track"
        self.underlay = "none"
        self.tool = None
        self.pins = []
        self.route = None
        self._road_items = []
        self._signal_items = []
        self._tile_items = {}
        self._drag = None
        self._bridge = _TileBridge()
        self._bridge.ready.connect(self._tile_ready)
        self._cache = tiles.TileCache(lambda *a: self._bridge.ready.emit(*a))
        self._tile_timer = QTimer(self, singleShot=True, interval=90)
        self._tile_timer.timeout.connect(self._update_tiles)
        self._casing = QGraphicsPathItem()
        self._casing.setPen(_cosmetic("white", 9))
        self._casing.setZValue(5)
        self._line = QGraphicsPathItem()
        self._line.setPen(_cosmetic(ROUTE_COLOR, 5))
        self._line.setZValue(6)
        for b, txt, f in (("zin", "+", 1.6), ("zout", "−", 1 / 1.6)):
            btn = QToolButton(self)
            btn.setText(txt)
            btn.setFixedSize(30, 30)
            btn.setStyleSheet("QToolButton{background:white;border:1px solid #C9CDD3;"
                              "font:bold 15px;color:#111827}")
            btn.clicked.connect(lambda _=False, f=f: self.zoom_by(f))
            setattr(self, "_" + b, btn)

    # ------------------------------------------------------------ loading
    def load(self, data):
        sc = self.scene()
        sc.clear()
        self._tile_items.clear()
        self._road_items, self._signal_items, self.pins = [], [], []
        self.data = data
        pad = max(data.hi - data.lo) * 3 + 2000
        a = data.to_scene(data.lo[0] - pad, data.hi[1] + pad)
        b = data.to_scene(data.hi[0] + pad, data.lo[1] - pad)
        sc.setSceneRect(QRectF(a, b))
        by_color = {}
        for lane in data.lanes:
            typ, pts = lane[0], lane[1]
            if typ == "sumo":
                path = by_color.setdefault(("sumo", lane[2]), QPainterPath())
                _polyline(path, data, pts)
            else:
                _polygon(by_color.setdefault(LANE_FILL.get(typ, "#50545B"), QPainterPath()), data, pts)
        for key, path in by_color.items():
            path.setFillRule(Qt.FillRule.WindingFill)   # lanes overlap at junctions
            item = QGraphicsPathItem(path)
            if isinstance(key, tuple):
                item.setPen(QPen(QColor("#50545B"), 3.3 * key[1], Qt.PenStyle.SolidLine,
                                 Qt.PenCapStyle.FlatCap, Qt.PenJoinStyle.RoundJoin))
                item.setBrush(Qt.BrushStyle.NoBrush)
            else:
                item.setPen(QPen(QColor(key), 0.08))
                item.setBrush(QColor(key))
            item.setZValue(1)
            sc.addItem(item)
            self._road_items.append(item)
        marks = {}
        for color, pts in data.marks:
            _polyline(marks.setdefault(color, QPainterPath()), data, pts)
        for color, path in marks.items():
            item = QGraphicsPathItem(path)
            item.setPen(QPen(QColor(MARK[color]), 0.15, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
            item.setZValue(2)
            sc.addItem(item)
            self._road_items.append(item)
        if data.crosswalks:
            path = QPainterPath()
            for pts in data.crosswalks:
                _polygon(path, data, pts)
            path.setFillRule(Qt.FillRule.WindingFill)
            item = QGraphicsPathItem(path)
            item.setPen(QPen(QColor(255, 255, 255, 200), 0.15))
            item.setBrush(QColor(255, 255, 255, 110))
            item.setZValue(3)
            sc.addItem(item)
            self._road_items.append(item)
        if data.network is not None:
            for x, y in data.network.signals():
                dot = _Dot()
                dot.setPos(data.to_scene(*data.net_to_disp(x, y)))
                sc.addItem(dot)
                self._signal_items.append(dot)
        sc.addItem(self._casing)
        sc.addItem(self._line)
        self.set_mode(self.mode)
        self.fit()

    # ------------------------------------------------------------ public
    def set_mode(self, mode):
        self.mode = mode
        for d in self._signal_items:
            d.setVisible(mode == "track")
        for p in self.pins:
            p.setVisible(mode == "route")
        self.setCursor(Qt.CursorShape.CrossCursor if mode == "route" and self.tool else
                       Qt.CursorShape.ArrowCursor)

    def set_tool(self, kind):
        """'start' | 'end' | 'via' | None: what the next click on the map places."""
        self.tool = kind
        self.set_mode(self.mode)

    def set_underlay(self, name):
        if name != "none" and not (self.data and self.data.geo):
            return False
        self.underlay = name
        for it in self._road_items:
            it.setOpacity(ROAD_OPACITY.get(name, 1.0))
        for it in self._tile_items.values():
            it.setVisible(name != "none" and it.data(0) == name)
        self._cache.cancel_all()
        self._tile_timer.start()
        self.viewport().update()
        return True

    def set_route(self, route):
        """Show `route` (EgoRoute or None) and take its pins for editing."""
        for p in self.pins:
            self.scene().removeItem(p)
        self.pins = []
        self.route = route
        if route is not None and self.data is not None:
            for d in route.pins or []:
                self._add_pin(d["kind"], d.get("edge"), (d["x"], d["y"]))
        self._draw_route()

    def clear_vias(self):
        for p in [p for p in self.pins if p.kind == "via"]:
            self.scene().removeItem(p)
            self.pins.remove(p)
        self._reroute()

    def fit(self):
        if self.data is None:
            return
        d = self.data
        a, b = d.to_scene(d.lo[0], d.hi[1]), d.to_scene(d.hi[0], d.lo[1])
        r = QRectF(a, b)
        m = max(r.width(), r.height()) * 0.04
        self.fitInView(r.adjusted(-m, -m, m, m), Qt.AspectRatioMode.KeepAspectRatio)
        self._tile_timer.start()

    def zoom_by(self, f, anchor=None):
        anchor = anchor if anchor is not None else self.viewport().rect().center()
        before = self.mapToScene(anchor)
        s = self.transform().m11() * f
        if not 1e-3 < s < 400:
            return
        self.scale(f, f)
        after = self.mapToScene(anchor)
        d = after - before
        self.translate(d.x(), d.y())
        self._tile_timer.start()
        self.viewport().update()

    def metres_per_pixel(self):
        """Ground metres per screen pixel at the view centre."""
        s = self.transform().m11()
        return (1.0 / s) / (self.data.k if self.data else 1.0) if s else 1.0

    # ------------------------------------------------------------ route
    def _add_pin(self, kind, edge, net_xy):
        pin = _Pin(kind)
        pin.edge = edge
        pin.net_xy = tuple(net_xy)
        pin.setPos(self.data.to_scene(*self.data.net_to_disp(*net_xy)))
        pin.setVisible(self.mode == "route")
        self.scene().addItem(pin)
        self.pins.append(pin)
        return pin

    def _snap_scene(self, scene_pt):
        net = self.data.network
        if net is None:
            return None
        X, Y = self.data.from_scene(scene_pt)
        x, y = self.data.disp_to_net(X, Y)
        return net.snap(x, y)

    def _place(self, kind, scene_pt):
        hit = self._snap_scene(scene_pt)
        if hit is None:
            return
        eid, (px, py), _d = hit
        if kind in ("start", "end"):
            for p in [p for p in self.pins if p.kind == kind]:
                self.scene().removeItem(p)
                self.pins.remove(p)
        self._add_pin(kind, eid, (px, py))
        self._reroute()

    def _pin_dicts(self):
        return [{"kind": p.kind, "edge": p.edge, "x": round(p.net_xy[0], 2), "y": round(p.net_xy[1], 2)}
                for p in self.pins]

    def _reroute(self):
        net = self.data.network if self.data else None
        kinds = {p.kind for p in self.pins}
        if net is None or not {"start", "end"} <= kinds:
            self.route = None
            self.message.emit("" if net else "This map has no SUMO network here, so no route can be edited.")
        else:
            try:
                self.route = net.make_route(self.data.name, self._pin_dicts())
                self.message.emit("")
            except routing.RouteError:
                self.route = None
                self.message.emit("No drivable path between those pins (one-way streets?). Move a pin.")
        self._draw_route()
        self.routeChanged.emit(self.route)

    def _draw_route(self):
        path = QPainterPath()
        if self.route is not None and self.data is not None and self.data.network is not None:
            pts = []
            for x, y in self.route.points or []:
                pts.append(self.data.to_scene(*self.data.net_to_disp(x, y)))
            if pts:
                path.moveTo(pts[0])
                for q in pts[1:]:
                    path.lineTo(q)
        self._casing.setPath(path)
        self._line.setPath(path)

    # ------------------------------------------------------------ events
    def wheelEvent(self, e):
        delta = e.angleDelta().y() or e.pixelDelta().y()
        if delta:
            self.zoom_by(math.pow(1.0015, delta), e.position().toPoint())
        e.accept()

    def mousePressEvent(self, e):
        pos = e.position().toPoint()
        if e.button() == Qt.MouseButton.RightButton and self.mode == "route":
            pin = self._pin_at(pos)
            if pin is not None and pin.kind == "via":
                self.scene().removeItem(pin)
                self.pins.remove(pin)
                self._reroute()
            e.accept()
            return
        if e.button() != Qt.MouseButton.LeftButton:
            return super().mousePressEvent(e)
        pin = self._pin_at(pos) if self.mode == "route" else None
        self._drag = {"pos": pos, "pin": pin, "moved": False}
        self.setCursor(Qt.CursorShape.ClosedHandCursor)
        e.accept()

    def mouseMoveEvent(self, e):
        d = self._drag
        if d is None:
            return super().mouseMoveEvent(e)
        pos = e.position().toPoint()
        delta = pos - d["pos"]
        if abs(delta.x()) + abs(delta.y()) > 3:
            d["moved"] = True
        if d["pin"] is not None:
            hit = self._snap_scene(self.mapToScene(pos))
            if hit is not None:
                eid, (px, py), _ = hit
                d["pin"].edge, d["pin"].net_xy = eid, (px, py)
                d["pin"].setPos(self.data.to_scene(*self.data.net_to_disp(px, py)))
        else:
            s = self.transform().m11()
            self.translate(delta.x() / s, delta.y() / s)
            d["pos"] = pos
            self._tile_timer.start()
        e.accept()

    def mouseReleaseEvent(self, e):
        d, self._drag = self._drag, None
        self.set_mode(self.mode)
        if d is None:
            return super().mouseReleaseEvent(e)
        if d["pin"] is not None and d["moved"]:
            self._reroute()
        elif not d["moved"] and self.mode == "route" and self.tool:
            self._place(self.tool, self.mapToScene(e.position().toPoint()))
        e.accept()

    def _pin_at(self, pos):
        for it in self.items(pos):
            if isinstance(it, _Pin):
                return it
        return None

    def resizeEvent(self, e):
        super().resizeEvent(e)
        w, h = self.viewport().width(), self.viewport().height()
        self._zin.move(w - 40, h - 96)
        self._zout.move(w - 40, h - 66)
        self._tile_timer.start()

    def drawForeground(self, p, rect):
        if self.data is None:
            return
        p.save()
        p.resetTransform()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        mpp = self.metres_per_pixel()
        bar_m = next((m for m in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000)
                      if m / mpp >= 70), 10000)
        px = bar_m / mpp
        h = self.viewport().height()
        light = self.underlay == "sat"
        fg, halo = (QColor("white"), QColor(0, 0, 0, 160)) if light else (QColor("#1F2937"), QColor(255, 255, 255, 200))
        p.setPen(QPen(halo, 6))
        p.drawLine(QPointF(14, h - 16), QPointF(14 + px, h - 16))
        p.setPen(QPen(fg, 3))
        p.drawLine(QPointF(14, h - 16), QPointF(14 + px, h - 16))
        label = f"{bar_m // 1000} km" if bar_m >= 1000 else f"{bar_m} m"
        p.setPen(fg)
        p.drawText(QPointF(14, h - 24), label)
        att = {"none": f"Roads: {os.path.basename(self.data.roads.path)}" if self.data.roads else "Roads: SUMO network",
               "osm": tiles.SOURCES["osm"]["attribution"],
               "sat": tiles.SOURCES["sat"]["attribution"]}[self.underlay]
        f = p.font()
        f.setPointSize(7)
        p.setFont(f)
        w = p.fontMetrics().horizontalAdvance(att) + 10
        vw = self.viewport().width()
        p.fillRect(QRectF(vw - w - 4, h - 16, w, 14), QColor(255, 255, 255, 190))
        p.setPen(QColor("#374151"))
        p.drawText(QPointF(vw - w + 1, h - 5), att)
        p.restore()

    # ------------------------------------------------------------ tiles
    def _update_tiles(self):
        if self.data is None or not self.data.geo or self.underlay == "none":
            return
        vr = self.mapToScene(self.viewport().rect()).boundingRect()
        X0, Y1 = self.data.from_scene(vr.topLeft())
        X1, Y0 = self.data.from_scene(vr.bottomRight())
        z = tiles.zoom_for((X1 - X0) / max(1, self.viewport().width()), self.underlay)
        want = tiles.tiles_for(X0, Y0, X1, Y1, z)
        if len(want) > 120:
            return
        for tx, ty in want:
            key = (self.underlay, z, tx, ty)
            if key in self._tile_items:
                self._tile_items[key].setVisible(True)
                continue
            data = self._cache.get(*key)
            if data:
                self._add_tile(key, data)
        self._prune(z, want)

    def _tile_ready(self, source, z, x, y, data):
        if source == self.underlay and (source, z, x, y) not in self._tile_items:
            self._add_tile((source, z, x, y), data)

    def _add_tile(self, key, data):
        source, z, x, y = key
        pm = QPixmap()
        if not pm.loadFromData(data) or pm.isNull():
            return
        x0, y0, x1, y1 = tiles.tile_bounds(z, x, y)
        item = QGraphicsPixmapItem(pm)
        item.setTransformationMode(Qt.TransformationMode.SmoothTransformation)
        item.setPos(self.data.to_scene(x0, y1))
        item.setScale((x1 - x0) / pm.width())
        item.setZValue(-100 + z)
        item.setData(0, source)
        item.setVisible(source == self.underlay)
        self.scene().addItem(item)
        self._tile_items[key] = item

    def _prune(self, z, want):
        keep = {(self.underlay, z, tx, ty) for tx, ty in want}
        if len(self._tile_items) < 250:
            return
        for key in list(self._tile_items):
            if key not in keep and (key[0] != self.underlay or abs(key[1] - z) > 1):
                self.scene().removeItem(self._tile_items.pop(key))


def _cosmetic(color, width):
    pen = QPen(QColor(color), width, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
    pen.setCosmetic(True)
    return pen


def _polygon(path, data, pts):
    path.moveTo(data.to_scene(*pts[0]))
    for q in pts[1:]:
        path.lineTo(data.to_scene(*q))
    path.closeSubpath()


def _polyline(path, data, pts):
    path.moveTo(data.to_scene(*pts[0]))
    for q in pts[1:]:
        path.lineTo(data.to_scene(*q))


# --------------------------------------------------------------------------- #
# Dialog
# --------------------------------------------------------------------------- #
def map_data(map_info):
    """MapData from one `run_cosim --list maps --json` record (needs xodr and/or net)."""
    return MapData(map_info.get("xodr"), map_info.get("net"), name=map_info.get("name"),
                   title=map_info.get("title"), place=map_info.get("place"))


class MapDialog(QDialog):
    """The track view (mode 'track') and the route editor (mode 'route') in one window.

    After exec() == Accepted in route mode, `result_route` is the EgoRoute to use, or
    None for "the app's own route"."""

    def __init__(self, map_info, mode="track", route=None, parent=None, data=None):
        super().__init__(parent)
        self.map_info = map_info
        self.initial = route
        self.result_route = route
        self.setWindowTitle(f"FIXS - {map_info.get('title') or map_info.get('name')}")
        self.resize(1180, 720)
        self.view = MapView()
        self.data = data or map_data(map_info)
        self.view.load(self.data)
        self.view.set_route(route)
        self.view.routeChanged.connect(self._route_changed)
        self.view.message.connect(self._message)

        top = QHBoxLayout()
        self.mode_group = QButtonGroup(self)
        for i, (m, text) in enumerate((("track", "Track view"), ("route", "Route edit"))):
            b = QPushButton(text, checkable=True)
            b.setProperty("mode", m)
            self.mode_group.addButton(b, i)
            top.addWidget(b)
        self.mode_group.buttonClicked.connect(lambda b: self.set_mode(b.property("mode")))
        top.addStretch(1)
        top.addWidget(QLabel("Underlay:"))
        self.under_group = QButtonGroup(self)
        for i, (u, text) in enumerate((("none", "None"), ("osm", "OSM"), ("sat", "Satellite"))):
            b = QPushButton(text, checkable=True)
            b.setProperty("under", u)
            b.setChecked(u == "none")
            if u != "none" and not self.data.geo:
                b.setEnabled(False)
                b.setToolTip("This map is not geo-referenced (or pyproj is missing).")
            self.under_group.addButton(b, i)
            top.addWidget(b)
        self.under_group.buttonClicked.connect(lambda b: self.view.set_underlay(b.property("under")))

        self.msg = QLabel()
        self.msg.setWordWrap(True)
        self.msg.setStyleSheet("background:#FEF9C3;color:#854D0E;padding:6px;border-radius:6px")
        self.msg.hide()
        self.side = QWidget()
        self.side.setFixedWidth(300)
        self.side_lay = QVBoxLayout(self.side)
        left = QVBoxLayout()
        left.addLayout(top)
        left.addWidget(self.view, 1)
        main = QHBoxLayout(self)
        main.addLayout(left, 1)
        main.addWidget(self.side)
        self._build_side()
        self.set_mode(mode if self.data.network is not None or mode == "track" else "track")

    # ------------------------------------------------------------ side panel
    def _build_side(self):
        L = self.side_lay
        d, info = self.data, self.map_info
        head = QLabel(f"<b>{info.get('title') or info.get('name')}</b>")
        head.setWordWrap(True)
        L.addWidget(head)
        where = info.get("place") or ""
        if d.center_lonlat:
            lon, lat = d.center_lonlat
            where += (" · " if where else "") + (f"{abs(lat):.3f}° {'N' if lat >= 0 else 'S'} "
                                                       f"{abs(lon):.3f}° {'E' if lon >= 0 else 'W'}")
        if where:
            L.addWidget(QLabel(f"<small>{where}</small>"))
        facts = []
        if d.roads is not None:
            facts.append(f"{d.roads.roads} OpenDRIVE roads")
        if d.network is not None:
            facts.append(f"{len(d.network.edges)} drivable SUMO edges")
            facts.append(f"{len(d.network.signals())} signalized junctions")
        L.addWidget(QLabel("<small>" + "<br>".join(facts) + "</small>"))

        # track panel
        self.track_panel = QWidget()
        tl = QVBoxLayout(self.track_panel)
        tl.setContentsMargins(0, 8, 0, 0)
        self.track_route = QLabel()
        self.track_route.setWordWrap(True)
        tl.addWidget(self.track_route)
        edit = QPushButton("Edit route ›")
        edit.setEnabled(d.network is not None)
        edit.clicked.connect(lambda: self.set_mode("route"))
        tl.addWidget(edit)
        tl.addWidget(QLabel("<small>Red dots are signalized junctions.</small>"))
        tl.addStretch(1)
        L.addWidget(self.track_panel)

        # route panel
        self.route_panel = QWidget()
        rl = QVBoxLayout(self.route_panel)
        rl.setContentsMargins(0, 8, 0, 0)
        tools = QHBoxLayout()
        self.tool_group = QButtonGroup(self)
        self.tool_group.setExclusive(False)
        for kind, text in (("start", "Start"), ("end", "End"), ("via", "Add via")):
            b = QPushButton(text, checkable=True)
            b.setProperty("tool", kind)
            b.setStyleSheet(f"QPushButton:checked{{border:2px solid {PIN_COLOR[kind]};font-weight:bold}}")
            self.tool_group.addButton(b)
            tools.addWidget(b)
        self.tool_group.buttonClicked.connect(self._tool_clicked)
        rl.addLayout(tools)
        clear = QPushButton("Clear vias")
        clear.clicked.connect(self.view.clear_vias)
        rl.addWidget(clear)
        rl.addWidget(QLabel("<small>Pick a tool and click the map, or drag a pin. "
                            "Right-click a via to remove it.</small>"))
        rl.addWidget(self.msg)
        self.stats = QLabel()
        rl.addWidget(self.stats)
        rl.addWidget(QLabel("<small><b>Writes to the run copy</b></small>"))
        self.preview = QPlainTextEdit(readOnly=True)
        self.preview.setStyleSheet("font-family:Consolas,monospace;font-size:11px")
        self.preview.setMaximumHeight(150)
        rl.addWidget(self.preview)
        rl.addStretch(1)
        btns = QHBoxLayout()
        own = QPushButton("App's own route")
        own.setToolTip("Drop the custom route; the app drives its preset route.")
        own.clicked.connect(self._use_app_route)
        use = QPushButton("Use route")
        use.setDefault(True)
        use.clicked.connect(self._use_route)
        self.use_btn = use
        btns.addWidget(own)
        btns.addWidget(use)
        rl.addLayout(btns)
        L.addWidget(self.route_panel)
        close = QPushButton("Close")
        close.clicked.connect(self.reject)
        L.addWidget(close)
        self._route_changed(self.view.route)

    def set_mode(self, mode):
        self.view.set_mode(mode)
        for b in self.mode_group.buttons():
            b.setChecked(b.property("mode") == mode)
            if b.property("mode") == "route":
                b.setEnabled(self.data.network is not None)
        self.track_panel.setVisible(mode == "track")
        self.route_panel.setVisible(mode == "route")
        if mode == "route" and not self.view.pins:
            self._set_tool("start")
            self._message("Click the map to place the START, then the END.")

    def _tool_clicked(self, b):
        self._set_tool(b.property("tool") if b.isChecked() else None)

    def _set_tool(self, kind):
        for b in self.tool_group.buttons():
            b.setChecked(b.property("tool") == kind)
        self.view.set_tool(kind)

    def _message(self, text):
        self.msg.setText(text)
        self.msg.setVisible(bool(text))

    def _route_changed(self, route):
        has = {p.kind for p in self.view.pins}
        # after placing a start, offer the end next
        if self.view.tool == "start" and "start" in has and "end" not in has:
            self._set_tool("end")
            self._message("Now click the map to place the END.")
        elif self.view.tool == "end" and "end" in has:
            self._set_tool(None)
        if route is None:
            self.stats.setText("<small>No route yet.</small>")
            self.preview.setPlainText("")
            self.track_route.setText("Route: <b>the app's own</b>")
        else:
            vias = sum(1 for p in route.pins if p["kind"] == "via")
            self.stats.setText(f"<small>Edges <b>{len(route.edges)}</b> · length "
                               f"<b>{route.length / 1000:.2f} km</b> · vias <b>{vias}</b>"
                               + (f" · depart lane <b>{route.lane}</b>" if route.lane is not None else "")
                               + "</small>")
            first = " ".join(route.edges[:6]) + (" …" if len(route.edges) > 6 else "")
            pts = ", ".join(f"[{x:.1f}, {y:.1f}]" for x, y in route.points[:3])
            self.preview.setPlainText(f"ego route (SUMO):\n{first}\n\nCarlaSetup.EgoRoutePoints "
                                      f"({len(route.points)} pts):\n{pts} …")
            self.track_route.setText(f"Route: <b>custom</b>, {route.summary()}")
        self.use_btn.setEnabled(route is not None)

    def _use_route(self):
        self.result_route = self.view.route
        self.accept()

    def _use_app_route(self):
        self.result_route = None
        self.accept()


def open_track(map_info, route=None, parent=None, data=None):
    """Show the track view; returns (accepted, route) as edit_route does, since the
    dialog can switch to route editing."""
    return _run(map_info, "track", route, parent, data)


def edit_route(map_info, route=None, parent=None, data=None):
    """Edit the ego route. Returns (accepted, EgoRoute or None); None = the app's own."""
    return _run(map_info, "route", route, parent, data)


def thumbnail(data, route=None, size=(150, 76)):
    """A small picture of the map with `route` on it, for the Run tab (UI thread)."""
    from PySide6.QtGui import QImage
    view = MapView()
    view.load(data)
    view.set_route(route)
    for p in list(view.pins):
        view.scene().removeItem(p)
    a = data.to_scene(data.lo[0], data.hi[1])
    b = data.to_scene(data.hi[0], data.lo[1])
    src = QRectF(a, b).normalized()
    m = max(src.width(), src.height()) * 0.04
    src.adjust(-m, -m, m, m)
    w, h = size[0] * 2, size[1] * 2
    img = QImage(w, h, QImage.Format.Format_ARGB32_Premultiplied)
    img.fill(QColor("#E8EAE4"))
    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    view.scene().render(p, QRectF(0, 0, w, h), src, Qt.AspectRatioMode.KeepAspectRatio)
    p.end()
    view.deleteLater()
    return img


def _run(map_info, mode, route, parent, data=None):
    try:
        dlg = MapDialog(map_info, mode, route, parent, data=data)
    except Exception as exc:
        QMessageBox.warning(parent, "FIXS", f"Cannot show this map:\n{exc}")
        return False, route
    ok = dlg.exec() == QDialog.DialogCode.Accepted
    return ok, (dlg.result_route if ok else route)
