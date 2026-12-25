"""
gui/mapview.py - the map window behind the Run tab's track view and route editor (#78).

MapView draws a map's OpenDRIVE roads over an optional OSM or satellite underlay,
zooms around the cursor and pans by dragging. In 'route' mode it edits the ego route
with start / stop / end pins, re-routed on the SUMO network on every change; the app's
own route is drawn dashed beside it. MapDialog wraps it with a map picker (switch to any
map from `run_cosim --list maps`, downloading road files from the library when needed).

Entry points for the Run tab: open_track(), edit_route() (both return a MapResult),
thumbnail(), app_route_for().
"""
import math
import os
import time
from dataclasses import dataclass

from . import prefer_system_icu

prefer_system_icu()

import numpy as np  # noqa: E402
from PySide6.QtCore import QObject, QPointF, QRectF, Qt, QTimer, Signal  # noqa: E402
from PySide6.QtGui import (QAction, QColor, QFont, QKeySequence,  # noqa: E402
                           QPainter, QPainterPath, QPen, QPixmap, QShortcut)
from PySide6.QtWidgets import (QButtonGroup, QComboBox, QDialog, QFrame,  # noqa: E402
                               QGraphicsItem, QGraphicsPathItem, QGraphicsPixmapItem,
                               QGraphicsScene, QGraphicsView, QGridLayout, QHBoxLayout,
                               QLabel, QMenu, QMessageBox, QProgressBar, QPushButton,
                               QScrollArea, QSizePolicy, QStackedWidget, QToolButton,
                               QVBoxLayout, QWidget)

from . import routing, style, tiles, xodr  # noqa: E402

LANE_FILL = {"driving": "#50545B", "bidirectional": "#50545B", "onRamp": "#50545B",
             "offRamp": "#50545B", "entry": "#50545B", "exit": "#50545B",
             "connectingRamp": "#50545B", "slipLane": "#50545B", "stop": "#50545B",
             "parking": "#5E626A", "shoulder": "#6E737A", "border": "#8B9097",
             "median": "#9AA39A", "sidewalk": "#C9CCCF", "walking": "#C9CCCF",
             "biking": "#4F6F5C", "bike": "#4F6F5C", "restricted": "#7A7F86",
             "curb": "#B5B8BC"}
MARK = {"white": "#F5F5F5", "yellow": "#F2C94C"}
BACKGROUND = "#E8EAE4"
PIN_COLOR = {"start": "#16A34A", "via": "#334155", "end": "#DC2626"}
ROUTE_COLOR = "#1F6FEB"
APP_ROUTE_COLOR = "#A21CAF"
SIGNAL_COLOR = "#E5484D"
ROAD_OPACITY = {"none": 1.0, "osm": 0.55, "sat": 0.62}
UNDERLAYS = (("none", "Roads"), ("osm", "Street map"), ("sat", "Satellite"))
ROUTE_NOTE = "The run drives this route instead of the app's own. The scenario yaml is not changed."


@dataclass(frozen=True)
class MapResult:
    """What the map window hands back. route: the EgoRoute to drive, None for the app's
    own. map_name: the map shown when it closed (may differ from the one opened).
    maps: the refreshed `--list maps` entries if a download changed them, else None."""
    accepted: bool
    route: object
    map_name: str
    maps: object = None

    def __iter__(self):
        # `ok, route = open_track(...)` keeps working for callers of the old API
        return iter((self.accepted, self.route))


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
        self.net_path = net_path if self.network is not None else None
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
        self._signals = None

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
    def _net_geo(self):
        return self.geo and self.network is not None and self.network.has_geo()

    def _net_to_disp_arr(self, a):
        mx, my = _merc_arr(self.network.to_lonlat_arr(a))
        return np.column_stack([mx, my])

    def edges_disp(self):
        """{edge id: (N, 2) display polyline} of the network's middle lanes, cached."""
        if getattr(self, "_edges_disp", None) is None:
            ids = list(self.network.edges) if self.network is not None else []
            shapes = [np.asarray(self.network.edges[e]["shape"], dtype=float) for e in ids]
            flat = self.net_to_disp_arr(np.vstack(shapes)) if shapes else np.zeros((0, 2))
            out, i = {}, 0
            for e, sh in zip(ids, shapes):
                out[e] = flat[i:i + len(sh)]
                i += len(sh)
            self._edges_disp = out
        return self._edges_disp

    def net_to_disp(self, x, y):
        if self._net_geo():
            lon, lat = self.network.to_lonlat(x, y)
            return tiles.merc(lon, lat)
        return x, y

    def net_to_disp_arr(self, pts):
        a = np.asarray(pts, dtype=float).reshape(-1, 2)
        return self._net_to_disp_arr(a) if self._net_geo() and len(a) else a

    def disp_to_net(self, X, Y):
        if self._net_geo():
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

    # routes in display coordinates
    def signals_disp(self):
        if self._signals is None:
            pts = self.network.signals() if self.network is not None else []
            self._signals = self.net_to_disp_arr(pts) if pts else np.zeros((0, 2))
        return self._signals

    def edge_runs(self, edges):
        """Display polylines along `edges` (middle lanes); a new run starts wherever two
        consecutive edges are not connected or an edge is not on this network."""
        net = self.network
        if net is None or not edges:
            return []
        runs, cur, prev = [], [], None
        for e in edges:
            info = net.edges.get(e)
            if info is None:
                if cur:
                    runs.append(cur)
                cur, prev = [], None
                continue
            if prev is not None and e not in net.edges[prev]["out"] and cur:
                runs.append(cur)
                cur = []
            cur.append(e)
            prev = e
        if cur:
            runs.append(cur)
        disp = self.edges_disp()
        out = [np.vstack([disp[e] for e in r]) for r in runs]
        return [a for a in out if len(a) >= 2]

    def route_disp(self, route):
        if route is None or self.network is None or not route.points:
            return None
        return self.net_to_disp_arr(route.points)


def _merc_arr(lonlat):
    lon, lat = lonlat[:, 0], lonlat[:, 1]
    return tiles.R * np.radians(lon), tiles.R * np.log(np.tan(np.pi / 4 + np.radians(lat) / 2))


def map_data(map_info):
    """MapData from one `run_cosim --list maps --json` record (needs xodr and/or net)."""
    return MapData(map_info.get("xodr"), map_info.get("net"), name=map_info.get("name"),
                   title=map_info.get("title"), place=map_info.get("place"))


def app_route_for(app_info, map_info):
    """The app's own ego route (edge ids) on `map_info`'s network, or None.
    app_info: a `--list apps` entry (uses its `path`); map_info: a `--list maps` entry."""
    if not app_info or not app_info.get("path"):
        return None
    return routing.app_route(app_info["path"], (map_info or {}).get("net"))


def has_files(map_info):
    return bool(map_info and (map_info.get("net") or map_info.get("xodr")))


def map_status(map_info):
    """A few plain words on where a `--list maps` entry stands on this machine."""
    if has_files(map_info):
        return "road files here" + (", in CARLA" if map_info.get("cooked") else "")
    if map_info.get("library"):
        return "in the library, not downloaded"
    if map_info.get("cooked"):
        return "in CARLA only, no road files"
    return "no road files"


# --------------------------------------------------------------------------- #
# Items
# --------------------------------------------------------------------------- #
class _Pin(QGraphicsItem):
    R = 10

    def __init__(self, kind):
        super().__init__()
        self.kind = kind
        self.number = 0
        self.edge = None
        self.net_xy = (0.0, 0.0)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setZValue(20)

    def boundingRect(self):
        return QRectF(-34, -38, 68, 52)

    def glyph(self):
        return {"start": "S", "end": "E"}.get(self.kind, str(self.number))

    def paint(self, p, _opt, _w=None):
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        col = QColor(PIN_COLOR[self.kind])
        p.setPen(QPen(QColor("white"), 2.5))
        p.setBrush(col)
        p.drawEllipse(QPointF(0, 0), self.R, self.R)
        f = QFont()
        f.setBold(True)
        f.setPointSizeF(9)
        p.setFont(f)
        p.setPen(QColor("white"))
        p.drawText(QRectF(-self.R, -self.R, 2 * self.R, 2 * self.R), Qt.AlignmentFlag.AlignCenter, self.glyph())
        if self.kind == "via":
            return
        label = "Start" if self.kind == "start" else "End"
        w = p.fontMetrics().horizontalAdvance(label)
        path = QPainterPath()
        path.addText(-w / 2, -self.R - 6, f, label)
        p.setPen(QPen(QColor("white"), 3.5))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(path)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(col)
        p.drawPath(path)


class _Dot(QGraphicsItem):
    def __init__(self, color=SIGNAL_COLOR, r=4.5):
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


class _Pipe(QObject):
    """A Runner's callbacks, re-emitted on the UI thread."""
    line = Signal(str)
    exited = Signal(int)


_ON_MAP_CSS = ("QToolButton{background:#FFFFFF;color:#111827;border:1px solid #B8BEC6;padding:3px 9px}"
               "QToolButton:hover{background:#EEF2F7}"
               "QToolButton:checked{background:#1F6FEB;color:#FFFFFF;border-color:#1F6FEB}"
               "QToolButton:disabled{color:#8A9099;background:#F3F4F6}")


# --------------------------------------------------------------------------- #
# The view
# --------------------------------------------------------------------------- #
class MapView(QGraphicsView):
    """Scroll to zoom around the cursor, drag to pan. mode 'track' | 'route'.

    In route mode the first click places the start, the next the end; after that a
    drag on the route line adds a stop there, and a right-click offers the rest."""
    routeChanged = Signal(object)          # EgoRoute, or None when it has no route
    message = Signal(str)                  # a problem to show ('' clears it)
    underlayChanged = Signal(str)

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
        self.setContextMenuPolicy(Qt.ContextMenuPolicy.PreventContextMenu)
        self.data = None
        self.mode = "track"
        self.underlay = "none"
        self.tool = None                   # 'via' while "Add stop" waits for its click
        self.hint = ""
        self.pins = []
        self.route = None
        self.app_edges = None
        self._undo = []
        self._road_items = []
        self._signal_items = []
        self._tile_items = {}
        self._route_scene = None
        self._drag = None
        self._bridge = _TileBridge()
        self._bridge.ready.connect(self._tile_ready)
        self._cache = tiles.TileCache(lambda *a: self._bridge.ready.emit(*a))
        self._tile_timer = QTimer(self, singleShot=True, interval=90)
        self._tile_timer.timeout.connect(self._update_tiles)
        self._live = QTimer(self, singleShot=True, interval=60)
        self._live.timeout.connect(lambda: self._reroute(quiet=True))
        self._casing = self._path_item("white", 9, 5)
        self._line = self._path_item(ROUTE_COLOR, 5, 6)
        self._app_casing = self._path_item("white", 7, 3.5)
        self._app_line = self._path_item(APP_ROUTE_COLOR, 4, 4, Qt.PenStyle.DashLine)
        for b, txt, f, tip in (("zin", "+", 1.6, "Zoom in"), ("zout", "−", 1 / 1.6, "Zoom out")):
            btn = QToolButton(self)
            btn.setText(txt)
            btn.setToolTip(tip)
            btn.setFixedSize(40, 32)
            btn.setStyleSheet(_ON_MAP_CSS + "QToolButton{font-weight:bold;padding:0}")
            btn.clicked.connect(lambda _=False, f=f: self.zoom_by(f))
            setattr(self, "_" + b, btn)
        self._fit_btn = QToolButton(self)
        self._fit_btn.setText("Fit")
        self._fit_btn.setToolTip("Show the whole map")
        self._fit_btn.setStyleSheet(_ON_MAP_CSS)
        self._btn_w = max(40, self._fit_btn.sizeHint().width())
        for b in (self._fit_btn, self._zin, self._zout):
            b.setFixedSize(self._btn_w, 32)
        self._fit_btn.clicked.connect(self.fit)
        self._under_box = QWidget(self)
        ul = QHBoxLayout(self._under_box)
        ul.setContentsMargins(0, 0, 0, 0)
        ul.setSpacing(0)
        self._under_group = QButtonGroup(self)
        for key, text in UNDERLAYS:
            b = QToolButton(checkable=True, text=text)
            b.setStyleSheet(_ON_MAP_CSS)
            b.setProperty("under", key)
            b.setChecked(key == "none")
            self._under_group.addButton(b)
            ul.addWidget(b)
        self._under_group.buttonClicked.connect(lambda b: self.set_underlay(b.property("under")))
        self.legend = _Legend(self)
        self.legend.setObjectName("legend")
        self.legend.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.legend.setStyleSheet("QWidget#legend{background:rgba(255,255,255,225);border:1px solid #C9CDD3;"
                                  "border-radius:6px} QLabel{color:#111827;background:transparent}")
        self.legend.grid.setContentsMargins(8, 5, 10, 5)
        self._app_ends = []

    @staticmethod
    def _path_item(color, width, z, style_=Qt.PenStyle.SolidLine):
        item = QGraphicsPathItem()
        pen = QPen(QColor(color), width, style_, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
        pen.setCosmetic(True)
        if style_ == Qt.PenStyle.DashLine:
            pen.setDashPattern([2.2, 1.6])
            pen.setCapStyle(Qt.PenCapStyle.FlatCap)
        item.setPen(pen)
        item.setZValue(z)
        return item

    # ------------------------------------------------------------ loading
    def load(self, data):
        sc = self.scene()
        for it in (self._casing, self._line, self._app_casing, self._app_line):
            if it.scene() is sc:
                sc.removeItem(it)
        sc.clear()
        self._app_ends = []
        self._tile_items.clear()
        self._road_items, self._signal_items, self.pins = [], [], []
        self._undo = []
        self.route = None
        self.data = data
        pad = max(data.hi - data.lo) * 3 + 2000
        a = data.to_scene(data.lo[0] - pad, data.hi[1] + pad)
        b = data.to_scene(data.hi[0] + pad, data.lo[1] - pad)
        sc.setSceneRect(QRectF(a, b))
        by_color = {}
        for lane in data.lanes:
            typ, pts = lane[0], lane[1]
            if typ == "sumo":
                _polyline(by_color.setdefault(("sumo", lane[2]), QPainterPath()), data, pts)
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
                pen = QPen(QColor(key), 1.0)
                pen.setCosmetic(True)               # keeps thin roads visible when zoomed out
                item.setPen(pen)
                item.setBrush(QColor(key))
            item.setZValue(1)
            sc.addItem(item)
            self._road_items.append(item)
        if data.roads is not None and data.network is not None:
            path = QPainterPath()
            for arr in data.edges_disp().values():
                if len(arr) >= 2:
                    _polyline(path, data, arr)
            item = QGraphicsPathItem(path)
            pen = QPen(QColor("#50545B"), 2.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                       Qt.PenJoinStyle.RoundJoin)
            pen.setCosmetic(True)                   # a minimum road width at any zoom
            item.setPen(pen)
            item.setZValue(0.9)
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
        for X, Y in data.signals_disp():
            dot = _Dot()
            dot.setPos(data.to_scene(X, Y))
            sc.addItem(dot)
            self._signal_items.append(dot)
        for it in (self._app_casing, self._app_line, self._casing, self._line):
            sc.addItem(it)
        for b in self._under_group.buttons():
            geo_ok = b.property("under") == "none" or data.geo
            b.setEnabled(geo_ok)
            b.setToolTip("" if geo_ok else "This map is not geo-referenced (or pyproj is missing), "
                                           "so no street map or satellite image can be lined up.")
        if not data.geo and self.underlay != "none":
            self.set_underlay("none")
        else:
            self.set_underlay(self.underlay)
        self.set_app_route(self.app_edges)
        self._draw_route()
        self.set_mode(self.mode)
        self.fit()

    # ------------------------------------------------------------ public
    def set_mode(self, mode):
        self.mode = mode
        for p in self.pins:
            p.setVisible(mode == "route")
        if mode != "route":
            self.tool = None
        self._update_cursor(None)
        self.viewport().update()

    def set_tool(self, kind):
        """'via' (the next click adds a stop) or None."""
        self.tool = kind
        self._update_cursor(None)

    def set_hint(self, text):
        self.hint = text or ""
        self.viewport().update()

    def set_underlay(self, name):
        if name != "none" and not (self.data and self.data.geo):
            return False
        self.underlay = name
        for b in self._under_group.buttons():
            b.setChecked(b.property("under") == name)
        for it in self._road_items:
            it.setOpacity(ROAD_OPACITY.get(name, 1.0))
        for it in self._tile_items.values():
            it.setVisible(name != "none" and it.data(0) == name)
        self._cache.cancel_all()
        self._tile_timer.start()
        self.viewport().update()
        self.underlayChanged.emit(name)
        return True

    def set_app_route(self, edges):
        """Draw the app's own route (edge ids; unknown ones skipped), dashed."""
        self.app_edges = list(edges) if edges else None
        path = QPainterPath()
        if self.data is not None and self.app_edges:
            for run in self.data.edge_runs(self.app_edges):
                _polyline(path, self.data, run)
        self._app_casing.setPath(path)
        self._app_line.setPath(path)
        for it in self._app_ends:
            if it.scene() is not None:
                self.scene().removeItem(it)
        self._app_ends = []
        runs = self.data.edge_runs(self.app_edges) if self.data is not None and self.app_edges else []
        if runs:
            for (X, Y), kind in ((runs[-1][-1], "end"), (runs[0][0], "start")):
                dot = _Dot(PIN_COLOR[kind], 5)
                dot.setZValue(9)
                dot.setToolTip(f"The app's route {'starts' if kind == 'start' else 'ends'} here")
                dot.setPos(self.data.to_scene(X, Y))
                self.scene().addItem(dot)
                self._app_ends.append(dot)
        self._show_app_ends()

    def _show_app_ends(self):
        for it in self._app_ends:
            it.setVisible(not self.pins)

    def app_route_shown(self):
        return not self._app_line.path().isEmpty()

    def set_route(self, route):
        """Show `route` (EgoRoute or None) and take its pins for editing."""
        self._set_pins(route.pins if route is not None else [])
        self.route = route
        self._draw_route()

    def pin_dicts(self):
        """The pins in driving order: start, stops, end."""
        order = ([p for p in self.pins if p.kind == "start"] + [p for p in self.pins if p.kind == "via"]
                 + [p for p in self.pins if p.kind == "end"])
        return [{"kind": p.kind, "edge": p.edge, "x": round(p.net_xy[0], 2), "y": round(p.net_xy[1], 2)}
                for p in order]

    def has(self, kind):
        return any(p.kind == kind for p in self.pins)

    def next_action(self):
        """What a plain click on the map does now: 'start', 'end', 'via' or None."""
        if self.mode != "route" or self.data is None or self.data.network is None:
            return None
        if not self.has("start"):
            return "start"
        if not self.has("end"):
            return "end"
        return "via" if self.tool == "via" else None

    def place_on_edge(self, kind, edge, frac=0.5):
        """Put a pin on `edge` at fraction `frac` of its length (as a click would)."""
        x, y = self.data.network.point_along(edge, frac)
        self._place(kind, self.data.to_scene(*self.data.net_to_disp(x, y)))

    def clear_vias(self):
        self._push_undo()
        for p in [p for p in self.pins if p.kind == "via"]:
            self._drop(p)
        self._reroute()

    def clear(self):
        if not self.pins:
            return
        self._push_undo()
        for p in list(self.pins):
            self._drop(p)
        self.tool = None
        self._reroute()

    def remove_pin(self, pin):
        self._push_undo()
        self._drop(pin)
        self._reroute()

    def can_undo(self):
        return bool(self._undo)

    def undo(self):
        if not self._undo:
            return
        self._set_pins(self._undo.pop())
        self._reroute()

    def start_from_app_route(self):
        """Pins that reproduce the app's own route (a stop wherever it leaves the
        shortest path). Returns True when the routed result matches it exactly."""
        if self.data is None or self.data.network is None or not self.app_edges:
            return False
        pins, exact = self.data.network.pins_for(self.app_edges)
        if len(pins) < 2:
            self.message.emit("None of the app's route is on this map's network.")
            return False
        self._push_undo()
        self._set_pins(pins)
        self._reroute()
        return exact

    def fit(self):
        if self.data is None:
            return
        d = self.data
        a, b = d.to_scene(d.lo[0], d.hi[1]), d.to_scene(d.hi[0], d.lo[1])
        r = QRectF(a, b)
        m = max(r.width(), r.height()) * 0.05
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

    # ------------------------------------------------------------ pins
    def _push_undo(self):
        self._undo.append(self.pin_dicts())
        del self._undo[:-50]

    def _set_pins(self, dicts):
        for p in self.pins:
            self.scene().removeItem(p)
        self.pins = []
        if self.data is not None:
            for d in dicts or []:
                self._add_pin(d["kind"], d.get("edge"), (d["x"], d["y"]))
        self._number()

    def _add_pin(self, kind, edge, net_xy, index=None):
        pin = _Pin(kind)
        pin.edge = edge
        pin.net_xy = tuple(net_xy)
        pin.setPos(self.data.to_scene(*self.data.net_to_disp(*net_xy)))
        pin.setVisible(self.mode == "route")
        self.scene().addItem(pin)
        self.pins.insert(len(self.pins) if index is None else index, pin)
        self._number()
        return pin

    def _drop(self, pin):
        if pin in self.pins:
            self.scene().removeItem(pin)
            self.pins.remove(pin)
        self._number()

    def _number(self):
        for i, p in enumerate([p for p in self.pins if p.kind == "via"], 1):
            p.number = i
            p.update()
        self._show_app_ends()

    def _snap_scene(self, scene_pt):
        net = self.data.network if self.data else None
        if net is None:
            return None
        X, Y = self.data.from_scene(scene_pt)
        x, y = self.data.disp_to_net(X, Y)
        return net.snap(x, y)

    def _via_slot(self, scene_pt):
        """Index in self.pins for a new stop at scene_pt, so stops stay in driving order."""
        vias = [p for p in self.pins if p.kind == "via"]
        if not vias:
            return len(self.pins)
        k = self._route_index(scene_pt)
        if k is not None and self._near_route(scene_pt):
            after = [v for v in vias if (self._route_index(v.pos()) or 0) > k]
            return self.pins.index(after[0]) if after else self.pins.index(vias[-1]) + 1
        # off the line: the slot that adds the least straight-line detour
        chain = ([p for p in self.pins if p.kind == "start"] + vias + [p for p in self.pins if p.kind == "end"])
        pts = [(q.pos().x(), q.pos().y()) for q in chain]
        x, y = scene_pt.x(), scene_pt.y()
        best = min(range(1, len(pts)), key=lambda i: math.dist(pts[i - 1], (x, y)) + math.dist((x, y), pts[i])
                   - math.dist(pts[i - 1], pts[i]))
        ref = chain[best]
        return self.pins.index(ref) if ref.kind == "via" else self.pins.index(vias[-1]) + 1

    def _place(self, kind, scene_pt, push=True):
        hit = self._snap_scene(scene_pt)
        if hit is None:
            return None
        eid, (px, py), _d = hit
        if push:
            self._push_undo()
        if kind in ("start", "end"):
            for p in [p for p in self.pins if p.kind == kind]:
                self._drop(p)
            pin = self._add_pin(kind, eid, (px, py))
        else:
            pin = self._add_pin("via", eid, (px, py), self._via_slot(scene_pt))
            self.tool = None
        self._reroute()
        return pin

    def _reroute(self, quiet=False):
        net = self.data.network if self.data else None
        if net is None:
            self.route = None
            self.message.emit("This map has no SUMO network here, so no route can be drawn on it.")
        elif not (self.has("start") and self.has("end")):
            self.route = None
            self.message.emit("")
        else:
            try:
                self.route = net.make_route(self.data.name, self.pin_dicts())
                self.message.emit("")
            except routing.RouteError:
                self.route = None
                self.message.emit("No drivable path through those points (a one-way street or a "
                                  "dead end?). Move a pin, or press Undo.")
        self._draw_route()
        if not quiet:
            self.routeChanged.emit(self.route)
        self._update_cursor(None)

    def _draw_route(self):
        path = QPainterPath()
        self._route_scene = None
        disp = self.data.route_disp(self.route) if self.data is not None else None
        if disp is not None and len(disp) >= 2:
            _polyline(path, self.data, disp)
            self._route_scene = np.column_stack([disp[:, 0] - self.data.origin[0],
                                                 -(disp[:, 1] - self.data.origin[1])])
        self._casing.setPath(path)
        self._line.setPath(path)

    def _route_dist(self, scene_pt):
        """(distance in scene units, segment index) from scene_pt to the route line."""
        r = self._route_scene
        if r is None or len(r) < 2:
            return None, None
        a, b = r[:-1], r[1:]
        d = b - a
        p = np.array([scene_pt.x(), scene_pt.y()])
        span = (d * d).sum(axis=1)
        span[span == 0] = 1e-12
        t = np.clip(((p - a) * d).sum(axis=1) / span, 0, 1)
        proj = a + d * t[:, None]
        dist = np.hypot(*(proj - p).T)
        i = int(dist.argmin())
        return float(dist[i]), i

    def _route_index(self, scene_pt):
        return self._route_dist(scene_pt)[1]

    def _near_route(self, scene_pt, px=9):
        dist, _i = self._route_dist(scene_pt)
        return dist is not None and dist * self.transform().m11() <= px

    # ------------------------------------------------------------ events
    def _update_cursor(self, pos):
        C = Qt.CursorShape
        if self._drag is not None:
            shape = C.ClosedHandCursor
        elif self.mode != "route":
            shape = C.ArrowCursor
        else:
            pin = self._pin_at(pos) if pos is not None else None
            if pin is not None:
                shape = C.OpenHandCursor
            elif self.next_action():
                shape = C.CrossCursor
            elif pos is not None and self._near_route(self.mapToScene(pos)):
                shape = C.PointingHandCursor
            else:
                shape = C.ArrowCursor
        self.viewport().setCursor(shape)

    def wheelEvent(self, e):
        delta = e.angleDelta().y() or e.pixelDelta().y()
        if delta:
            self.zoom_by(math.pow(1.0015, delta), e.position().toPoint())
        e.accept()

    def mousePressEvent(self, e):
        pos = e.position().toPoint()
        if e.button() == Qt.MouseButton.RightButton:
            if self.mode == "route" and self.data is not None and self.data.network is not None:
                self._context_menu(pos, e.globalPosition().toPoint())
            e.accept()
            return
        if e.button() != Qt.MouseButton.LeftButton:
            return super().mousePressEvent(e)
        pin = self._pin_at(pos) if self.mode == "route" else None
        line = (pin is None and self.mode == "route" and self.next_action() is None
                and self._near_route(self.mapToScene(pos)))
        self._drag = {"pos": pos, "pin": pin, "line": line, "moved": False, "pushed": False}
        self._update_cursor(pos)
        e.accept()

    def mouseMoveEvent(self, e):
        pos = e.position().toPoint()
        d = self._drag
        if d is None:
            self._update_cursor(pos)
            return super().mouseMoveEvent(e)
        delta = pos - d["pos"]
        if not d["moved"] and abs(delta.x()) + abs(delta.y()) > 3:
            d["moved"] = True
            if d["pin"] is not None or d["line"]:
                self._push_undo()
                d["pushed"] = True
            if d["line"]:
                hit = self._snap_scene(self.mapToScene(d["pos"]))
                if hit is not None:
                    d["pin"] = self._add_pin("via", hit[0], hit[1], self._via_slot(self.mapToScene(d["pos"])))
        if not d["moved"]:
            return
        if d["pin"] is not None:
            hit = self._snap_scene(self.mapToScene(pos))
            if hit is not None:
                eid, (px, py), _ = hit
                d["pin"].edge, d["pin"].net_xy = eid, (px, py)
                d["pin"].setPos(self.data.to_scene(*self.data.net_to_disp(px, py)))
                self._live.start()
        elif not d["line"]:
            s = self.transform().m11()
            self.translate(delta.x() / s, delta.y() / s)
            d["pos"] = pos
            self._tile_timer.start()
        e.accept()

    def mouseReleaseEvent(self, e):
        d, self._drag = self._drag, None
        if d is None:
            return super().mouseReleaseEvent(e)
        if d["pin"] is not None and d["moved"]:
            self._live.stop()
            self._reroute()
        elif not d["moved"] and self.next_action():
            self._place(self.next_action(), self.mapToScene(e.position().toPoint()))
        self._update_cursor(e.position().toPoint())
        e.accept()

    def _context_menu(self, pos, global_pos):
        pin = self._pin_at(pos)
        scene_pt = self.mapToScene(pos)
        menu = QMenu(self)
        both = self.has("start") and self.has("end")
        acts = [("Start the route here", lambda: self._place("start", scene_pt), True),
                ("End the route here", lambda: self._place("end", scene_pt), True),
                ("Add a stop here", lambda: self._place("via", scene_pt), both)]
        for text, fn, ok in acts:
            a = QAction(text, menu)
            a.setEnabled(ok)
            if not ok:
                a.setToolTip("Place the start and the end first.")
            a.triggered.connect(fn)
            menu.addAction(a)
        if pin is not None:
            menu.addSeparator()
            name = {"start": "the start", "end": "the end"}.get(pin.kind, f"stop {pin.number}")
            a = QAction(f"Remove {name}", menu)
            a.triggered.connect(lambda: self.remove_pin(pin))
            menu.addAction(a)
        menu.addSeparator()
        a = QAction("Undo", menu)
        a.setEnabled(self.can_undo())
        a.triggered.connect(self.undo)
        menu.addAction(a)
        menu.exec(global_pos)

    def _pin_at(self, pos):
        for it in self.items(pos):
            if isinstance(it, _Pin):
                return it
        return None

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self.place_overlays()
        self._tile_timer.start()

    def place_overlays(self):
        w, h = self.viewport().width(), self.viewport().height()
        x = w - self._btn_w - 12
        self._zin.move(x, h - 112)
        self._zout.move(x, h - 78)
        self._fit_btn.move(x, h - 152)
        self._under_box.adjustSize()
        self._under_box.move(w - self._under_box.width() - 10, 10)
        self.legend.adjustSize()
        self.legend.move(12, h - 48 - self.legend.height())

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
        h, vw = self.viewport().height(), self.viewport().width()
        light = self.underlay == "sat"
        fg, halo = (QColor("white"), QColor(0, 0, 0, 160)) if light else (QColor("#1F2937"), QColor(255, 255, 255, 200))
        f = QFont(self.font())
        p.setFont(f)
        fm = p.fontMetrics()
        p.setPen(QPen(halo, 6))
        p.drawLine(QPointF(14, h - 18), QPointF(14 + px, h - 18))
        p.setPen(QPen(fg, 3))
        p.drawLine(QPointF(14, h - 18), QPointF(14 + px, h - 18))
        label = f"{bar_m // 1000} km" if bar_m >= 1000 else f"{bar_m} m"
        p.setPen(fg)
        p.drawText(QPointF(14, h - 26), label)
        att = {"none": f"Roads: {os.path.basename(self.data.roads.path)}" if self.data.roads else "Roads: SUMO network",
               "osm": tiles.SOURCES["osm"]["attribution"],
               "sat": tiles.SOURCES["sat"]["attribution"]}[self.underlay]
        sf = QFont(f)
        sf.setPointSizeF(max(9.0, f.pointSizeF() - 1))
        p.setFont(sf)
        sm = p.fontMetrics()
        att = sm.elidedText(att, Qt.TextElideMode.ElideMiddle, max(60, int(vw * 0.5)))
        w = sm.horizontalAdvance(att) + 12
        p.fillRect(QRectF(vw - w - 4, h - sm.height() - 6, w, sm.height() + 4), QColor(255, 255, 255, 200))
        p.setPen(QColor("#374151"))
        p.drawText(QPointF(vw - w + 2, h - 6 - sm.descent()), att)
        if self.hint and self.mode == "route":
            p.setFont(f)
            room = vw - self._under_box.width() - 40
            text = fm.elidedText(self.hint, Qt.TextElideMode.ElideRight, max(80, room - 24))
            tw = fm.horizontalAdvance(text) + 24
            box = QRectF(10, 10, tw, fm.height() + 12)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor(17, 24, 39, 225))
            p.drawRoundedRect(box, 6, 6)
            p.setPen(QColor("white"))
            p.drawText(box, Qt.AlignmentFlag.AlignCenter, text)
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
        if self.data is not None and source == self.underlay and (source, z, x, y) not in self._tile_items:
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
# Small widgets
# --------------------------------------------------------------------------- #
def _line_icon(color, dashed=False, dot=False, w=28, h=14):
    pm = QPixmap(w * 2, h * 2)
    pm.setDevicePixelRatio(2)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    if dot:
        p.setPen(QPen(QColor("white"), 1.5))
        p.setBrush(QColor(color))
        p.drawEllipse(QPointF(w / 2, h / 2), 5, 5)
    else:
        p.setPen(QPen(QColor("white"), 7, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        p.drawLine(QPointF(3, h / 2), QPointF(w - 3, h / 2))
        pen = QPen(QColor(color), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap if dashed else Qt.PenCapStyle.RoundCap)
        if dashed:
            pen.setDashPattern([2.0, 1.4])
        p.setPen(pen)
        p.drawLine(QPointF(3, h / 2), QPointF(w - 3, h / 2))
    p.end()
    return pm


class _Legend(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.grid = QGridLayout(self)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setHorizontalSpacing(8)
        self.grid.setVerticalSpacing(2)
        self.grid.setColumnStretch(1, 1)
        self.rows = {}
        for i, (key, color, dashed, dot, text) in enumerate((
                ("custom", ROUTE_COLOR, False, False, "Your route"),
                ("app", APP_ROUTE_COLOR, True, False, "The app's own route"),
                ("signal", SIGNAL_COLOR, False, True, "Traffic signal"))):
            icon = QLabel()
            icon.setPixmap(_line_icon(color, dashed, dot))
            lab = QLabel(text)
            lab.setWordWrap(True)
            self.grid.addWidget(icon, i, 0)
            self.grid.addWidget(lab, i, 1)
            self.rows[key] = (icon, lab)

    def show_row(self, key, on):
        for w in self.rows[key]:
            w.setVisible(on)


class _Steps(QWidget):
    TEXT = ("Click the road where the ego starts.",
            "Click the road where it ends.",
            "Optional: drag the blue line, or press Add stop, to pass through another road.")

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QGridLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setHorizontalSpacing(8)
        lay.setVerticalSpacing(4)
        lay.setColumnStretch(1, 1)
        self.labels = []
        for i, t in enumerate(self.TEXT):
            num, lab = QLabel(), QLabel()
            num.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignHCenter)
            num.setMinimumWidth(num.fontMetrics().horizontalAdvance("MM"))
            lab.setWordWrap(True)
            lay.addWidget(num, i, 0)
            lay.addWidget(lab, i, 1)
            self.labels.append((num, lab, t))

    def show_state(self, current):
        """current: index of the step to do now (0, 1, 2)."""
        for i, (num, lab, t) in enumerate(self.labels):
            if i < current:
                num.setText(style.span("<b>✓</b>", style.ok_color(self)))
                lab.setText(style.note(t, self))
            elif i == current:
                num.setText(style.span(f"<b>{i + 1}</b>", style.accent(self)))
                lab.setText(f"<b>{t}</b>")
            else:
                num.setText(style.note(str(i + 1), self))
                lab.setText(style.note(t, self))


def _elide_label(text, tooltip=None):
    lab = QLabel(text)
    lab.setWordWrap(True)
    lab.setToolTip(tooltip or "")
    lab.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
    return lab


# --------------------------------------------------------------------------- #
# Dialog
# --------------------------------------------------------------------------- #
class MapDialog(QDialog):
    """The track view (mode 'track') and the route editor (mode 'route') in one window,
    with a picker to switch to any map. After exec(), `result` is a MapResult."""

    def __init__(self, map_info, mode="track", route=None, parent=None, data=None, *,
                 maps=None, app_route=None, app_path=None, route_editable=True,
                 engine=None, python=None, run_async=None, data_cache=None):
        super().__init__(parent)
        self.maps = list(maps) if maps else [map_info]
        if not any(m.get("name") == map_info.get("name") for m in self.maps):
            self.maps.insert(0, map_info)
        self.map_info = map_info
        self.initial_map = map_info.get("name")
        self.initial = route
        self.result_route = route
        self.result = MapResult(False, route, self.initial_map, None)
        self.app_route_given = list(app_route) if app_route else None
        self.app_path = app_path
        self.route_editable = route_editable
        self.engine, self.python = engine, python
        self.run_async = run_async
        self.cache = data_cache if data_cache is not None else {}
        self.maps_changed = False
        self._lib_open = False
        self._lib_return = None
        self.data = None
        self._runner = None
        self._pending = None
        self.setWindowTitle("FIXS - Map")
        self.setSizeGripEnabled(True)
        scr = (parent.screen() if parent is not None else None) or self.screen()
        avail = scr.availableGeometry() if scr is not None else None
        w, h = 1180, 780
        if avail is not None:
            w, h = min(w, int(avail.width() * 0.92)), min(h, int(avail.height() * 0.9))
        self.resize(w, h)

        self.view = MapView()
        self.view.routeChanged.connect(self._route_changed)
        self.view.message.connect(self._message)

        # top bar: the map picker
        top = QHBoxLayout()
        top.addWidget(QLabel("Map:"))
        self.map_box = style.wide_combo(QComboBox(), 28)
        self.map_box.activated.connect(self._map_picked)
        top.addWidget(self.map_box, 1)
        self.lib_btn = QPushButton("Map library…")
        self.lib_btn.setToolTip("Access to the Digital-Twin map library")
        self.lib_btn.clicked.connect(self._show_library)
        top.addWidget(self.lib_btn)

        # centre: the map, or why there is none
        self.stack = QStackedWidget()
        self.stack.addWidget(self.view)
        self.stack.addWidget(self._build_absent())
        self.stack.addWidget(self._build_loading())
        left = QVBoxLayout()
        left.addLayout(top)
        left.addWidget(self.stack, 1)

        # side panel
        self.side = QWidget()
        self.side_lay = QVBoxLayout(self.side)
        self.side_lay.setContentsMargins(4, 0, 8, 0)
        scroll = QScrollArea()
        scroll.setWidget(self.side)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        side_w = max(330, self.fontMetrics().averageCharWidth() * 46)
        right = QVBoxLayout()
        right.addWidget(scroll, 1)
        self.note_slot = QVBoxLayout()
        self.note_slot.setContentsMargins(4, 4, 8, 4)
        right.addLayout(self.note_slot)
        self.bottom = QHBoxLayout()
        right.addLayout(self.bottom)
        rw = QWidget()
        rw.setLayout(right)
        rw.setFixedWidth(side_w)
        right.setContentsMargins(0, 0, 0, 0)
        main = QHBoxLayout(self)
        main.addLayout(left, 1)
        main.addWidget(rw)
        self._build_side()
        self.note_slot.addWidget(self.route_note)
        self._build_bottom()
        QShortcut(QKeySequence.StandardKey.Undo, self, activated=self._undo)

        self._fill_maps()
        self.mode = mode
        if has_files(map_info):
            try:
                self._show_data(data or self.cache.get(map_info.get("name")) or map_data(map_info))
            except Exception as exc:
                self._show_absent(map_info, f"This map's files could not be read: {exc}")
        else:
            self._show_absent(map_info)
        self.set_mode(mode)

    # ------------------------------------------------------------ building
    def _build_absent(self):
        page = QWidget()
        outer = QVBoxLayout(page)
        box = QWidget()
        box.setMaximumWidth(620)
        lay = QVBoxLayout(box)
        self.absent_title = style.heading("", 2)
        lay.addWidget(self.absent_title)
        self.absent_text = style.help_label("")
        lay.addWidget(self.absent_text)
        row = QHBoxLayout()
        self.fetch_btn = QPushButton("Download road files")
        self.fetch_btn.setToolTip("Runs: run_cosim.py --fetch-map NAME (no CARLA import)")
        self.fetch_btn.clicked.connect(self._fetch)
        self.cancel_fetch_btn = QPushButton("Stop download")
        self.cancel_fetch_btn.clicked.connect(self._cancel_fetch)
        self.cancel_fetch_btn.hide()
        row.addWidget(self.fetch_btn)
        row.addWidget(self.cancel_fetch_btn)
        row.addStretch(1)
        lay.addLayout(row)
        self.fetch_bar = QProgressBar()
        self.fetch_bar.setRange(0, 0)
        self.fetch_bar.setTextVisible(False)
        self.fetch_bar.setMaximumHeight(8)
        self.fetch_bar.hide()
        lay.addWidget(self.fetch_bar)
        self.fetch_status = QLabel()
        self.fetch_status.setWordWrap(True)
        self.fetch_status.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.fetch_status.hide()
        lay.addWidget(self.fetch_status)
        self.lib_holder = QVBoxLayout()
        lay.addSpacing(12)
        lay.addLayout(self.lib_holder)
        self.library = None
        box.setMinimumWidth(380)
        row = QHBoxLayout()
        row.addStretch(1)
        row.addWidget(box, 4)
        row.addStretch(1)
        outer.addStretch(1)
        outer.addLayout(row)
        outer.addStretch(2)
        return page

    def _build_loading(self):
        self.loading = QLabel()
        self.loading.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.loading.setWordWrap(True)
        return self.loading

    def _build_side(self):
        L = self.side_lay
        self.head = style.heading("", 2)
        L.addWidget(self.head)
        self.where = style.help_label("")
        L.addWidget(self.where)
        L.addSpacing(6)

        # track panel
        self.track_panel = QWidget()
        tl = QVBoxLayout(self.track_panel)
        tl.setContentsMargins(0, 0, 0, 0)
        tl.addWidget(style.caption("Ego route"))
        self.track_route = QLabel()
        self.track_route.setWordWrap(True)
        tl.addWidget(self.track_route)
        self.edit_btn = QPushButton("Edit route…")
        self.edit_btn.clicked.connect(lambda: self.set_mode("route"))
        tl.addWidget(self.edit_btn)
        self.edit_note = style.help_label("")
        tl.addWidget(self.edit_note)
        L.addWidget(self.track_panel)

        # route panel
        self.route_panel = QWidget()
        rl = QVBoxLayout(self.route_panel)
        rl.setContentsMargins(0, 0, 0, 0)
        cap = QHBoxLayout()
        cap.addWidget(style.caption("Edit the ego route"), 1)
        self.back_btn = QPushButton("‹ Back to map")
        self.back_btn.setToolTip("Leave route editing; the route you drew is kept.")
        self.back_btn.clicked.connect(lambda: self.set_mode("track"))
        cap.addWidget(self.back_btn)
        rl.addLayout(cap)
        self.steps = _Steps()
        rl.addWidget(self.steps)
        self.app_btn = QPushButton("Start from the app's route")
        self.app_btn.setToolTip("Places a start, an end and the stops needed to follow the "
                                "app's own route; then change it from there.")
        self.app_btn.clicked.connect(self._from_app)
        rl.addWidget(self.app_btn)
        rl.addSpacing(4)
        rl.addWidget(style.caption("Waypoints"))
        self.wp_box = QWidget()
        self.wp_grid = QGridLayout(self.wp_box)
        self.wp_grid.setContentsMargins(0, 0, 0, 0)
        self.wp_grid.setHorizontalSpacing(6)
        self.wp_grid.setVerticalSpacing(2)
        self.wp_grid.setColumnStretch(1, 1)
        rl.addWidget(self.wp_box)
        self.stats = QLabel()
        self.stats.setWordWrap(True)
        rl.addWidget(self.stats)
        self.msg = QLabel()
        self.msg.setWordWrap(True)
        self.msg.setStyleSheet(f"color: {style.warn_color(self).name()};")
        self.msg.hide()
        rl.addWidget(self.msg)
        tools = QHBoxLayout()
        self.stop_btn = QPushButton("Add stop", checkable=True)
        self.stop_btn.setToolTip("Then click the road the route should pass through.")
        self.stop_btn.toggled.connect(self._stop_toggled)
        self.undo_btn = QPushButton("Undo")
        self.undo_btn.setToolTip("Undo the last change (Ctrl+Z)")
        self.undo_btn.clicked.connect(self._undo)
        self.clear_btn = QPushButton("Clear")
        self.clear_btn.setToolTip("Remove every pin and start over")
        self.clear_btn.clicked.connect(self.view.clear)
        for b in (self.stop_btn, self.undo_btn, self.clear_btn):
            tools.addWidget(b)
        rl.addLayout(tools)
        rl.addWidget(style.help_label("Drag a pin to move it. Right-click the map for more."))
        L.addWidget(self.route_panel)

        self.legend = self.view.legend
        L.addStretch(1)
        self.route_note = style.help_label(ROUTE_NOTE)

    def _build_bottom(self):
        B = self.bottom
        self.own_btn = QPushButton("Use the app's own route")
        self.own_btn.setToolTip("Drop the custom route; the run drives the app's preset route.")
        self.own_btn.clicked.connect(self._use_app_route)
        self.cancel_btn = QPushButton("Cancel")
        self.cancel_btn.clicked.connect(self.reject)
        self.ok_btn = QPushButton("Use this route")
        self.ok_btn.setDefault(True)
        self.ok_btn.clicked.connect(self._ok)
        col = QVBoxLayout()
        col.addWidget(self.own_btn)
        row = QHBoxLayout()
        row.addWidget(self.cancel_btn)
        row.addWidget(self.ok_btn)
        col.addLayout(row)
        B.addLayout(col)
        for b in (self.own_btn, self.cancel_btn, self.ok_btn, self.back_btn):
            b.setMinimumWidth(b.sizeHint().width())

    # ------------------------------------------------------------ maps
    def _fill_maps(self):
        order = sorted(self.maps, key=lambda m: (0 if has_files(m) else 1 if m.get("library") else 2,
                                                 (m.get("title") or m.get("name") or "").lower()))
        self.map_box.blockSignals(True)
        self.map_box.clear()
        for m in order:
            title = m.get("title") or m.get("name")
            self.map_box.addItem(f"{title}  —  {map_status(m)}", m.get("name"))
            self.map_box.setItemData(self.map_box.count() - 1,
                                     f"{title}\n{m.get('name')}: {map_status(m)}", Qt.ItemDataRole.ToolTipRole)
        i = self.map_box.findData(self.map_info.get("name"))
        self.map_box.setCurrentIndex(max(0, i))
        self.map_box.setToolTip(self.map_box.currentText())
        self.map_box.blockSignals(False)
        lib = any(m.get("library") for m in self.maps)
        self.lib_btn.setText("Map library…" if lib else "No library maps - why?")

    def _info(self, name):
        return next((m for m in self.maps if m.get("name") == name), None)

    def _map_picked(self, _i):
        self._lib_open = False
        self._lib_return = None
        name = self.map_box.currentData()
        m = self._info(name)
        if m is None or name == (self.data.name if self.data else None) and self.stack.currentIndex() == 0:
            return
        self.map_info = m
        self.map_box.setToolTip(self.map_box.currentText())
        if not has_files(m):
            self._show_absent(m)
            return
        if name in self.cache and not isinstance(self.cache[name], Exception):
            self._show_data(self.cache[name])
            return
        self.loading.setText(f"Loading {m.get('title') or name} …")
        self.stack.setCurrentIndex(2)
        self._pending = name

        def done(res, name=name):
            if isinstance(res, Exception):
                if self._pending == name:
                    self._show_absent(m, f"This map's files could not be read: {res}")
                return
            self.cache[name] = res
            if self._pending == name:
                self._show_data(res)
        self._async(lambda: map_data(m), done)

    def _async(self, fn, cb):
        if self.run_async is not None:
            self.run_async(fn, cb)
            return
        try:
            res = fn()
        except Exception as exc:
            res = exc
        cb(res)

    def _show_data(self, data):
        self._pending = None
        self.data = data
        self.cache[data.name] = data
        keep = self.view.route if self.view.route is not None and self.view.route.map == data.name else None
        if keep is None and self.initial is not None and self.initial.map == data.name:
            keep = self.initial
        self.view.app_edges = self._app_edges(data)
        self.view.load(data)
        self.view.set_route(keep)
        self.stack.setCurrentIndex(0)
        self._describe()
        self.set_mode(self.mode if data.network is not None else "track")
        self._route_changed(self.view.route)

    def _app_edges(self, data):
        if self.app_route_given and (data.name == self.initial_map or self.app_path is None):
            return self.app_route_given
        if self.app_path:
            return routing.app_route(self.app_path, data.net_path)
        return None

    def _show_absent(self, m, problem=None):
        self.data = None
        self.map_info = m
        title = m.get("title") or m.get("name")
        self.absent_title.setText(title)
        if problem:
            text = problem
        elif m.get("library"):
            text = (f"<b>{m.get('name')}</b> is in the map library, but its road files (SUMO "
                    "network and OpenDRIVE) are not on this machine yet. Download them to see the "
                    "map and draw a route on it. This does not import the map into CARLA; a run "
                    "does that when it needs to.")
        elif m.get("cooked"):
            text = (f"<b>{m.get('name')}</b> is cooked into CARLA here, but there are no road files "
                    "(SUMO network or OpenDRIVE) for it in the map cache, and it is not in the map "
                    "library, so there is nothing to draw.")
        else:
            text = f"There are no road files for <b>{m.get('name')}</b> on this machine."
        self.absent_text.setText(text)
        self.fetch_btn.setVisible(bool(m.get("library")) and not problem)
        self.fetch_btn.setEnabled(self._runner is None)
        if not m.get("library"):
            self.fetch_status.hide()
        self.stack.setCurrentIndex(1)
        self._describe()
        self.set_mode("track")

    def _show_library(self):
        if self.stack.currentIndex() == 1 and self._lib_open:
            self._back_from_library()
            return
        self._lib_return = self.data
        self._lib_open = True
        self.lib_btn.setText("‹ Back to the map" if self.data is not None else self.lib_btn.text())
        self.absent_title.setText("Map library")
        lib = any(m.get("library") for m in self.maps)
        self.absent_text.setText(
            ("Maps marked “in the library” can be downloaded from the map picker. "
             if lib else "The map picker lists no library maps: either the library could not be "
                         "read yet, or this machine has never listed it. ")
            + "The checks below show what this machine can reach. After signing in, press "
              "Refresh map list.")
        self.fetch_btn.hide()
        self.fetch_status.hide()
        self._ensure_library(refresh=True)
        self.stack.setCurrentIndex(1)
        self.data = None
        self._describe()
        self.set_mode("track")

    def _back_from_library(self):
        self._lib_open = False
        self._fill_maps()
        back = self._lib_return
        self._lib_return = None
        if back is not None:
            self.map_info = self._info(back.name) or self.map_info
            self.map_box.setCurrentIndex(max(0, self.map_box.findData(back.name)))
            self.data = back
            self.stack.setCurrentIndex(0)
            self._describe()
            self.set_mode(self.mode)

    def _ensure_library(self, refresh=False):
        from . import library
        if self.library is None:
            self.library = library.LibraryPanel(self._lib_async(), engine=self.engine, heading=False)
            self.lib_holder.addWidget(self.library)
            self.refresh_btn = QPushButton("Refresh map list")
            self.refresh_btn.setToolTip("Read the library's list of maps again")
            self.refresh_btn.clicked.connect(lambda: self._refresh_maps())
            self.library.add_button(self.refresh_btn)
        else:
            self.library.check()
        self.refresh_btn.setVisible(refresh)

    def _lib_async(self):
        if self.run_async is not None:
            return self.run_async
        from . import library
        return library.make_run_async()

    def _refresh_maps(self, then=None):
        from . import core
        engine = self.engine or core.ENGINE
        self.refresh_btn.setEnabled(False) if hasattr(self, "refresh_btn") else None

        def work():
            try:
                core.refresh_library(engine=engine)
            except Exception:
                pass
            return core.list_maps(engine=engine, python=self.python)

        def done(res):
            if hasattr(self, "refresh_btn"):
                self.refresh_btn.setEnabled(True)
            if isinstance(res, Exception):
                self.fetch_status.setText(f"Could not list the maps: {res}")
                self.fetch_status.show()
                return
            self.maps = res.get("maps") or self.maps
            self.maps_changed = True
            self._fill_maps()
            if then:
                then()
        self._async(work, done)

    # ------------------------------------------------------------ download
    def _fetch(self):
        from . import core
        name = self.map_info.get("name")
        self._pipe = _Pipe()
        self._pipe.line.connect(self._fetch_line)
        self._pipe.exited.connect(lambda rc, name=name: self._fetched(rc, name))
        self._runner = core.Runner(engine=self.engine or core.ENGINE, python=self.python)
        self._fetch_log = []
        self._fetch_t0 = time.monotonic()
        try:
            self._runner.start(core.fetch_map_args(name), self._pipe.line.emit, self._pipe.exited.emit,
                               stoppable=False)
        except OSError as exc:
            self._runner = None
            self._fetch_line(f"Could not start the engine: {exc}")
            return
        self.fetch_btn.setEnabled(False)
        self.cancel_fetch_btn.show()
        self.fetch_bar.show()
        self.fetch_status.setText("Starting the download …")
        self.fetch_status.show()
        self.map_box.setEnabled(False)

    def _fetch_line(self, line):
        line = line.strip()
        if not line:
            return
        self._fetch_log = (getattr(self, "_fetch_log", []) + [line])[-200:]
        secs = int(time.monotonic() - getattr(self, "_fetch_t0", time.monotonic()))
        text = fetch_words(line)
        if text is None:
            return
        self.fetch_status.setText(f"{text}  ({secs} s)")
        self.fetch_status.setToolTip("\n".join(self._fetch_log[-25:]))
        self.fetch_status.show()

    def _cancel_fetch(self):
        if self._runner is not None:
            self._runner.kill()

    def _fetched(self, rc, name):
        self._runner = None
        self.cancel_fetch_btn.hide()
        self.fetch_bar.hide()
        self.fetch_btn.setEnabled(True)
        self.map_box.setEnabled(True)
        if rc != 0:
            why = [ln for ln in self._fetch_log if "could not" in ln.lower() or "not in the" in ln.lower()
                   or "failed" in ln.lower()]
            self.fetch_status.setText(style.span(
                "The download did not finish. " + (why[-1] if why else (self._fetch_log or [""])[-1]),
                style.bad_color(self)))
            self._ensure_library()
            return
        self.fetch_status.setText("Downloaded. Loading the map …")

        def reopen():
            m = self._info(name)
            if m is not None:
                self.map_box.setCurrentIndex(max(0, self.map_box.findData(name)))
                self._map_picked(self.map_box.currentIndex())
        self._refresh_maps(then=reopen)

    # ------------------------------------------------------------ side panel
    def _describe(self):
        info, d = self.map_info, self.data
        self.head.setText(info.get("title") or info.get("name") or "")
        where = info.get("place") or ""
        if d is not None and d.center_lonlat:
            lon, lat = d.center_lonlat
            where += (" · " if where else "") + (f"{abs(lat):.3f}° {'N' if lat >= 0 else 'S'}, "
                                                       f"{abs(lon):.3f}° {'E' if lon >= 0 else 'W'}")
        facts = []
        if d is not None:
            if d.roads is not None:
                facts.append(f"{d.roads.roads} roads")
            if d.network is not None:
                facts.append(f"{len(d.network.edges)} drivable edges")
                facts.append(f"{len(d.network.signals())} signals")
        lines = [x for x in (where, " · ".join(facts), f"Map name: {info.get('name')}") if x]
        self.where.setText("<br>".join(lines))
        self.setWindowTitle(f"FIXS - {'Edit route' if self.mode == 'route' else 'Map'}: "
                            f"{info.get('title') or info.get('name')}")

    def set_mode(self, mode):
        net = self.data is not None and self.data.network is not None
        if mode == "route" and not (net and self.route_editable):
            mode = "track"
        self.mode = mode
        self.view.set_mode(mode)
        self.track_panel.setVisible(mode == "track" and self.data is not None)
        self.route_panel.setVisible(mode == "route")
        self.back_btn.setVisible(mode == "route")
        self.stop_btn.setChecked(False)
        self._describe()
        self._refresh()

    def _stop_toggled(self, on):
        self.view.set_tool("via" if on else None)
        self._refresh()

    def _undo(self):
        if self.mode == "route":
            self.view.undo()

    def _from_app(self):
        exact = self.view.start_from_app_route()
        if self.view.route is not None and not exact:
            self._message("This follows the app's route as closely as the stops allow; parts of it "
                          "are not on this map's network.")

    def _message(self, text):
        self.msg.setText(text)
        self.msg.setVisible(bool(text))

    def _route_changed(self, _route):
        if self.view.tool is None and self.stop_btn.isChecked():
            self.stop_btn.blockSignals(True)
            self.stop_btn.setChecked(False)
            self.stop_btn.blockSignals(False)
        self._refresh()

    def _waypoints(self):
        while self.wp_grid.count():
            w = self.wp_grid.takeAt(0).widget()
            if w is not None:
                w.deleteLater()
        net = self.data.network if self.data is not None else None
        pins = [p for p in self.view.pins if p.kind == "start"] + \
               [p for p in self.view.pins if p.kind == "via"] + [p for p in self.view.pins if p.kind == "end"]
        if not pins:
            lab = QLabel(style.note("None yet.", self))
            self.wp_grid.addWidget(lab, 0, 0, 1, 3)
            return
        for r, pin in enumerate(pins):
            name = {"start": "Start", "end": "End"}.get(pin.kind, f"Stop {pin.number}")
            badge = QLabel()
            badge.setPixmap(_line_icon(PIN_COLOR[pin.kind], dot=True, w=16))
            road = net.label(pin.edge) if net is not None else str(pin.edge)
            lab = _elide_label(f"<b>{name}</b>  {road}", f"{name}: {road}\nedge {pin.edge}")
            rm = QToolButton()
            rm.setText("✕")
            rm.setToolTip(f"Remove {name.lower()}")
            rm.clicked.connect(lambda _=False, p=pin: self.view.remove_pin(p))
            self.wp_grid.addWidget(badge, r, 0)
            self.wp_grid.addWidget(lab, r, 1)
            self.wp_grid.addWidget(rm, r, 2)

    def _route_words(self, route):
        net = self.data.network if self.data is not None else None
        if route is None or net is None:
            return ""
        mins = net.drive_time(route.edges) / 60
        t = "under a minute" if mins < 1 else f"about {mins:.0f} min"
        return f"{route.length / 1000:.2f} km, {t} at the speed limits"

    def _refresh(self):
        v, route = self.view, self.view.route
        net = self.data is not None and self.data.network is not None
        app_on = v.app_route_shown()
        # track panel
        if route is not None:
            self.track_route.setText(f"<b>Your route</b>: {self._route_words(route)}. The app's own "
                                     "route is not used.")
        elif app_on:
            self.track_route.setText("<b>The app's own route</b>, drawn dashed." +
                                     (" Press Edit route to draw your own." if net and self.route_editable else ""))
        else:
            self.track_route.setText("<b>The app's own route</b>." +
                                     (" Press Edit route to draw your own." if net and self.route_editable else ""))
        self.edit_btn.setVisible(net and self.route_editable)
        if self.data is None:
            self.edit_note.setText("")
        elif not net:
            self.edit_note.setText("This map has no SUMO network here, so a route cannot be drawn on it.")
        elif not self.route_editable:
            self.edit_note.setText("This app does not take a custom route; it always drives its own.")
        else:
            self.edit_note.setText("")
        self.edit_note.setVisible(bool(self.edit_note.text()))
        # route panel
        step = 0 if not v.has("start") else 1 if not v.has("end") else 2
        self.steps.show_state(step)
        if self.mode == "route":
            hint = {"start": "Click the road where the ego starts",
                    "end": "Click the road where the ego's route ends",
                    "via": "Click the road the route should pass through"}.get(v.next_action())
            if hint is None and route is not None:
                hint = "Drag the blue line to pass through another road"
            v.set_hint(hint or "")
        self.app_btn.setVisible(app_on)
        self.app_btn.setEnabled(app_on)
        self._waypoints()
        self.stats.setText(self._route_words(route) + (f" · {len(route.edges)} roads" if route else "")
                           if route is not None else style.note("No route yet.", self))
        self.stop_btn.setEnabled(v.has("start") and v.has("end"))
        self.undo_btn.setEnabled(v.can_undo())
        self.clear_btn.setEnabled(bool(v.pins))
        # legend + note
        self.legend.show_row("custom", route is not None or self.mode == "route")
        self.legend.show_row("app", app_on)
        self.legend.show_row("signal", self.data is not None and len(self.data.signals_disp()) > 0)
        self.legend.setVisible(self.data is not None)
        self.view.place_overlays()
        self.route_note.setVisible(self.mode == "route" or route is not None)
        # bottom
        changed_map = self.map_info.get("name") != self.initial_map
        changed_route = _route_key(route) != _route_key(self.initial)
        has_map = self.data is not None
        self.own_btn.setVisible(has_map and self.mode == "route" and (self.initial is not None or route is not None))
        if self.mode == "route":
            self.ok_btn.setText("Use this route")
            self.ok_btn.setEnabled(route is not None)
        elif changed_map or changed_route:
            self.ok_btn.setText("Use this map and route" if changed_map and route is not None else
                                "Use this map" if changed_map else "Use this route")
            self.ok_btn.setEnabled(has_map)
        else:
            self.ok_btn.setText("Close")
            self.ok_btn.setEnabled(True)
        self._ok_closes = self.mode != "route" and not (changed_map or changed_route)
        edit_first = self._ok_closes and net and self.route_editable
        self.edit_btn.setDefault(bool(edit_first))
        self.ok_btn.setDefault(not edit_first)
        self.cancel_btn.setVisible(self.mode == "route" or changed_map or changed_route)

    # ------------------------------------------------------------ results
    def _finish(self, accepted, route):
        name = self.data.name if (accepted and self.data is not None) else self.initial_map
        self.result_route = route if accepted else self.initial
        self.result = MapResult(accepted, self.result_route, name,
                                self.maps if self.maps_changed else None)
        if self._runner is not None:
            self._runner.kill()
        (self.accept if accepted else self.reject)()

    def _ok(self):
        if self._ok_closes:
            self._finish(False, self.initial)
            return
        self._finish(True, self.view.route)

    def _use_route(self):
        self._finish(True, self.view.route)

    def _use_app_route(self):
        self._finish(True, None)

    def reject(self):
        if self._runner is not None:
            self._runner.kill()
        if not self.result.accepted:
            self.result = MapResult(False, self.initial, self.initial_map,
                                    self.maps if self.maps_changed else None)
        super().reject()


def fetch_words(line):
    """A `--fetch-map` output line as a short status for people, or None to skip it."""
    import re
    low = line.lower()
    if "into cache" in low:
        return None
    if "downloading release" in low:
        return "Downloading the map's bundle from the library …"
    m = re.search(r"(\d+) MB in the cache so far", line)
    if m:
        return f"Downloading … {m.group(1)} MB so far"
    if "using cached" in low:
        return "Using the bundle already downloaded …"
    if "unpacked" in low:
        return "Unpacking the road files …"
    text = line.split("]", 1)[1].strip() if line.startswith("[") and "]" in line else line
    return text if len(text) <= 160 else text[:157] + "…"


def _route_key(route):
    return None if route is None else (route.map, tuple(route.edges))


def open_track(map_info, route=None, parent=None, data=None, **kw):
    """Show the map (read-only until "Edit route…"). Returns a MapResult."""
    return _run(map_info, "track", route, parent, data, **kw)


def edit_route(map_info, route=None, parent=None, data=None, **kw):
    """Open the route editor. Returns a MapResult; its route None = the app's own."""
    return _run(map_info, "route", route, parent, data, **kw)


def _run(map_info, mode, route, parent, data=None, **kw):
    try:
        dlg = MapDialog(map_info, mode, route, parent, data=data, **kw)
    except Exception as exc:
        QMessageBox.warning(parent, "FIXS", f"Cannot show this map:\n{exc}")
        return MapResult(False, route, map_info.get("name"), None)
    dlg.exec()
    return dlg.result


# --------------------------------------------------------------------------- #
# Thumbnail
# --------------------------------------------------------------------------- #
THUMB = {False: {"bg": "#EEF0EA", "road": "#7D838C", "edge": "#FFFFFF", "signal": "#D9363E",
                "app": APP_ROUTE_COLOR, "route": ROUTE_COLOR},
         True: {"bg": "#262A31", "road": "#8C939D", "edge": "#1B1E23", "signal": "#FF6B6B",
                "app": "#E879F9", "route": "#4C9AFF"}}


def thumbnail(data, route=None, app_route=None, size=(360, 220), dark=None, dpr=1.0):
    """A small, crisp picture of the map for the Run tab: roads, signals, the app's own
    route (dashed) and the custom `route` (solid, with start and end). `size` is logical
    pixels; the image is rendered at size * dpr and tagged with that ratio. dark None
    follows the application palette."""
    from PySide6.QtGui import QImage
    if dark is None:
        try:
            dark = style.is_dark()
        except Exception:
            dark = False
    pal = THUMB[bool(dark)]
    w, h = int(size[0]), int(size[1])
    img = QImage(max(1, round(w * dpr)), max(1, round(h * dpr)), QImage.Format.Format_ARGB32_Premultiplied)
    img.setDevicePixelRatio(dpr)
    img.fill(QColor(pal["bg"]))
    lo, hi = data.lo.copy(), data.hi.copy()
    rdisp = data.route_disp(route)
    app_runs = data.edge_runs(app_route) if app_route else []
    for arr in ([rdisp] if rdisp is not None else []) + app_runs:
        lo, hi = np.minimum(lo, arr.min(axis=0)), np.maximum(hi, arr.max(axis=0))
    pad = max(10.0, min(w, h) * 0.07)
    span = np.maximum(hi - lo, 1e-6)
    s = min((w - 2 * pad) / span[0], (h - 2 * pad) / span[1])
    ox = (w - span[0] * s) / 2 - lo[0] * s
    oy = (h + span[1] * s) / 2 + lo[1] * s

    def path_of(arr, close=False):
        pth = QPainterPath()
        pth.moveTo(arr[0, 0] * s + ox, oy - arr[0, 1] * s)
        for X, Y in arr[1:]:
            pth.lineTo(X * s + ox, oy - Y * s)
        if close:
            pth.closeSubpath()
        return pth

    p = QPainter(img)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    road = QColor(pal["road"])
    if data.network is not None:
        disp = data.edges_disp()
        for eid, info in data.network.edges.items():
            arr = disp[eid]
            if len(arr) < 2:
                continue
            width = max(0.9 + 0.45 * info["lanes"], min(6.0, info["lanes"] * 3.2 * s))
            p.setPen(QPen(road, width, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
            p.drawPath(path_of(arr))
    else:
        p.setPen(QPen(road, 1.0))
        p.setBrush(road)
        drive = {k for k, v in LANE_FILL.items() if v == "#50545B"}
        for typ, pts in data.lanes:
            if typ in drive and len(pts) >= 3:
                p.drawPath(path_of(pts, close=True))
    sig = data.signals_disp()
    if len(sig):
        r = 2.6 if len(sig) < 80 else 1.8
        p.setPen(QPen(QColor(pal["edge"]), 1.0))
        p.setBrush(QColor(pal["signal"]))
        for X, Y in sig:
            p.drawEllipse(QPointF(X * s + ox, oy - Y * s), r, r)

    def stroke(arr, color, width, dashed=False):
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor(pal["edge"]), width + 2.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                      Qt.PenJoinStyle.RoundJoin))
        p.drawPath(path_of(arr))
        pen = QPen(QColor(color), width, Qt.PenStyle.SolidLine,
                   Qt.PenCapStyle.FlatCap if dashed else Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin)
        if dashed:
            pen.setDashPattern([2.4, 1.6])
        p.setPen(pen)
        p.drawPath(path_of(arr))

    for arr in app_runs:
        stroke(arr, pal["app"], 2.6 if rdisp is not None else 3.2, dashed=True)
    if rdisp is not None and len(rdisp) >= 2:
        stroke(rdisp, pal["route"], 3.6)
    ends = rdisp if rdisp is not None and len(rdisp) >= 2 else (app_runs[0] if len(app_runs) == 1 else None)
    if ends is None and app_runs:
        ends = np.vstack([app_runs[0][:1], app_runs[-1][-1:]])
    if ends is not None:
        for (X, Y), kind in ((ends[-1], "end"), (ends[0], "start")):
            p.setPen(QPen(QColor("white"), 1.8))
            p.setBrush(QColor(PIN_COLOR[kind]))
            p.drawEllipse(QPointF(X * s + ox, oy - Y * s), 5.0, 5.0)
    p.end()
    return img


def thumbnail_pixmap(data, route=None, app_route=None, size=(360, 220), widget=None):
    """thumbnail() as a QPixmap at `widget`'s device pixel ratio and theme."""
    dpr = widget.devicePixelRatioF() if widget is not None else 1.0
    dark = style.is_dark(widget) if widget is not None else None
    return QPixmap.fromImage(thumbnail(data, route, app_route, size, dark, dpr))
