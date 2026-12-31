"""
gui/mapview.py - the map window behind the Run tab's track view and route editor (#78).

MapView draws a map's OpenDRIVE roads over an optional OSM or satellite underlay,
zooms around the cursor, pans by dragging and turns with Shift+scroll or a right-drag.
In 'route' mode it edits the ego route with start / stop / end pins, re-routed on the
SUMO network on every change; the app's own route is drawn dashed beside it. MapDialog
wraps it with a map picker (switch to any map from `run_cosim --list maps`, downloading
road files from the library when needed). MapPreview is the same map, read-only and
small, for the Run tab's track card.

Entry points for the Run tab: MapPreview, open_track(), edit_route() (both return a
MapResult), thumbnail(), app_route_for().
"""
import math
import os
import time
from dataclasses import dataclass

from . import prefer_system_icu

prefer_system_icu()

import numpy as np  # noqa: E402
from PySide6.QtCore import QEvent, QObject, QPointF, QRectF, QSize, Qt, QTimer, Signal  # noqa: E402
from PySide6.QtGui import (QAction, QColor, QFont, QKeySequence, QPainter,  # noqa: E402
                           QPainterPath, QPalette, QPen, QPixmap, QPolygonF, QShortcut)
from PySide6.QtWidgets import (QButtonGroup, QComboBox, QDialog, QFrame,  # noqa: E402
                               QGraphicsItem, QGraphicsPathItem, QGraphicsPixmapItem,
                               QGraphicsScene, QGraphicsView, QGridLayout, QHBoxLayout,
                               QLabel, QMenu, QMessageBox, QProgressBar, QPushButton,
                               QScrollArea, QSizePolicy, QStackedLayout, QStackedWidget, QToolButton,
                               QVBoxLayout, QWidget)

from . import routing, style, tiles, xodr  # noqa: E402

DRIVE_TYPES = frozenset(("driving", "bidirectional", "onRamp", "offRamp", "entry", "exit",
                         "connectingRamp", "slipLane", "stop"))
LANE_CLASS = dict({t: "drive" for t in DRIVE_TYPES}, parking="parking", shoulder="shoulder",
                  border="border", median="median", sidewalk="walk", walking="walk", curb="curb",
                  biking="bike", bike="bike", restricted="restricted")
MARK = {"white": "#F5F5F5", "yellow": "#F2C94C"}
PIN_COLOR = {"start": "#16A34A", "via": "#334155", "end": "#DC2626"}
ROUTE_COLOR = "#1F6FEB"
APP_ROUTE_COLOR = "#A21CAF"
SIGNAL_COLOR = "#E5484D"
_OVER_IMAGE = {"parking": "#48505B", "shoulder": "#454C56", "bike": "#2F6B4F", "restricted": "#48505B"}
# How the roads are drawn: on the plain background (light / dark theme) and over each underlay.
# casing: a bright outline under the road fill, so roads stand out from the imagery.
LOOKS = {
    "light": {"bg": "#E8EAE4", "drive": "#50545B", "casing": None, "opacity": 1.0, "dark_map": False,
              "lanes": {"parking": "#5E626A", "shoulder": "#6E737A", "border": "#8B9097",
                        "median": "#9AA39A", "walk": "#C9CCCF", "curb": "#B5B8BC", "bike": "#4F6F5C",
                        "restricted": "#7A7F86"},
              "route": ROUTE_COLOR, "app": APP_ROUTE_COLOR, "halo": "#FFFFFF"},
    "dark": {"bg": "#1B1F24", "drive": "#5A616B", "casing": None, "opacity": 1.0, "dark_map": True,
             "lanes": {"parking": "#4D545E", "shoulder": "#454B54", "border": "#3A4048",
                       "median": "#33413A", "walk": "#343A42", "curb": "#4A5059", "bike": "#35574A",
                       "restricted": "#474D56"},
             "route": "#4C9AFF", "app": "#E879F9", "halo": "#0B0D10"},
    "osm": {"bg": "#F2EFE9", "drive": "#2F343C", "casing": "#FFFFFF", "opacity": 0.9, "dark_map": False,
            "tiles": 0.7,
            "lanes": _OVER_IMAGE, "route": ROUTE_COLOR, "app": APP_ROUTE_COLOR, "halo": "#FFFFFF"},
    "sat": {"bg": "#1E201E", "drive": "#23272E", "casing": "#F8FAFC", "opacity": 0.86, "dark_map": True,
            "tiles": 0.85,
            "lanes": _OVER_IMAGE, "route": ROUTE_COLOR, "app": APP_ROUTE_COLOR, "halo": "#FFFFFF"},
}
UNDERLAYS = (("none", "Roads"), ("osm", "Street map"), ("sat", "Satellite"))
ROUTE_NOTE = "The run drives this route instead of the app's own. The scenario yaml is not changed."
NAV_TIP = "Scroll to zoom, drag to move. Shift+scroll or right-drag turns the map."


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
    """MapData from one `run_cosim --list maps --json` record (needs xodr and/or net), with
    its drawing paths built, so a worker thread can do all the slow part."""
    data = MapData(map_info.get("xodr"), map_info.get("net"), name=map_info.get("name"),
                   title=map_info.get("title"), place=map_info.get("place"))
    _layers(data)                          # the drawing paths, built here on the caller's worker thread
    return data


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
# Roads: paths built once per map, restyled per look
# --------------------------------------------------------------------------- #
def _layers(data):
    """A map's roads as QPainterPaths by lane class, built once and kept on `data`."""
    got = getattr(data, "_qt_layers", None)
    if got is not None:
        return got
    lanes, sumo = {}, {}
    for lane in data.lanes:
        if lane[0] == "sumo":
            _polyline(sumo.setdefault(lane[2], QPainterPath()), data, lane[1])
        else:
            _polygon(lanes.setdefault(LANE_CLASS.get(lane[0], "drive"), QPainterPath()), data, lane[1])
    for path in lanes.values():
        path.setFillRule(Qt.FillRule.WindingFill)       # lanes overlap at junctions
    net = QPainterPath()
    if data.roads is not None and data.network is not None:
        for arr in data.edges_disp().values():
            if len(arr) >= 2:
                _polyline(net, data, arr)
    marks = {}
    for color, pts in data.marks:
        _polyline(marks.setdefault(color, QPainterPath()), data, pts)
    cross = QPainterPath()
    for pts in data.crosswalks:
        _polygon(cross, data, pts)
    cross.setFillRule(Qt.FillRule.WindingFill)
    data._qt_layers = {"lanes": lanes, "sumo": sumo, "net": net, "marks": marks, "cross": cross}
    return data._qt_layers


def _pen(color, width, cosmetic=False, cap=Qt.PenCapStyle.RoundCap, dashed=False):
    pen = QPen(QColor(color), width, Qt.PenStyle.SolidLine, cap, Qt.PenJoinStyle.RoundJoin)
    pen.setCosmetic(cosmetic)
    if dashed:
        pen.setDashPattern([2.2, 1.6])
        pen.setCapStyle(Qt.PenCapStyle.FlatCap)
    return pen


class _Roads:
    """One map's road items in a scene. restyle() switches the look, rescale() follows
    the zoom; neither rebuilds anything."""

    def __init__(self, data, scene):
        L = _layers(data)
        self.items = []

        def add(path, z):
            it = QGraphicsPathItem(path)
            it.setZValue(z)
            scene.addItem(it)
            self.items.append(it)
            return it
        drive = L["lanes"].get("drive")
        self.casing = add(drive, 0.8) if drive is not None else None
        self.sumo_casing = {n: add(p, 0.8) for n, p in L["sumo"].items()}
        self.net = add(L["net"], 0.9) if not L["net"].isEmpty() else None
        self.lanes = {k: add(p, 1.0 if k == "drive" else 0.95) for k, p in L["lanes"].items()}
        self.sumo = {n: add(p, 1.0) for n, p in L["sumo"].items()}
        self.marks = {c: add(p, 2) for c, p in L["marks"].items()}
        self.cross = add(L["cross"], 3) if not L["cross"].isEmpty() else None
        self.look = None

    def restyle(self, look):
        self.look = look
        lk = LOOKS[look]
        drive, cas = QColor(lk["drive"]), lk["casing"]
        for k, it in self.lanes.items():
            col = lk["drive"] if k == "drive" else lk["lanes"].get(k)
            it.setVisible(col is not None)
            if col is not None:
                it.setPen(_pen(col, 1.0, cosmetic=True))     # thin roads stay visible zoomed out
                it.setBrush(QColor(col))
        for n, it in self.sumo.items():
            it.setPen(_pen(drive, 3.3 * n, cap=Qt.PenCapStyle.FlatCap))
        for n, it in self.sumo_casing.items():
            it.setVisible(cas is not None)
            if cas:
                it.setPen(_pen(cas, 3.3 * n + 2.0, cap=Qt.PenCapStyle.FlatCap))
        if self.casing is not None:
            self.casing.setVisible(cas is not None)
            if cas:
                self.casing.setPen(_pen(cas, 2.6, cosmetic=True))
                self.casing.setBrush(Qt.BrushStyle.NoBrush)
        if self.net is not None:
            self.net.setPen(_pen(drive, 2.0, cosmetic=True))  # a minimum road width at any zoom
        if self.cross is not None:
            self.cross.setPen(QPen(QColor(255, 255, 255, 200), 0.15))
            self.cross.setBrush(QColor(255, 255, 255, 110))
        for it in [self.casing, self.net] + list(self.lanes.values()) + list(self.sumo.values()) \
                + list(self.sumo_casing.values()):
            if it is not None:
                it.setOpacity(lk["opacity"])

    def rescale(self, scale):
        """scale: screen pixels per scene metre. Markings stay at least a hairline wide and
        are hidden once lanes are only a few pixels across."""
        mpp = 1.0 / max(scale, 1e-9)
        show = mpp < 0.5
        for color, it in self.marks.items():
            it.setVisible(show)
            if show:
                it.setPen(QPen(QColor(MARK[color]), max(0.15, 0.8 * mpp), Qt.PenStyle.SolidLine,
                               Qt.PenCapStyle.FlatCap))
        if self.cross is not None:
            self.cross.setVisible(mpp < 1.0)


# --------------------------------------------------------------------------- #
# Items
# --------------------------------------------------------------------------- #
class _Pin(QGraphicsItem):
    """A route pin, upright at any zoom or rotation, with an arrow for the driving
    direction. click: where it was put (network x/y), None once the user picked the
    direction; a pin with a click may move to another carriageway when the route
    changes."""
    R = 10

    def __init__(self, kind):
        super().__init__()
        self.kind = kind
        self.number = 0
        self.edge = None
        self.net_xy = (0.0, 0.0)
        self.click = None
        self.heading = None
        self.dir_scene = None
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setZValue(20)

    def boundingRect(self):
        return QRectF(-38, -42, 76, 84)

    def glyph(self):
        return {"start": "S", "end": "E"}.get(self.kind, str(self.number))

    def screen_dir(self):
        """Unit driving direction on screen, or None."""
        if self.dir_scene is None or self.scene() is None or not self.scene().views():
            return None
        t = self.scene().views()[0].transform()
        v = t.map(self.dir_scene) - t.map(QPointF(0, 0))
        n = math.hypot(v.x(), v.y())
        return (v.x() / n, v.y() / n) if n > 1e-12 else None

    def paint(self, p, _opt, _w=None):
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        col = QColor(PIN_COLOR[self.kind])
        R = self.R
        d = self.screen_dir()
        if d is not None:
            ux, uy = d
            tip = QPointF(ux * (R + 10), uy * (R + 10))
            arrow = QPainterPath(tip)
            arrow.lineTo(ux * (R - 3) - uy * 8, uy * (R - 3) + ux * 8)
            arrow.lineTo(ux * (R - 3) + uy * 8, uy * (R - 3) - ux * 8)
            arrow.closeSubpath()
            p.setPen(QPen(QColor("white"), 2.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap,
                          Qt.PenJoinStyle.RoundJoin))
            p.setBrush(col)
            p.drawPath(arrow)
        p.setPen(QPen(QColor("white"), 2.5))
        p.setBrush(col)
        p.drawEllipse(QPointF(0, 0), R, R)
        f = QFont()
        f.setBold(True)
        f.setPointSizeF(9)
        p.setFont(f)
        p.setPen(QColor("white"))
        p.drawText(QRectF(-R, -R, 2 * R, 2 * R), Qt.AlignmentFlag.AlignCenter, self.glyph())
        if self.kind == "via":
            return
        label = "Start" if self.kind == "start" else "End"
        fm = p.fontMetrics()
        w = fm.horizontalAdvance(label)
        below = d is not None and d[1] < -0.6          # the arrow points up: the label goes under
        y = R + 6 + fm.ascent() if below else -R - 6
        path = QPainterPath()
        path.addText(-w / 2, y, f, label)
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

    def set_radius(self, r):
        if r != self.r:
            self.prepareGeometryChange()
            self.r = r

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


def _mix(a, b, t):
    return QColor(round(a.red() + (b.red() - a.red()) * t), round(a.green() + (b.green() - a.green()) * t),
                  round(a.blue() + (b.blue() - a.blue()) * t))


def _chrome(widget):
    """(background, text, border) for controls drawn on the map, from the window theme."""
    pal = widget.palette()
    bg, fg = pal.color(QPalette.ColorRole.Window), pal.color(QPalette.ColorRole.WindowText)
    return bg, fg, _mix(fg, bg, 0.72)


def _chrome_css(widget):
    bg, fg, border = _chrome(widget)
    acc = style.accent(widget)
    on = widget.palette().color(QPalette.ColorRole.HighlightedText)
    return (f"QToolButton{{background:{bg.name()};color:{fg.name()};border:1px solid {border.name()};"
            f"padding:3px 9px}}"
            f"QToolButton:hover{{background:{_mix(bg, fg, 0.12).name()}}}"
            f"QToolButton:checked{{background:{acc.name()};color:{on.name()};border-color:{acc.name()}}}"
            f"QToolButton:disabled{{color:{_mix(fg, bg, 0.55).name()}}}")


class _Compass(QToolButton):
    """North on the map; a click turns the map north up."""

    def __init__(self, view, size=38):
        super().__init__(view)
        self.view = view
        self.setFixedSize(size, size)
        self.setToolTip("North. Click to turn the map north up.")
        self.setCursor(Qt.CursorShape.PointingHandCursor)

    def paintEvent(self, _e):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        bg, fg, border = _chrome(self)
        if self.underMouse():
            bg = _mix(bg, fg, 0.12)
        r = self.width() / 2
        p.setPen(QPen(border, 1))
        p.setBrush(bg)
        p.drawEllipse(QPointF(r, r), r - 1, r - 1)
        p.translate(r, r)
        p.rotate(self.view.angle())
        n = r * 0.62
        north = QPainterPath(QPointF(0, -n))
        north.lineTo(n * 0.36, 0)
        north.lineTo(-n * 0.36, 0)
        north.closeSubpath()
        south = QPainterPath(QPointF(0, n))
        south.lineTo(n * 0.36, 0)
        south.lineTo(-n * 0.36, 0)
        south.closeSubpath()
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(style.bad_color(self))
        p.drawPath(north)
        p.setBrush(_mix(fg, bg, 0.45))
        p.drawPath(south)
        p.end()


# --------------------------------------------------------------------------- #
# The canvas both map views share
# --------------------------------------------------------------------------- #
class _Canvas(QGraphicsView):
    """A map's roads, signals and routes. Scroll zooms around the cursor, drag pans,
    Shift+scroll or right-drag turns the map; the look follows the window theme."""
    activated = Signal()                   # a left click that did not pan

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setScene(QGraphicsScene(self))
        self.setRenderHints(QPainter.RenderHint.Antialiasing | QPainter.RenderHint.SmoothPixmapTransform)
        self.setViewportUpdateMode(QGraphicsView.ViewportUpdateMode.FullViewportUpdate)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.NoAnchor)
        self.setResizeAnchor(QGraphicsView.ViewportAnchor.AnchorViewCenter)
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.setMouseTracking(True)
        self.setContextMenuPolicy(Qt.ContextMenuPolicy.PreventContextMenu)
        self.data = None
        self.route = None
        self.app_edges = None
        self.roads = None
        self.moved_by_user = False
        self._signal_items, self._app_ends, self._route_ends = [], [], []
        self._route_scene = None
        self._drag = None
        self._turn = None
        self._casing = self._route_item(9, 5)
        self._line = self._route_item(5, 6)
        self._app_casing = self._route_item(7, 3.5)
        self._app_line = self._route_item(4, 4, dashed=True)
        self._buttons = []
        self.compass = _Compass(self)
        self.compass.clicked.connect(self.north_up)
        self.setBackgroundBrush(QColor(LOOKS[self.look()]["bg"]))

    @staticmethod
    def _route_item(width, z, dashed=False):
        item = QGraphicsPathItem()
        item.setPen(_pen("white", width, cosmetic=True, dashed=dashed))
        item.setZValue(z)
        return item

    def _button(self, text, tip, fn, w=40, h=32, glyph=False):
        b = QToolButton(self)
        b.setText(text)
        b.setToolTip(tip)
        b.setFixedSize(w, h)
        if glyph:
            f = b.font()
            f.setPointSizeF(f.pointSizeF() + 4)
            f.setBold(True)
            b.setFont(f)
        b.clicked.connect(fn)
        self._buttons.append(b)
        return b

    def restyle_chrome(self):
        css = _chrome_css(self)
        for b in self._buttons:
            b.setStyleSheet(css + "QToolButton{padding:0}")
        self.compass.update()

    def look(self):
        return "dark" if style.is_dark(self) else "light"

    def apply_look(self):
        lk = LOOKS[self.look()]
        self.setBackgroundBrush(QColor(lk["bg"]))
        if self.roads is not None:
            self.roads.restyle(self.look())
            self.roads.rescale(self.scale_now())
        for item, key in ((self._casing, "halo"), (self._line, "route"),
                          (self._app_casing, "halo"), (self._app_line, "app")):
            pen = item.pen()
            pen.setColor(QColor(lk[key]))
            item.setPen(pen)
        self.viewport().update()

    def changeEvent(self, e):
        super().changeEvent(e)
        if e.type() in (QEvent.Type.PaletteChange, QEvent.Type.ApplicationPaletteChange):
            self.restyle_chrome()
            self.apply_look()

    # ------------------------------------------------------------ loading
    def load(self, data):
        sc = self.scene()
        keep = (self._casing, self._line, self._app_casing, self._app_line)
        for it in keep:
            if it.scene() is sc:
                sc.removeItem(it)
        sc.clear()
        self._signal_items, self._app_ends, self._route_ends = [], [], []
        self.route = None
        self._route_scene = None
        self.data = data
        pad = max(data.hi - data.lo) * 3 + 2000
        sc.setSceneRect(QRectF(data.to_scene(data.lo[0] - pad, data.hi[1] + pad),
                               data.to_scene(data.hi[0] + pad, data.lo[1] - pad)))
        self.roads = _Roads(data, sc)
        for X, Y in data.signals_disp():
            dot = _Dot()
            dot.setPos(data.to_scene(X, Y))
            sc.addItem(dot)
            self._signal_items.append(dot)
        for it in keep:
            sc.addItem(it)
        self.apply_look()
        self.set_app_route(self.app_edges)
        self._draw_route()
        self.fit()

    # ------------------------------------------------------------ routes
    def set_app_route(self, edges):
        """Draw the app's own route (edge ids; unknown ones skipped), dashed."""
        self.app_edges = list(edges) if edges else None
        path = QPainterPath()
        runs = self.data.edge_runs(self.app_edges) if self.data is not None and self.app_edges else []
        for run in runs:
            _polyline(path, self.data, run)
        self._app_casing.setPath(path)
        self._app_line.setPath(path)
        for it in self._app_ends:
            if it.scene() is not None:
                self.scene().removeItem(it)
        self._app_ends = self._end_dots(runs[0][0], runs[-1][-1], "The app's route") if runs else []
        self._show_ends()

    def _end_dots(self, first, last, what):
        dots = []
        for (X, Y), kind in ((last, "end"), (first, "start")):
            dot = _Dot(PIN_COLOR[kind], 5)
            dot.setZValue(9)
            dot.setToolTip(f"{what} {'starts' if kind == 'start' else 'ends'} here")
            dot.setPos(self.data.to_scene(X, Y))
            self.scene().addItem(dot)
            dots.append(dot)
        return dots

    def app_route_shown(self):
        return not self._app_line.path().isEmpty()

    def set_route(self, route):
        self.route = route
        self._draw_route()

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
        for it in self._route_ends:
            if it.scene() is not None:
                self.scene().removeItem(it)
        self._route_ends = self._end_dots(disp[0], disp[-1], "Your route") if self._route_scene is not None else []
        self._show_ends()

    def _show_ends(self):
        custom = self._route_scene is not None
        for it in self._app_ends:
            it.setVisible(not custom and self._app_ends_wanted())
        for it in self._route_ends:
            it.setVisible(self._route_ends_wanted())

    def _app_ends_wanted(self):
        return True

    def _route_ends_wanted(self):
        return True

    # ------------------------------------------------------------ view
    def scale_now(self):
        """Screen pixels per scene metre (rotation-free)."""
        t = self.transform()
        return math.hypot(t.m11(), t.m12())

    def angle(self):
        """The map's turn on screen, degrees clockwise (0 = north up)."""
        t = self.transform()
        return math.degrees(math.atan2(t.m12(), t.m11()))

    def metres_per_pixel(self):
        """Ground metres per screen pixel at the view centre."""
        s = self.scale_now()
        return (1.0 / s) / (self.data.k if self.data else 1.0) if s else 1.0

    def fit(self):
        if self.data is None:
            return
        d = self.data
        r = QRectF(d.to_scene(d.lo[0], d.hi[1]), d.to_scene(d.hi[0], d.lo[1]))
        m = max(r.width(), r.height()) * 0.05
        self.fitInView(r.adjusted(-m, -m, m, m), Qt.AspectRatioMode.KeepAspectRatio)
        self.moved_by_user = False
        self._view_changed()

    def _keep(self, anchor, before):
        """Shift the view so scene point `before` is back under viewport point `anchor`."""
        d = self.mapToScene(anchor) - before
        self.translate(d.x(), d.y())

    def zoom_by(self, f, anchor=None):
        anchor = anchor if anchor is not None else self.viewport().rect().center()
        before = self.mapToScene(anchor)
        if not 1e-3 < self.scale_now() * f < 400:
            return
        self.scale(f, f)
        self._keep(anchor, before)
        self.moved_by_user = True
        self._view_changed()

    def rotate_by(self, deg, anchor=None):
        anchor = anchor if anchor is not None else self.viewport().rect().center()
        before = self.mapToScene(anchor)
        self.rotate(deg)
        self._keep(anchor, before)
        self.moved_by_user = True
        self._view_changed()

    def set_angle(self, deg):
        self.rotate_by(deg - self.angle())

    def north_up(self):
        self.set_angle(0.0)

    def pan(self, frm, to):
        d = self.mapToScene(to) - self.mapToScene(frm)
        self.translate(d.x(), d.y())
        self.moved_by_user = True
        self._view_changed()

    def _view_changed(self):
        if self.roads is not None:
            self.roads.rescale(self.scale_now())
        mpp = 1.0 / max(self.scale_now(), 1e-9)
        r = 4.5 if mpp < 1.5 else 3.5 if mpp < 4 else 2.6     # signals stay small on a zoomed-out map
        for dot in self._signal_items:
            dot.set_radius(r)
        self.compass.update()
        self.viewport().update()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self.data is not None and not self.moved_by_user:
            self.fit()
        self.place_overlays()

    def place_overlays(self):
        pass

    # ------------------------------------------------------------ mouse
    def wheelEvent(self, e):
        delta = e.angleDelta().y() or e.angleDelta().x() or e.pixelDelta().y()
        if delta:
            if e.modifiers() & Qt.KeyboardModifier.ShiftModifier:
                self.rotate_by(delta / 120 * 10)
            else:
                self.zoom_by(math.pow(1.0015, delta), e.position().toPoint())
        e.accept()

    def mousePressEvent(self, e):
        pos = e.position().toPoint()
        if e.button() == Qt.MouseButton.RightButton:
            self._turn = {"pos": pos, "last": pos, "moved": False, "global": e.globalPosition().toPoint()}
        elif e.button() == Qt.MouseButton.LeftButton:
            self._drag = {"pos": pos, "moved": False}
        else:
            return super().mousePressEvent(e)
        e.accept()

    def mouseMoveEvent(self, e):
        pos = e.position().toPoint()
        if self._turn is not None:
            self._turn_to(pos)
        elif self._drag is not None:
            d = self._drag
            if not d["moved"] and (pos - d["pos"]).manhattanLength() > 3:
                d["moved"] = True
                self.viewport().setCursor(Qt.CursorShape.ClosedHandCursor)
            if d["moved"]:
                self.pan(d["pos"], pos)
                d["pos"] = pos
        else:
            return super().mouseMoveEvent(e)
        e.accept()

    def mouseReleaseEvent(self, e):
        if e.button() == Qt.MouseButton.RightButton and self._turn is not None:
            t, self._turn = self._turn, None
            if not t["moved"]:
                self.right_click(t["pos"], t["global"])
        elif e.button() == Qt.MouseButton.LeftButton and self._drag is not None:
            d, self._drag = self._drag, None
            self.viewport().unsetCursor()
            if not d["moved"]:
                self.activated.emit()
        else:
            return super().mouseReleaseEvent(e)
        e.accept()

    def mouseDoubleClickEvent(self, e):
        e.accept()

    def _turn_to(self, pos):
        t = self._turn
        if not t["moved"] and (pos - t["pos"]).manhattanLength() > 4:
            t["moved"] = True
        if not t["moved"]:
            return
        c = QPointF(self.viewport().rect().center())
        a0 = math.atan2(t["last"].y() - c.y(), t["last"].x() - c.x())
        a1 = math.atan2(pos.y() - c.y(), pos.x() - c.x())
        step = (math.degrees(a1 - a0) + 180) % 360 - 180
        self.rotate_by(step)
        t["last"] = pos

    def right_click(self, pos, global_pos):
        pass

    # ------------------------------------------------------------ painting
    def draw_scale(self, p, x, y):
        """A scale bar whose left end is at (x, y), in viewport pixels."""
        mpp = self.metres_per_pixel()
        bar_m = next((m for m in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000)
                      if m / mpp >= 70), 10000)
        px = bar_m / mpp
        if LOOKS[self.look()]["dark_map"]:
            fg, halo = QColor("white"), QColor(0, 0, 0, 170)
        else:
            fg, halo = QColor("#1F2937"), QColor(255, 255, 255, 210)
        p.setPen(QPen(halo, 6))
        p.drawLine(QPointF(x, y), QPointF(x + px, y))
        p.setPen(QPen(fg, 3))
        p.drawLine(QPointF(x, y), QPointF(x + px, y))
        label = f"{bar_m // 1000} km" if bar_m >= 1000 else f"{bar_m} m"
        path = QPainterPath()
        path.addText(x, y - 8, p.font(), label)
        p.setPen(QPen(halo, 3))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(path)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(fg)
        p.drawPath(path)


# --------------------------------------------------------------------------- #
# The map window's view
# --------------------------------------------------------------------------- #
class MapView(_Canvas):
    """The map window's view. mode 'track' | 'route'.

    In route mode the first click places the start, the next the end; after that a
    drag on the route line adds a stop there, and a right-click offers the rest. A
    click needs only to be near a road: each pin goes to whichever carriageway or
    direction of the clicked road gives the shortest route, shown by its arrow."""
    routeChanged = Signal(object)          # EgoRoute, or None when it has no route
    message = Signal(str)                  # a problem to show ('' clears it)
    underlayChanged = Signal(str)
    CLICK_PX = 24                          # how near a road a click must be, in pixels

    def __init__(self, parent=None):
        super().__init__(parent)
        self.mode = "track"
        self.underlay = "none"
        self.tool = None                   # 'via' while "Add stop" waits for its click
        self.hint = ""
        self.pins = []
        self._undo = []
        self._tile_items = {}
        self._bridge = _TileBridge()
        self._bridge.ready.connect(self._tile_ready)
        self._cache = tiles.TileCache(lambda *a: self._bridge.ready.emit(*a))
        self._tile_timer = QTimer(self, singleShot=True, interval=90)
        self._tile_timer.timeout.connect(self._update_tiles)
        self._live = QTimer(self, singleShot=True, interval=60)
        self._live.timeout.connect(lambda: self._reroute(quiet=True))
        self._zin = self._button("+", "Zoom in", lambda: self.zoom_by(1.6), glyph=True)
        self._zout = self._button("−", "Zoom out", lambda: self.zoom_by(1 / 1.6), glyph=True)
        self._fit_btn = self._button("Fit", "Show the whole map", self.fit)
        self._rot_l = self._button("↺", "Turn the map left (Shift+scroll or right-drag also turns it)",
                                   lambda: self.rotate_by(-15), glyph=True)
        self._rot_r = self._button("↻", "Turn the map right", lambda: self.rotate_by(15), glyph=True)
        self._btn_w = max(40, self._fit_btn.sizeHint().width())
        for b in self._buttons:
            b.setFixedSize(self._btn_w, 32)
        self.compass.setFixedSize(self._btn_w, self._btn_w)
        self._under_box = QWidget(self)
        ul = QHBoxLayout(self._under_box)
        ul.setContentsMargins(0, 0, 0, 0)
        ul.setSpacing(0)
        self._under_group = QButtonGroup(self)
        for key, text in UNDERLAYS:
            b = QToolButton(checkable=True, text=text)
            b.setProperty("under", key)
            b.setChecked(key == "none")
            self._under_group.addButton(b)
            ul.addWidget(b)
        self._under_group.buttonClicked.connect(lambda b: self.set_underlay(b.property("under")))
        self.legend = _Legend(self)
        self.restyle_chrome()

    def restyle_chrome(self):
        super().restyle_chrome()
        css = _chrome_css(self)
        for b in self._under_group.buttons():
            b.setStyleSheet(css)
        self.legend.restyle(LOOKS[self.look()])

    def look(self):
        return self.underlay if getattr(self, "underlay", "none") != "none" else super().look()

    def apply_look(self):
        super().apply_look()
        if hasattr(self, "legend"):
            self.legend.restyle(LOOKS[self.look()])

    # ------------------------------------------------------------ loading
    def load(self, data):
        self._tile_items.clear()
        self.pins = []
        self._undo = []
        super().load(data)
        for b in self._under_group.buttons():
            geo_ok = b.property("under") == "none" or data.geo
            b.setEnabled(geo_ok)
            b.setToolTip("" if geo_ok else "This map is not geo-referenced (or pyproj is missing), "
                                           "so no street map or satellite image can be lined up.")
        self.set_underlay(self.underlay if data.geo else "none")
        self.set_mode(self.mode)

    # ------------------------------------------------------------ public
    def set_mode(self, mode):
        self.mode = mode
        for p in self.pins:
            p.setVisible(mode == "route")
        if mode != "route":
            self.tool = None
        self._show_ends()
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
        for it in self._tile_items.values():
            it.setVisible(name != "none" and it.data(0) == name)
        self.apply_look()
        self._cache.cancel_all()
        self._tile_timer.start()
        self.underlayChanged.emit(name)
        return True

    def _app_ends_wanted(self):
        return not self.pins

    def _route_ends_wanted(self):
        return self.mode != "route"

    def set_route(self, route):
        """Show `route` (EgoRoute or None) and take its pins for editing."""
        self._set_pins(route.pins if route is not None else [])
        super().set_route(route)

    def _ordered(self):
        return ([p for p in self.pins if p.kind == "start"] + [p for p in self.pins if p.kind == "via"]
                + [p for p in self.pins if p.kind == "end"])

    def pin_dicts(self):
        """The pins in driving order: start, stops, end. A pin still free to change
        carriageway carries its click as cx, cy."""
        out = []
        for p in self._ordered():
            d = {"kind": p.kind, "edge": p.edge, "x": round(p.net_xy[0], 2), "y": round(p.net_xy[1], 2)}
            if p.click is not None:
                d["cx"], d["cy"] = round(p.click[0], 2), round(p.click[1], 2)
            out.append(d)
        return out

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
        """Click the middle of `edge` at fraction `frac` of its length to place a pin."""
        x, y = self.data.network.point_along(edge, frac)
        self._place(kind, self.data.to_scene(*self.data.net_to_disp(x, y)))

    def click_radius(self):
        """Metres around a click in which roads count as clicked."""
        return min(150.0, max(25.0, self.CLICK_PX * self.metres_per_pixel()))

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

    def opposite(self, pin):
        """The other direction of the road under `pin` (a candidate dict), or None."""
        net = self.data.network
        return net.opposite(net.project(pin.edge, *pin.net_xy), max(30.0, self.click_radius()))

    def flip_pin(self, pin):
        """Drive the other way at `pin`; it then keeps that direction. False on a one-way road."""
        opp = self.opposite(pin)
        if opp is None:
            return False
        self._push_undo()
        pin.click = None
        self._move_pin(pin, opp["edge"], (opp["x"], opp["y"]))
        self._reroute()
        return True

    def _view_changed(self):
        super()._view_changed()
        if hasattr(self, "_tile_timer"):
            self._tile_timer.start()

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
                click = (d["cx"], d["cy"]) if d.get("cx") is not None else None
                self._add_pin(d["kind"], d.get("edge"), (d["x"], d["y"]), click=click)
        self._number()

    def _add_pin(self, kind, edge, net_xy, index=None, click=None):
        pin = _Pin(kind)
        pin.click = click
        pin.setVisible(self.mode == "route")
        self.scene().addItem(pin)
        self._move_pin(pin, edge, net_xy)
        self.pins.insert(len(self.pins) if index is None else index, pin)
        self._number()
        return pin

    def _move_pin(self, pin, edge, net_xy):
        pin.edge, pin.net_xy = edge, (float(net_xy[0]), float(net_xy[1]))
        pin.setPos(self.data.to_scene(*self.data.net_to_disp(*pin.net_xy)))
        net = self.data.network
        pin.heading = pin.dir_scene = None
        if net is not None and edge in net.edges:
            k = net.project(edge, *pin.net_xy)
            pin.heading = (k["hx"], k["hy"])
            x, y = pin.net_xy
            a = self.data.to_scene(*self.data.net_to_disp(x, y))
            b = self.data.to_scene(*self.data.net_to_disp(x + k["hx"] * 5, y + k["hy"] * 5))
            v = b - a
            n = math.hypot(v.x(), v.y())
            pin.dir_scene = QPointF(v.x() / n, v.y() / n) if n > 1e-12 else None
        pin.update()

    def _drop(self, pin):
        if pin in self.pins:
            self.scene().removeItem(pin)
            self.pins.remove(pin)
        self._number()

    def _number(self):
        for i, p in enumerate([p for p in self.pins if p.kind == "via"], 1):
            p.number = i
            p.update()
        self._show_ends()

    def _net_at(self, scene_pt):
        X, Y = self.data.from_scene(scene_pt)
        return self.data.disp_to_net(X, Y)

    def _nearest(self, scene_pt):
        """(nearest candidate dict, click network x/y) for a click, or (None, xy)."""
        net = self.data.network if self.data else None
        if net is None:
            return None, None
        x, y = self._net_at(scene_pt)
        cands = net.candidates(x, y, self.click_radius())
        return (cands[0] if cands else None), (x, y)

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
        chain = self._ordered()
        pts = [(q.pos().x(), q.pos().y()) for q in chain]
        x, y = scene_pt.x(), scene_pt.y()
        best = min(range(1, len(pts)), key=lambda i: math.dist(pts[i - 1], (x, y)) + math.dist((x, y), pts[i])
                   - math.dist(pts[i - 1], pts[i]))
        ref = chain[best]
        return self.pins.index(ref) if ref.kind == "via" else self.pins.index(vias[-1]) + 1

    def _place(self, kind, scene_pt, push=True):
        k, click = self._nearest(scene_pt)
        if k is None:
            return None
        if push:
            self._push_undo()
        if kind in ("start", "end"):
            for p in [p for p in self.pins if p.kind == kind]:
                self._drop(p)
            pin = self._add_pin(kind, k["edge"], (k["x"], k["y"]), click=click)
        else:
            pin = self._add_pin("via", k["edge"], (k["x"], k["y"]), self._via_slot(scene_pt), click=click)
            self.tool = None
        self._reroute()
        return pin

    def _resolve_pins(self):
        """Move the free pins to the carriageways that route best; False if none routes."""
        net = self.data.network if self.data else None
        if net is None or not self.pins:
            return True
        resolved, ok = net.resolve(self.pin_dicts(), self.click_radius())
        for pin, d in zip(self._ordered(), resolved):
            if (d["edge"], d["x"], d["y"]) != (pin.edge, round(pin.net_xy[0], 2), round(pin.net_xy[1], 2)):
                self._move_pin(pin, d["edge"], (d["x"], d["y"]))
        return ok

    def _reroute(self, quiet=False):
        net = self.data.network if self.data else None
        ok = self._resolve_pins()
        if net is None:
            self.route = None
            self.message.emit("This map has no SUMO network here, so no route can be drawn on it.")
        elif not (self.has("start") and self.has("end")):
            self.route = None
            self.message.emit("")
        else:
            try:
                if not ok:
                    raise routing.RouteError("no combination routes")
                self.route = net.make_route(self.data.name, self.pin_dicts())
                self.message.emit("")
            except routing.RouteError:
                self.route = None
                self.message.emit("No drivable path through those points, in either direction of "
                                  "any road there. Move a pin, or press Undo.")
        self._draw_route()
        if not quiet:
            self.routeChanged.emit(self.route)
        self._update_cursor(None)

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
        return dist is not None and dist * self.scale_now() <= px

    # ------------------------------------------------------------ events
    def _update_cursor(self, pos):
        C = Qt.CursorShape
        if self._drag is not None and self._drag.get("moved"):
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

    def mousePressEvent(self, e):
        if e.button() != Qt.MouseButton.LeftButton:
            return super().mousePressEvent(e)
        pos = e.position().toPoint()
        pin = self._pin_at(pos) if self.mode == "route" else None
        line = (pin is None and self.mode == "route" and self.next_action() is None
                and self._near_route(self.mapToScene(pos)))
        self._drag = {"pos": pos, "pin": pin, "line": line, "moved": False, "pushed": False}
        self._update_cursor(pos)
        e.accept()

    def mouseMoveEvent(self, e):
        pos = e.position().toPoint()
        d = self._drag
        if self._turn is not None or d is None:
            if d is None and self._turn is None:
                self._update_cursor(pos)
            return super().mouseMoveEvent(e)
        delta = pos - d["pos"]
        if not d["moved"] and abs(delta.x()) + abs(delta.y()) > 3:
            d["moved"] = True
            if d["pin"] is not None or d["line"]:
                self._push_undo()
                d["pushed"] = True
            if d["line"]:
                k, click = self._nearest(self.mapToScene(d["pos"]))
                if k is not None:
                    d["pin"] = self._add_pin("via", k["edge"], (k["x"], k["y"]),
                                             self._via_slot(self.mapToScene(d["pos"])), click=click)
        if not d["moved"]:
            return
        if d["pin"] is not None:
            k, click = self._nearest(self.mapToScene(pos))
            if k is not None:
                d["pin"].click = click
                self._move_pin(d["pin"], k["edge"], (k["x"], k["y"]))
                self._resolve_pins()
                self._live.start()
        elif not d["line"]:
            self.pan(d["pos"], pos)
            d["pos"] = pos
        self._update_cursor(pos)
        e.accept()

    def mouseReleaseEvent(self, e):
        if e.button() != Qt.MouseButton.LeftButton:
            return super().mouseReleaseEvent(e)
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

    def mouseDoubleClickEvent(self, e):
        e.accept()

    def right_click(self, pos, global_pos):
        if self.mode == "route" and self.data is not None and self.data.network is not None:
            self._context_menu(pos, global_pos)

    def _context_menu(self, pos, global_pos):
        pin = self._pin_at(pos)
        scene_pt = self.mapToScene(pos)
        menu = QMenu(self)

        def act(text, fn, ok=True, tip=""):
            a = QAction(text, menu)
            a.setEnabled(ok)
            a.setToolTip(tip)
            a.triggered.connect(fn)
            menu.addAction(a)
        if pin is not None:
            name = {"start": "the start", "end": "the end"}.get(pin.kind, f"stop {pin.number}")
            two_way = self.opposite(pin) is not None
            act("Drive the other way here" if two_way else "Drive the other way here (one-way road)",
                lambda: self.flip_pin(pin), two_way)
            act(f"Remove {name}", lambda: self.remove_pin(pin))
            menu.addSeparator()
        both = self.has("start") and self.has("end")
        act("Start the route here", lambda: self._place("start", scene_pt))
        act("End the route here", lambda: self._place("end", scene_pt))
        act("Add a stop here", lambda: self._place("via", scene_pt), both, "Place the start and the end first.")
        menu.addSeparator()
        act("Undo", self.undo, self.can_undo())
        menu.setToolTipsVisible(True)
        menu.exec(global_pos)

    def _pin_at(self, pos):
        for it in self.items(pos):
            if isinstance(it, _Pin):
                return it
        return None

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._tile_timer.start()

    def place_overlays(self):
        w, h = self.viewport().width(), self.viewport().height()
        x = w - self._btn_w - 12
        y = h - 40                         # clear of the attribution line
        for b, space in ((self._zout, 4), (self._zin, 12), (self._fit_btn, 12), (self._rot_r, 4),
                         (self._rot_l, 8), (self.compass, 0)):
            y -= b.height()
            b.move(x, y)
            y -= space
        self._under_box.adjustSize()
        self._under_box.move(w - self._under_box.width() - 10, 10)
        self.legend.adjustSize()
        self.legend.move(12, h - 52 - self.legend.height())

    def drawForeground(self, p, rect):
        if self.data is None:
            return
        p.save()
        p.resetTransform()
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        h, vw = self.viewport().height(), self.viewport().width()
        f = QFont(self.font())
        p.setFont(f)
        fm = p.fontMetrics()
        self.draw_scale(p, 14, h - 18)
        att = {"none": f"Roads: {os.path.basename(self.data.roads.path)}" if self.data.roads else "Roads: SUMO network",
               "osm": tiles.SOURCES["osm"]["attribution"],
               "sat": tiles.SOURCES["sat"]["attribution"]}[self.underlay]
        att = fm.elidedText(att, Qt.TextElideMode.ElideMiddle, max(60, int(vw * 0.45)))
        bg, fg, _border = _chrome(self)
        w = fm.horizontalAdvance(att) + 12
        bg.setAlpha(215)
        p.fillRect(QRectF(vw - w - 4, h - fm.height() - 6, w, fm.height() + 4), bg)
        p.setPen(_mix(fg, bg, 0.3))
        p.drawText(QPointF(vw - w + 2, h - 6 - fm.descent()), att)
        if self.hint and self.mode == "route":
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
        z = tiles.zoom_for(1.0 / max(self.scale_now(), 1e-9), self.underlay)
        want = tiles.tiles_for(X0, Y0, X1, Y1, z)
        if len(want) > 160:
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
        item.setOpacity(LOOKS[source].get("tiles", 1.0))
        self.scene().addItem(item)
        self._tile_items[key] = item

    def _prune(self, z, want):
        keep = {(self.underlay, z, tx, ty) for tx, ty in want}
        if len(self._tile_items) < 250:
            return
        for key in list(self._tile_items):
            if key not in keep and (key[0] != self.underlay or abs(key[1] - z) > 1):
                self.scene().removeItem(self._tile_items.pop(key))


# --------------------------------------------------------------------------- #
# The Run tab's live map
# --------------------------------------------------------------------------- #
class _PreviewCanvas(_Canvas):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._rot_l = self._button("↺", "Turn the map left", lambda: self.rotate_by(-15), 30, 26, glyph=True)
        self._rot_r = self._button("↻", "Turn the map right", lambda: self.rotate_by(15), 30, 26, glyph=True)
        self._fit_btn = self._button("Fit", "Show the whole map, north up", self.fit_north, 30, 26)
        self.compass.setFixedSize(30, 30)
        self.legend = _Legend(self, compact=True)
        self.setToolTip(NAV_TIP + " Double-click opens the map window.")
        self.restyle_chrome()

    def restyle_chrome(self):
        super().restyle_chrome()
        self.legend.restyle(LOOKS[self.look()])

    def apply_look(self):
        super().apply_look()
        if hasattr(self, "legend"):
            self.legend.restyle(LOOKS[self.look()])

    def fit_north(self):
        self.resetTransform()
        self.fit()

    def show_legend(self):
        sig = self.data is not None and len(self.data.signals_disp()) > 0
        self.legend.show_row("custom", self.route is not None and self._route_scene is not None)
        self.legend.show_row("app", self.app_route_shown())
        self.legend.show_row("signal", sig)
        self.legend.setVisible(self.legend.any_shown())
        self.place_overlays()

    def place_overlays(self):
        w, h = self.viewport().width(), self.viewport().height()
        x = w - 30 - 8
        self.compass.move(x, 8)
        for i, b in enumerate((self._rot_l, self._rot_r, self._fit_btn)):
            b.move(x, 44 + i * 30)
        self.legend.adjustSize()
        self.legend.move(8, h - 8 - self.legend.height())


class MapPreview(QWidget):
    """A small, read-only live map for the Run tab's track card: the roads, signals, the
    app's own route (dashed) and the custom route, with start and end markers.

    Scroll zooms, drag pans, Shift+scroll or right-drag turns the map; the compass turns
    it north up, the corner buttons turn it or fit it. A click (on the map or on a message
    shown instead of it) emits openRequested.
    Items are built once per MapData; set_map() with the same data only redraws routes."""
    openRequested = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.canvas = _PreviewCanvas(self)
        self.canvas.activated.connect(self.openRequested)
        self.msg = QLabel()
        self.msg.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.msg.setWordWrap(True)
        self.msg.setMargin(16)
        self.stack = QStackedLayout(self)
        self.stack.setContentsMargins(0, 0, 0, 0)
        self.stack.addWidget(self.canvas)
        self.stack.addWidget(self.msg)
        self.setMinimumSize(240, 150)
        self._restyle_msg()
        self.set_message("")

    def sizeHint(self):
        return QSize(520, 260)

    def _restyle_msg(self):
        bg = QColor(LOOKS[self.canvas.look()]["bg"])
        self.msg.setStyleSheet(f"QLabel{{background:{bg.name()};color:{style.muted(self).name()}}}")

    def changeEvent(self, e):
        super().changeEvent(e)
        if e.type() in (QEvent.Type.PaletteChange, QEvent.Type.ApplicationPaletteChange):
            self._restyle_msg()

    def set_map(self, data, route=None, app_route=None):
        """Show `data` (a MapData) with the custom `route` (EgoRoute or None) and the app's
        own `app_route` (edge ids or None). The view is kept while the map stays the same."""
        c = self.canvas
        if data is not c.data:
            c.app_edges = list(app_route) if app_route else None
            c.load(data)
            c.resetTransform()
            c.fit()
        elif (list(app_route) if app_route else None) != c.app_edges:
            c.set_app_route(app_route)
        c.set_route(route if route is not None and data.network is not None else None)
        c.show_legend()
        self.stack.setCurrentWidget(c)

    def set_message(self, text):
        """Show `text` instead of the map (loading, no road files, ...)."""
        self.msg.setText(text)
        self.stack.setCurrentWidget(self.msg)

    def message(self):
        return self.msg.text() if self.stack.currentWidget() is self.msg else ""

    def mouseReleaseEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton and self.stack.currentWidget() is self.msg:
            self.openRequested.emit()
        super().mouseReleaseEvent(e)

    def has_map(self):
        return self.stack.currentWidget() is self.canvas and self.canvas.data is not None

    def fit(self):
        self.canvas.fit()


def _scene_poly(data, pts):
    a = np.asarray(pts, dtype=float)
    xs, ys = (a[:, 0] - data.origin[0]).tolist(), (data.origin[1] - a[:, 1]).tolist()
    return QPolygonF([QPointF(x, y) for x, y in zip(xs, ys)])


def _polygon(path, data, pts):
    path.addPolygon(_scene_poly(data, pts))
    path.closeSubpath()


def _polyline(path, data, pts):
    path.addPolygon(_scene_poly(data, pts))


# --------------------------------------------------------------------------- #
# Small widgets
# --------------------------------------------------------------------------- #
def _line_icon(color, dashed=False, dot=False, w=28, h=14, halo="white"):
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
        p.setPen(QPen(QColor(halo), 7, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        p.drawLine(QPointF(3, h / 2), QPointF(w - 3, h / 2))
        pen = QPen(QColor(color), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap if dashed else Qt.PenCapStyle.RoundCap)
        if dashed:
            pen.setDashPattern([2.0, 1.4])
        p.setPen(pen)
        p.drawLine(QPointF(3, h / 2), QPointF(w - 3, h / 2))
    p.end()
    return pm


class _Legend(QWidget):
    """What the lines on the map are. compact: one row, short words."""

    def __init__(self, parent=None, compact=False):
        super().__init__(parent)
        self.setObjectName("legend")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.grid = QGridLayout(self)
        self.grid.setContentsMargins(8, 4 if compact else 5, 10, 4 if compact else 5)
        self.grid.setHorizontalSpacing(6 if compact else 8)
        self.grid.setVerticalSpacing(2)
        self.compact = compact
        self.rows = {}
        self.shown = {}
        rows = (("custom", "Your route", False, False),
                ("app", "App's route" if compact else "The app's own route", True, False),
                ("signal", "Signal" if compact else "Traffic signal", False, True))
        for i, (key, text, dashed, dot) in enumerate(rows):
            icon, lab = QLabel(), QLabel(text)
            if compact:
                self.grid.addWidget(icon, 0, 2 * i)
                self.grid.addWidget(lab, 0, 2 * i + 1)
            else:
                lab.setWordWrap(True)
                self.grid.addWidget(icon, i, 0)
                self.grid.addWidget(lab, i, 1)
            self.rows[key] = (icon, lab, dashed, dot)
            self.shown[key] = True
        if not compact:
            self.grid.setColumnStretch(1, 1)
        self.restyle(LOOKS["light"])

    def restyle(self, lk):
        bg, fg, border = _chrome(self)
        self.setStyleSheet(f"QWidget#legend{{background:rgba({bg.red()},{bg.green()},{bg.blue()},228);"
                           f"border:1px solid {border.name()};border-radius:6px}}"
                           f"QLabel{{color:{fg.name()};background:transparent}}")
        colors = {"custom": lk["route"], "app": lk["app"], "signal": SIGNAL_COLOR}
        for key, (icon, _lab, dashed, dot) in self.rows.items():
            icon.setPixmap(_line_icon(colors[key], dashed, dot, w=24 if self.compact else 28, halo=lk["halo"]))

    def show_row(self, key, on):
        self.shown[key] = bool(on)
        for w in self.rows[key][:2]:
            w.setVisible(on)

    def any_shown(self):
        return any(self.shown.values())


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
        rl.addWidget(style.help_label("A click near a road is enough: each pin takes the direction "
                                      "that makes the shortest route, shown by its arrow. Drag a pin "
                                      "to move it; right-click it to drive the other way."))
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
        same = (info.get("title") or info.get("name")) == info.get("name")
        lines = [x for x in (where, " · ".join(facts), "" if same else f"Map name: {info.get('name')}") if x]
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
                w.hide()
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
            way = f", heading {routing.heading_word(*pin.heading)}" if pin.heading else ""
            tip = f"{name}: {road}{way}\nedge {pin.edge}"
            if net is not None and self.view.opposite(pin) is not None:
                tip += "\nRight-click the pin to drive the other way."
            lab = _elide_label(f"<b>{name}</b>  {road}{style.note(way, self)}", tip)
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
        for typ, pts in data.lanes:
            if typ in DRIVE_TYPES and len(pts) >= 3:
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
