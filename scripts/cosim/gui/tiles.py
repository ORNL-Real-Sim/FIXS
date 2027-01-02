"""
gui/tiles.py - web map tiles (OpenStreetMap, satellite) with an on-disk cache. No toolkit.

The map view's underlay. Tiles are fetched on worker threads, at most two at a time,
with an identifying User-Agent, and kept under ~/.fixs/tiles/<source>/<z>/<x>/<y> for
a month, so a map once viewed works offline and the tile servers are asked once.
"""
import math
import os
import queue
import threading
import time
import urllib.request

R = 6378137.0
HALF = math.pi * R
MAX_AGE_S = 30 * 24 * 3600
USER_AGENT = "FIXS/1.0 (+https://github.com/ORNL-Real-Sim/FIXS)"

SOURCES = {
    "osm": {"url": "https://tile.openstreetmap.org/{z}/{x}/{y}.png", "max_zoom": 19, "parallel": 2,
            "attribution": "© OpenStreetMap contributors"},
    "sat": {"url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/"
                   "MapServer/tile/{z}/{y}/{x}", "max_zoom": 19, "parallel": 4,
            "attribution": "Imagery © Esri, Maxar, Earthstar Geographics"},
}


def tiles_dir():
    return os.environ.get("FIXS_TILE_CACHE") or os.path.join(os.path.expanduser("~"), ".fixs", "tiles")


def merc(lon, lat):
    """Web Mercator metres of (lon, lat)."""
    return R * math.radians(lon), R * math.log(math.tan(math.pi / 4 + math.radians(lat) / 2))


def tile_size_m(z):
    return 2 * HALF / (2 ** z)


def tile_bounds(z, x, y):
    """(x0, y0, x1, y1) of a tile in Web Mercator metres, y up."""
    s = tile_size_m(z)
    return x * s - HALF, HALF - (y + 1) * s, (x + 1) * s - HALF, HALF - y * s


def tiles_for(x0, y0, x1, y1, z):
    """(x, y) of the tiles covering a Web Mercator box at zoom z."""
    s, n = tile_size_m(z), 2 ** z
    tx0, tx1 = int((x0 + HALF) // s), int((x1 + HALF) // s)
    ty0, ty1 = int((HALF - y1) // s), int((HALF - y0) // s)
    return [(tx, ty) for tx in range(max(0, tx0), min(n - 1, tx1) + 1)
            for ty in range(max(0, ty0), min(n - 1, ty1) + 1)]


def zoom_for(metres_per_pixel, source):
    """The tile zoom whose resolution best matches the view (256 px tiles)."""
    z = math.log2(2 * HALF / (256 * max(metres_per_pixel, 1e-6)))
    return max(1, min(SOURCES[source]["max_zoom"], int(round(z))))


class TileCache:
    """get(source, z, x, y) -> bytes or None now; a miss is fetched in the background and
    `on_ready(source, z, x, y, data)` is called from a worker thread when it arrives."""

    def __init__(self, on_ready, workers=4):
        self.on_ready = on_ready
        # OSM's tile policy allows two connections per client
        self._slots = {k: threading.Semaphore(v.get("parallel", 2)) for k, v in SOURCES.items()}
        self._q = queue.Queue()
        self._pending = set()
        self._failed = {}
        self._lock = threading.Lock()
        for i in range(workers):
            threading.Thread(target=self._work, name=f"fixs-tiles-{i}", daemon=True).start()

    @staticmethod
    def path(source, z, x, y):
        return os.path.join(tiles_dir(), source, str(z), str(x), f"{y}.img")

    def get(self, source, z, x, y):
        p = self.path(source, z, x, y)
        fresh = os.path.isfile(p) and time.time() - os.path.getmtime(p) < MAX_AGE_S
        if os.path.isfile(p):
            try:
                with open(p, "rb") as f:
                    data = f.read()
            except OSError:
                data = None
            if data and fresh:
                return data
        else:
            data = None
        self.request(source, z, x, y)
        return data

    def request(self, source, z, x, y):
        key = (source, z, x, y)
        with self._lock:
            if key in self._pending or time.time() - self._failed.get(key, 0) < 60:
                return
            self._pending.add(key)
        self._q.put(key)

    def cancel_all(self):
        """Drop queued requests (the view moved on); in-flight ones still land."""
        try:
            while True:
                key = self._q.get_nowait()
                with self._lock:
                    self._pending.discard(key)
        except queue.Empty:
            pass

    def _work(self):
        while True:
            key = self._q.get()
            source, z, x, y = key
            data = None
            self._slots[source].acquire()
            try:
                url = SOURCES[source]["url"].format(z=z, x=x, y=y)
                req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
                with urllib.request.urlopen(req, timeout=20) as r:
                    data = r.read()
                p = self.path(source, z, x, y)
                os.makedirs(os.path.dirname(p), exist_ok=True)
                with open(p + ".tmp", "wb") as f:
                    f.write(data)
                os.replace(p + ".tmp", p)
            except Exception:
                with self._lock:
                    self._failed[key] = time.time()
            finally:
                self._slots[source].release()
            with self._lock:
                self._pending.discard(key)
            if data:
                try:
                    self.on_ready(source, z, x, y, data)
                except Exception:
                    pass
