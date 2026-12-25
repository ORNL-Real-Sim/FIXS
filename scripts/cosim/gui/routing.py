"""
gui/routing.py - the ego route on a SUMO network: snapping, shortest paths, route files.
No toolkit.

The route editor's model. Pins (start, vias, end) snap to the nearest drivable edge;
the route is the shortest path through them in order, over the network's real
connections. EgoRoute is what the window saves and run_cosim --ego-route reads:
the SUMO edges for the app, and CarlaSetup.EgoRoutePoints (SUMO coordinates) for the
CARLA side, both from one edit.
"""
import heapq
import json
import math
import os
import time

VCLASS = "passenger"
ROUTE_SCHEMA = 1


class RouteError(Exception):
    pass


def heading_word(hx, hy):
    """'east', 'northeast', ... for a direction in network x/y (y north)."""
    a = math.degrees(math.atan2(hy, hx)) % 360
    return ("east", "northeast", "north", "northwest", "west", "southwest", "south",
            "southeast")[int((a + 22.5) // 45) % 8]


def routes_dir():
    return os.path.join(os.path.expanduser("~"), ".fixs", "routes")


class EgoRoute:
    """One edited route. pins: [{"kind": start|via|end, "edge", "x", "y"}] in SUMO
    coordinates; points: EgoRoutePoints, SUMO coordinates."""

    def __init__(self, map_name, edges, points, pins=None, length=0.0, lane=None, name=None):
        self.map = map_name
        self.edges = list(edges)
        self.points = [list(p) for p in points]
        self.pins = list(pins or [])
        self.length = float(length)
        self.lane = lane
        self.name = name

    def to_dict(self):
        return {"schema": ROUTE_SCHEMA, "map": self.map, "name": self.name,
                "edges": self.edges, "points": self.points, "pins": self.pins,
                "length_m": round(self.length, 1), "depart_lane": self.lane}

    @classmethod
    def from_dict(cls, d):
        if not isinstance(d, dict) or not d.get("edges"):
            raise RouteError("not a route file: no edges")
        return cls(d.get("map"), d["edges"], d.get("points") or [], d.get("pins"),
                   d.get("length_m") or 0.0, d.get("depart_lane"), d.get("name"))

    @classmethod
    def load(cls, path):
        try:
            with open(path, encoding="utf-8") as f:
                return cls.from_dict(json.load(f))
        except (OSError, ValueError) as exc:
            raise RouteError(f"cannot read route file {path}: {exc}")

    def save(self, path=None):
        """Write the route; default ~/.fixs/routes/<map>_<time>.json. Returns the path."""
        if path is None:
            os.makedirs(routes_dir(), exist_ok=True)
            path = os.path.join(routes_dir(), f"{self.map or 'route'}_{time.strftime('%Y%m%d_%H%M%S')}.json")
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=1)
        os.replace(tmp, path)
        return path

    def summary(self):
        return f"{len(self.edges)} edges, {self.length / 1000:.2f} km"

    def pin_list(self):
        """The pins in driving order: start, vias, end."""
        return ([p for p in self.pins if p.get("kind") == "start"]
                + [p for p in self.pins if p.get("kind") == "via"]
                + [p for p in self.pins if p.get("kind") == "end"])


class RouteNetwork:
    """The drivable part of a SUMO network, for snapping and routing."""

    def __init__(self, net_file):
        import sumolib
        if not os.path.isfile(net_file):
            raise RouteError(f"no SUMO network at {net_file}")
        self.path = net_file
        self.net = sumolib.net.readNet(net_file, withInternal=True)
        self.edges = {}
        for e in self.net.getEdges():
            if e.getFunction() == "internal" or not e.allows(VCLASS):
                continue
            lanes = e.getLanes()
            self.edges[e.getID()] = {"len": e.getLength(), "lanes": len(lanes),
                                     "shape": lanes[len(lanes) // 2].getShape(),
                                     "name": e.getName() or "", "speed": e.getSpeed(),
                                     "out": []}
        for eid, info in self.edges.items():
            outs = self.net.getEdge(eid).getOutgoing()
            info["out"] = [o.getID() for o in outs if o.getID() in self.edges]
        self._grid = self._build_grid()

    # ------------------------------------------------------------ geometry
    def has_geo(self):
        if getattr(self, "_geo_ok", None) is None:
            self._geo_ok = self._load_proj()
        return self._geo_ok

    def _load_proj(self):
        try:
            if not self.net.hasGeoProj():
                return False
            self.net.getGeoProj()
            return True
        except Exception:
            pass
        # a vertical geoid grid that is not installed fails the whole projection; x/y never need it
        try:
            import pyproj
            import re
            params = re.sub(r"\+(geoidgrids|geoid_crs|vunits)=\S+", "", self.net._location["projParameter"])
            self.net._proj = pyproj.Proj(projparams=params)
            return True
        except Exception:
            return False

    def to_lonlat(self, x, y):
        return self.net.convertXY2LonLat(x, y)

    def to_lonlat_arr(self, xy):
        """(N, 2) lon/lat of (N, 2) network x/y, in one projection call."""
        import numpy as np
        a = np.asarray(xy, dtype=float).reshape(-1, 2)
        ox, oy = self.net.getLocationOffset()
        lon, lat = self.net.getGeoProj()(a[:, 0] - ox, a[:, 1] - oy, inverse=True)
        return np.column_stack([lon, lat])

    def signals(self):
        """(x, y) of every signalized junction."""
        return [n.getCoord()[:2] for n in self.net.getNodes() if n.getType() == "traffic_light"]

    def _build_grid(self, cell=50.0):
        grid = {}
        for eid, info in self.edges.items():
            sh = info["shape"]
            for (ax, ay), (bx, by) in zip(sh[:-1], sh[1:]):
                for gx in range(int(min(ax, bx) // cell), int(max(ax, bx) // cell) + 1):
                    for gy in range(int(min(ay, by) // cell), int(max(ay, by) // cell) + 1):
                        grid.setdefault((gx, gy), set()).add(eid)
        self._cell = cell
        return grid

    def snap(self, x, y, max_m=None):
        """(edge id, (px, py), distance) of the drivable edge nearest (x, y), or None."""
        c = self._cell
        gx, gy = int(x // c), int(y // c)
        best = None
        for r in range(0, 40):
            cand = set()
            for i in range(gx - r, gx + r + 1):
                for j in range(gy - r, gy + r + 1):
                    if max(abs(i - gx), abs(j - gy)) == r:
                        cand |= self._grid.get((i, j), set())
            for eid in cand:
                sh = self.edges[eid]["shape"]
                for (ax, ay), (bx, by) in zip(sh[:-1], sh[1:]):
                    dx, dy = bx - ax, by - ay
                    span = dx * dx + dy * dy or 1e-12
                    t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / span))
                    px, py = ax + t * dx, ay + t * dy
                    d = math.hypot(px - x, py - y)
                    if best is None or d < best[2]:
                        best = (eid, (px, py), d)
            # anything found within this ring's reach cannot be beaten by a farther ring
            if best is not None and best[2] <= r * c:
                break
        if best is None or (max_m is not None and best[2] > max_m):
            return None
        return best

    # ------------------------------------------------------------ smart pins
    def project(self, edge, x, y):
        """The point of `edge` nearest (x, y), as a candidate dict:
        edge, x, y, d (metres from (x, y)), frac (along the edge), hx, hy (unit heading)."""
        sh = self.edges[edge]["shape"]
        seg = [math.dist(a, b) for a, b in zip(sh[:-1], sh[1:])]
        total = sum(seg) or 1e-9
        run, best = 0.0, None
        for ((ax, ay), (bx, by)), L in zip(zip(sh[:-1], sh[1:]), seg):
            dx, dy = bx - ax, by - ay
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (L * L or 1e-12)))
            px, py = ax + t * dx, ay + t * dy
            d = math.hypot(px - x, py - y)
            if best is None or d < best["d"]:
                n = L or 1e-9
                best = {"edge": edge, "x": px, "y": py, "d": d, "frac": (run + t * L) / total,
                        "hx": dx / n, "hy": dy / n}
            run += L
        return best

    def candidates(self, x, y, radius=30.0, limit=8):
        """Drivable edges within `radius` m of (x, y), nearest first (see project()). Each
        has 'tier' 0 when it runs along or against the nearest edge - the clicked road, in
        either direction or carriageway - and 1 for crossing roads."""
        c = self._cell
        n = int(radius // c) + 1
        gx, gy = int(x // c), int(y // c)
        ids = set()
        for i in range(gx - n, gx + n + 1):
            for j in range(gy - n, gy + n + 1):
                ids |= self._grid.get((i, j), set())
        out = sorted((self.project(e, x, y) for e in ids), key=lambda k: k["d"])
        out = [k for k in out if k["d"] <= radius][:limit]
        if not out:
            hit = self.snap(x, y)
            out = [self.project(hit[0], x, y)] if hit else []
        if out:
            h0x, h0y = out[0]["hx"], out[0]["hy"]
            for k in out:
                k["tier"] = 0 if abs(k["hx"] * h0x + k["hy"] * h0y) >= 0.7 else 1
        return out

    def opposite(self, cand, radius=40.0):
        """The nearest edge running against `cand` (a candidate dict) near its point - the
        other direction of a two-way road - or None on a one-way road."""
        best = None
        for k in self.candidates(cand["x"], cand["y"], radius, limit=12):
            if k["edge"] != cand["edge"] and k["hx"] * cand["hx"] + k["hy"] * cand["hy"] < -0.5:
                if best is None or k["d"] < best["d"]:
                    best = k
        return best

    def _reach(self, a):
        """{edge: metres entered to reach it} from the end of edge `a`, cached."""
        cache = self.__dict__.setdefault("_reach_cache", {})
        if a in cache:
            return cache[a]
        dist, heap = {}, [(self.edges[v]["len"], v) for v in self.edges[a]["out"]]
        heapq.heapify(heap)
        while heap:
            d, u = heapq.heappop(heap)
            if u in dist:
                continue
            dist[u] = d
            for v in self.edges[u]["out"]:
                if v not in dist:
                    heapq.heappush(heap, (d + self.edges[v]["len"], v))
        cache[a] = dist
        return dist

    def leg_length(self, a, b):
        """Metres driven from candidate a to candidate b, or None when b cannot be reached
        (a stop behind the start on the same edge counts as unreachable)."""
        La, Lb = self.edges[a["edge"]]["len"], self.edges[b["edge"]]["len"]
        if a["edge"] == b["edge"]:
            return (b["frac"] - a["frac"]) * La if b["frac"] >= a["frac"] - 1e-6 else None
        d = self._reach(a["edge"]).get(b["edge"])
        return None if d is None else (1 - a["frac"]) * La + d - (1 - b["frac"]) * Lb

    def choose(self, options, near_weight=3.0):
        """One candidate per pin (options: candidate lists in driving order) so that the
        route through them is shortest, adding `near_weight` metres per metre a pin lands
        from its click. Returns the chosen candidates, or None if no combination routes."""
        if not options or any(not o for o in options):
            return None
        cost = [k["d"] * near_weight for k in options[0]]
        back = []
        for prev, cur in zip(options[:-1], options[1:]):
            nc, nb = [], []
            for b in cur:
                best = (math.inf, None)
                for i, a in enumerate(prev):
                    if cost[i] < math.inf:
                        leg = self.leg_length(a, b)
                        if leg is not None and cost[i] + leg < best[0]:
                            best = (cost[i] + leg, i)
                nc.append(best[0] + b["d"] * near_weight)
                nb.append(best[1])
            cost = nc
            back.append(nb)
        j = min(range(len(cost)), key=cost.__getitem__)
        if cost[j] == math.inf:
            return None
        picked = [options[-1][j]]
        for idx in range(len(back) - 1, -1, -1):
            j = back[idx][j]
            picked.append(options[idx][j])
        return picked[::-1]

    def resolve(self, pins, radius=30.0):
        """Pins in driving order with each free pin moved to the edge that gives the
        shortest sensible route. A pin is free when it carries its click ('cx', 'cy') and
        is not 'fixed'. The clicked roads are tried first, then crossing roads too.
        Returns (pins, ok); ok False means no combination routes."""
        opts = []
        for p in pins:
            if p.get("fixed") or p.get("cx") is None:
                k = self.project(p["edge"], p["x"], p["y"]) if p.get("edge") in self.edges else None
                opts.append([dict(k, d=0.0, tier=0)] if k else [])
            else:
                opts.append(self.candidates(p["cx"], p["cy"], radius))
        if len(pins) < 2:
            picked = [o[0] if o else None for o in opts]
            ok = all(picked)
        else:
            near = [[k for k in o if k["tier"] == 0] or o for o in opts]
            picked = self.choose(near) or self.choose(opts)
            ok = picked is not None
            if not ok:
                picked = [o[0] if o else None for o in opts]
        out = []
        for p, k in zip(pins, picked):
            q = dict(p)
            if k is not None:
                q.update(edge=k["edge"], x=round(k["x"], 2), y=round(k["y"], 2),
                         hx=round(k["hx"], 4), hy=round(k["hy"], 4))
            out.append(q)
        return out, ok

    # ------------------------------------------------------------ routing
    def shortest(self, a, b):
        """Edge ids from a to b inclusive, cheapest by the lengths of the edges entered."""
        if a not in self.edges or b not in self.edges:
            return None
        if a == b:
            return [a]
        dist, prev, heap = {a: 0.0}, {}, [(0.0, a)]
        while heap:
            d, u = heapq.heappop(heap)
            if d > dist.get(u, math.inf):
                continue
            if u == b:
                break
            for v in self.edges[u]["out"]:
                nd = d + self.edges[v]["len"]
                if nd < dist.get(v, math.inf):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(heap, (nd, v))
        if b not in dist:
            return None
        path = [b]
        while path[-1] != a:
            path.append(prev[path[-1]])
        return path[::-1]

    def route(self, waypoints):
        """The path through edge ids `waypoints` in order, or None where a leg has none."""
        if len(waypoints) < 2:
            return None
        out = []
        for a, b in zip(waypoints[:-1], waypoints[1:]):
            leg = self.shortest(a, b)
            if leg is None:
                return None
            out += leg[1:] if out else leg
        return out

    def drive_time(self, edges):
        """Seconds to drive `edges` at their speed limits (no stops)."""
        return sum(self.edges[e]["len"] / max(self.edges[e]["speed"], 1.0)
                   for e in edges if e in self.edges)

    def label(self, edge):
        """A road's name for people: its street name, else its edge id."""
        info = self.edges.get(edge)
        return (info["name"] if info and info["name"] else None) or f"edge {edge}"

    def point_along(self, edge, frac):
        """(x, y) at fraction `frac` of `edge`'s length, on its middle lane."""
        sh = self.edges[edge]["shape"]
        seg = [math.dist(a, b) for a, b in zip(sh[:-1], sh[1:])]
        goal = sum(seg) * max(0.0, min(1.0, frac))
        for (a, b), d in zip(zip(sh[:-1], sh[1:]), seg):
            if goal <= d and d > 0:
                t = goal / d
                return float(a[0] + (b[0] - a[0]) * t), float(a[1] + (b[1] - a[1]) * t)
            goal -= d
        return float(sh[-1][0]), float(sh[-1][1])

    def length(self, edges):
        return sum(self.edges[e]["len"] for e in edges if e in self.edges)

    def connected(self, edges):
        return all(b in self.edges.get(a, {}).get("out", ()) for a, b in zip(edges[:-1], edges[1:]))

    # ------------------------------------------------------------ lanes / points
    def lane_chain(self, edges):
        """(start lane index, [lanes incl. junction lanes]) following `edges`. Prefers a
        start lane that needs no lane change; otherwise changes lane on the edge where
        the next turn needs it."""
        first = list(self.net.getEdge(edges[0]).getLanes())
        mid = (len(first) - 1) / 2.0
        first.sort(key=lambda ln: abs(ln.getIndex() - mid))
        best = None
        for lane in first:
            chain, changes = self._follow(lane, edges)
            if best is None or changes < best[1]:
                best = (lane, changes, chain)
            if changes == 0:
                break
        return (best[0].getIndex() if best[1] == 0 else None), best[2]

    def _follow(self, lane, edges):
        chain, here, changes = [lane], lane, 0
        for nxt in edges[1:]:
            conns = [c for c in here.getOutgoing() if c.getToLane().getEdge().getID() == nxt]
            if not conns:
                # change to the nearest lane of this edge that does turn into `nxt`
                alts = [(abs(ln.getIndex() - here.getIndex()), c) for ln in here.getEdge().getLanes()
                        for c in ln.getOutgoing() if c.getToLane().getEdge().getID() == nxt]
                if alts:
                    changes += 1
                    conns = [min(alts, key=lambda t: t[0])[1]]
                    chain[-1] = conns[0].getFromLane()
            if conns:
                via = conns[0].getViaLaneID()
                if via:
                    chain.append(self.net.getLane(via))
                here = conns[0].getToLane()
            else:
                changes += 10
                lanes = self.net.getEdge(nxt).getLanes()
                here = lanes[len(lanes) // 2]
            chain.append(here)
        return chain, changes

    def route_points(self, edges, max_gap=40.0, min_gap=0.5):
        """EgoRoutePoints along the lane chain: shape vertices, long segments split."""
        lane, chain = self.lane_chain(edges)
        pts = []
        for ln in chain:
            for p in ln.getShape():
                p = (float(p[0]), float(p[1]))
                if pts and math.dist(pts[-1], p) < min_gap:
                    continue
                if pts:
                    prev = pts[-1]
                    n = int(math.dist(prev, p) // max_gap)
                    for k in range(1, n + 1):
                        f = k / (n + 1)
                        pts.append((prev[0] + (p[0] - prev[0]) * f, prev[1] + (p[1] - prev[1]) * f))
                pts.append(p)
        return lane, [[round(x, 1), round(y, 1)] for x, y in pts]

    def make_route(self, map_name, pins):
        """EgoRoute through `pins` ([{"kind", "edge", "x", "y"}], start first, end last)."""
        order = ([p for p in pins if p["kind"] == "start"] + [p for p in pins if p["kind"] == "via"]
                 + [p for p in pins if p["kind"] == "end"])
        if len(order) < 2 or order[0]["kind"] != "start" or order[-1]["kind"] != "end":
            raise RouteError("a route needs a start and an end")
        edges = self.route([p["edge"] for p in order])
        if edges is None:
            raise RouteError("no drivable path between those points")
        lane, points = self.route_points(edges)
        return EgoRoute(map_name, edges, points, order, self.length(edges), lane)

    def pins_for(self, edges, max_vias=80):
        """Pins whose routed path reproduces `edges` (unknown edges dropped): a start and an
        end, plus a via wherever the shortest path would leave the given one.
        Returns (pins, exact)."""
        known = [e for e in edges if e in self.edges]
        if not known:
            return [], False
        keep = [0, len(known) - 1] if len(known) > 1 else [0, 0]
        exact = False
        for _ in range(max_vias + 1):
            added = False
            for a, b in zip(keep[:-1], keep[1:]):
                want = known[a:b + 1]
                got = self.shortest(known[a], known[b])
                if got == want:
                    continue
                if b - a < 2:
                    continue                           # adjacent but unconnected: nothing to pin
                j = next((i for i in range(1, min(len(got or []), len(want)))
                          if got[i] != want[i]), None) if got else None
                cut = a + (j if j else (b - a) // 2)
                cut = min(max(cut, a + 1), b - 1)
                keep.insert(keep.index(b), cut)
                added = True
                break
            if not added:
                exact = self.route([known[i] for i in keep]) == known
                break
        if len(keep) - 2 > max_vias:
            exact = False
        pins = []
        for n, i in enumerate(keep):
            kind = "start" if n == 0 else "end" if n == len(keep) - 1 else "via"
            x, y = self.point_along(known[i], {"start": 0.15, "via": 0.5, "end": 0.85}[kind])
            pins.append({"kind": kind, "edge": known[i], "x": round(x, 2), "y": round(y, 2)})
        return pins, exact

    def route_like(self, map_name, edges):
        """EgoRoute that follows `edges` as closely as pins allow (see pins_for)."""
        pins, _exact = self.pins_for(edges)
        if len(pins) < 2:
            raise RouteError("none of that route's roads are on this map")
        return self.make_route(map_name, pins)


def app_route(app_path, net_path=None):
    """The ego's edges in an app's ego.rou.xml (vehicle 'ego', else the first vehicle),
    or None. `app_path` is the app's folder or the route file itself. A route that names
    one of the map's routes without edges is looked up in the route files beside
    `net_path`."""
    import glob
    import xml.etree.ElementTree as ET
    if not app_path:
        return None
    path = os.path.join(app_path, "ego.rou.xml") if os.path.isdir(app_path) else app_path
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError):
        return None
    vehicles = root.findall(".//vehicle")
    veh = next((v for v in vehicles if v.get("id") == "ego"), vehicles[0] if vehicles else None)
    if veh is None:
        return None
    inline = veh.find("route")
    if inline is not None:
        edges = inline.get("edges", "")
    else:
        rid = veh.get("route")
        ref = next((r for r in root.iter("route") if r.get("id") == rid), None) if rid else None
        edges = ref.get("edges", "") if ref is not None else ""
        if not edges.strip() and rid and net_path:
            folder = os.path.dirname(net_path)
            for rou in sorted(glob.glob(os.path.join(folder, "**", "*.rou.xml"), recursive=True)):
                edges = _route_in_file(rou, rid)
                if edges:
                    break
    edges = (edges or "").split()
    return edges or None


def _route_in_file(path, rid):
    import xml.etree.ElementTree as ET
    try:
        for _ev, el in ET.iterparse(path):
            if el.tag == "route" and el.get("id") == rid and el.get("edges"):
                return el.get("edges")
            if el.tag in ("vehicle", "trip", "flow", "person"):
                el.clear()
    except (OSError, ET.ParseError):
        pass
    return None
