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
                                     "out": []}
        for eid, info in self.edges.items():
            outs = self.net.getEdge(eid).getOutgoing()
            info["out"] = [o.getID() for o in outs if o.getID() in self.edges]
        self._grid = self._build_grid()

    # ------------------------------------------------------------ geometry
    def has_geo(self):
        try:
            return bool(self.net.hasGeoProj())
        except Exception:
            return False

    def to_lonlat(self, x, y):
        return self.net.convertXY2LonLat(x, y)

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
