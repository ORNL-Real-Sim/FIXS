"""
gui/scenario_model.py - a scenario yaml as the graph the Scenario tab draws (#142).

Toolkit-free. The yaml stays the only source of truth: the graph is derived from the
parsed document every time it is asked for, edits change the document, and saving
rewrites only the keys that changed, in place, so comments and untouched keys keep
their exact text.

FIXS is hub and spoke: every client links to TrafficLayer on one port, and the
subscriptions it receives are listed per port in ApplicationSetup / XilSetup. So a
wire here is one (section, ip, port) group of subscriptions, and a block is a section
(SumoSetup, CarlaSetup, CarMakerSetup ...) or a client the wire reaches.
"""
import copy
import difflib
import hashlib
import json
import os
import re

import yaml

# --------------------------------------------------------------------------- #
# Schema facts
# --------------------------------------------------------------------------- #
# Every vehicle field the protocol carries, in wire order (CommonLib/MsgHelper.py).
MESSAGE_FIELDS = (
    "id", "type", "vehicleClass", "speed", "acceleration", "positionX", "positionY",
    "positionZ", "heading", "color", "linkId", "laneId", "distanceTravel", "speedDesired",
    "accelerationDesired", "hasPrecedingVehicle", "precedingVehicleId",
    "precedingVehicleDistance", "precedingVehicleSpeed", "signalLightId",
    "signalLightHeadId", "signalLightDistance", "signalLightColor", "speedLimit",
    "speedLimitNext", "speedLimitChangeDistance", "linkIdNext", "grade", "length", "width",
    "height", "lightIndicators", "activeLaneChange", "steerAngleDesired",
    "acceleratorPedalDesired", "brakePedalDesired", "speedFreeFlow")
DEFAULT_FIELDS = ("id", "type", "speed", "positionX", "positionY")  # ConfigHelper.py default

SUB_KEYS = ("VehicleSubscription", "SignalSubscription", "DetectorSubscription")
SUB_TYPES = {
    "VehicleSubscription": {"ego": ("id", "radius", "all"), "link": ("id",),
                            "point": ("x", "y", "z", "radius"), "vehicleType": ("id", "radius")},
    "SignalSubscription": {"intersection": ("name", "id", "all")},
    "DetectorSubscription": {"detector": ("pattern", "name", "id")},
}
CLIENT_SECTIONS = ("ApplicationSetup", "XilSetup")
CARLA_TICKS = (0, 0.1, 0.05, 0.025, 0.02, 0.01)

# Field specs per block kind: (section, key, label, type, default, choices).
# Types: bool, int, float, str, enum, list (comma-separated strings).
FIELDS = {
    "traffic": [
        ("SimulationSetup", "SelectedTrafficSimulator", "Simulator", "enum", "SUMO", ("SUMO", "VISSIM")),
        ("SimulationSetup", "TrafficSimulatorIP", "Address", "str", "127.0.0.1", None),
        ("SimulationSetup", "TrafficSimulatorPort", "Port", "int", 1337, None),
        ("SumoSetup", "SpeedMode", "Speed mode", "int", 0, None),
        ("SumoSetup", "LaneChangeMode", "Lane-change mode", "int", -1, None),
        ("SumoSetup", "ExecutionOrder", "Execution order", "int", 1, None),
        ("SumoSetup", "EgoKeepRoute", "Ego keepRoute", "int", 6, None),
        ("SumoSetup", "NumClients", "TraCI clients", "int", 1, None),
        ("SumoSetup", "EnableGuiFollow", "sumo-gui follows a vehicle", "bool", False, None),
        ("SumoSetup", "GuiCenteredViewId", "Follow vehicle", "str", "ego", None),
    ],
    "hub": [
        ("SimulationSetup", "SimulationEndTime", "End time (s)", "float", 90000, None),
        ("SimulationSetup", "WarmUpUntilEgoEntry", "Warm up until the ego enters", "bool", False, None),
        ("SimulationSetup", "WarmUpTime", "Warm up until time (s)", "float", 0, None),
        ("SimulationSetup", "EnableExternalDynamics", "External dynamics", "bool", False, None),
        ("SimulationSetup", "EnableVerboseLog", "Verbose log", "bool", False, None),
        ("SimulationSetup", "TrafficLayerIP", "TrafficLayer address", "str", "", None),
    ],
    "carla": [
        ("CarlaSetup", "EnableCosimulation", "Enabled", "bool", True, None),
        ("CarlaSetup", "EnablePythonBackend", "Python bridge", "bool", True, None),
        ("CarlaSetup", "CarlaClientIP", "TrafficLayer address", "str", "127.0.0.1", None),
        ("CarlaSetup", "CarlaMapName", "Map", "str", "Town01", None),
        ("CarlaSetup", "CarlaTimeStep", "World step (s)", "float", 0.0, None),
        ("CarlaSetup", "EgoBlueprint", "Ego car", "str", "vehicle.tesla.model3", None),
        ("CarlaSetup", "EgoColor", "Ego paint (R,G,B)", "str", "", None),
        ("CarlaSetup", "InterestedIds", "Interested ids", "list", ["ego"], None),
        ("CarlaSetup", "CenteredViewId", "Spectator follows", "str", "ego", None),
        ("CarlaSetup", "SpareVehiclePool", "Spare vehicle pool", "int", 0, None),
        ("CarlaSetup", "RealtimePacing", "Real-time pacing", "bool", False, None),
    ],
    "carla_server": [
        ("CarlaSetup", "CarlaServerIP", "Address", "str", "127.0.0.1", None),
        ("CarlaSetup", "CarlaServerPort", "Port", "int", 2000, None),
    ],
    "carmaker": [
        ("CarMakerSetup", "EnableCosimulation", "Enabled", "bool", False, None),
        ("CarMakerSetup", "CarMakerIP", "Address", "str", "127.0.0.1", None),
        ("CarMakerSetup", "CarMakerPort", "Port", "int", 7331, None),
        ("CarMakerSetup", "EnableEgoSimulink", "Ego from Simulink", "bool", False, None),
        ("CarMakerSetup", "SynchronizeTrafficSignal", "Synchronize signals", "bool", False, None),
        ("CarMakerSetup", "TrafficSignalPort", "Signal port", "int", 2444, None),
        ("CarMakerSetup", "MaxVehiclesSent", "Max vehicles sent", "int", 100, None),
    ],
    "xil": [
        ("XilSetup", "EnableXil", "Enabled", "bool", False, None),
        ("XilSetup", "AsServer", "TrafficLayer listens", "bool", False, None),
        ("XilSetup", "Transport", "Transport", "enum", "inprocess", ("inprocess", "udp", "tcp")),
    ],
    "app": [
        ("ApplicationSetup", "EnableApplicationLayer", "Application layer on", "bool", False, None),
    ],
    "datalog": [
        ("DataLogSetup", "EnableDataLog", "Enabled", "bool", False, None),
        ("DataLogSetup", "DataLogPath", "File", "str", "", None),
        ("DataLogSetup", "DataLogWho", "Vehicles", "list", [], None),
        ("DataLogSetup", "DataLogFields", "Fields", "list", [], None),
    ],
}
EGO_FIELDS = [
    ("EgoSetup", "Id", "Id", "str", "", None),
    ("EgoSetup", "Type", "Type in traffic", "str", "", None),
    ("EgoSetup", "Dynamics", "Dynamics", "enum", "", ("", "traffic", "virenv")),
    ("EgoSetup", "ActuationSource", "Actuation", "enum", "", ("", "simulator", "fixs", "user")),
    ("EgoSetup", "Controller", "Controller", "str", "", None),
]

PALETTE = (  # kind, title, hint
    ("sumo", "SUMO", "traffic simulator"),
    ("vissim", "VISSIM", "traffic simulator"),
    ("app", "Application", "Python / Simulink controller"),
    ("carla", "CARLA", "3D world, ego physics"),
    ("carmaker", "CarMaker", "office or HIL"),
    ("xil", "XIL", "Simulink / dSPACE rig"),
    ("datalog", "Data log", "DataLogSetup"),
    ("view", "View", "ViewSetup camera"),
)


class ModelError(RuntimeError):
    pass


def _flag(v, default=False):
    if v is None:
        return default
    if isinstance(v, str):
        return v.strip().lower() in ("true", "yes", "on", "1")
    return bool(v)


def _int(v, default=None):
    try:
        return int(v)
    except (TypeError, ValueError):
        return default


def _sec(doc, name):
    s = doc.get(name)
    return s if isinstance(s, dict) else {}


# --------------------------------------------------------------------------- #
# Text-level yaml editing
# --------------------------------------------------------------------------- #
_PLAIN_OK = re.compile(r"^[A-Za-z0-9_./\\\-][A-Za-z0-9_./\\\- ]*$")


def fmt_scalar(v, quote=None):
    """`v` as a yaml scalar that reads back as `v`. `quote` forces ' or " for strings."""
    if v is None:
        return "null"
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v)
    s = str(v)
    if quote == "'":
        return "'" + s.replace("'", "''") + "'"
    if quote != '"' and _PLAIN_OK.match(s) and not s.endswith(" "):
        try:
            if yaml.safe_load(s) == s:
                return s
        except yaml.YAMLError:
            pass
    return json.dumps(s)


def fmt_flow(v, quote=None):
    """A value in flow style: [a, b], {k: [v]} or a scalar."""
    if isinstance(v, dict):
        return "{" + ", ".join(f"{fmt_scalar(k)}: {fmt_flow(x, quote)}" for k, x in v.items()) + "}"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(fmt_flow(x, quote) for x in v) + "]"
    return fmt_scalar(v, quote if isinstance(v, str) else None)


def _flat(v):
    """True for values one line of flow style says well."""
    if isinstance(v, dict):
        return all(not isinstance(x, (dict, list)) or
                   (isinstance(x, list) and all(not isinstance(y, (dict, list)) for y in x))
                   for x in v.values())
    if isinstance(v, list):
        return all(not isinstance(x, (dict, list)) for x in v)
    return True


def emit_key(key, value, indent, item_prefix=None, quote=None):
    """Lines (no newline) for `key: value` at `indent` spaces. A list of mappings is
    written block style, one `- ` item per entry with flow-style values inside."""
    pad = " " * indent
    if isinstance(value, list) and value and all(isinstance(x, dict) for x in value):
        prefix = item_prefix if item_prefix is not None else pad + "- "
        inner = " " * len(prefix)
        out = [f"{pad}{key}:"]
        for item in value:
            first = True
            for k, x in item.items():
                lead = prefix if first else inner
                if _flat(x):
                    out.append(f"{lead}{fmt_scalar(k)}: {fmt_flow(x, quote)}")
                else:
                    out += [lead + ln.lstrip() if i == 0 else ln for i, ln in
                            enumerate(emit_key(k, x, len(inner)))]
                first = False
            if first:
                out.append(prefix + "{}")
        return out
    if isinstance(value, dict) and not _flat(value):
        out = [f"{pad}{key}:"]
        for k, x in value.items():
            out += emit_key(k, x, indent + 2)
        return out
    return [f"{pad}{key}: {fmt_flow(value, quote)}"]


def _indent(line):
    return len(line) - len(line.lstrip(" "))


def _blank(line):
    s = line.strip()
    return not s or s.startswith("#")


def _depth(line):
    """Net open brackets on a line, outside quotes and comments."""
    d, q = 0, None
    for i, ch in enumerate(line):
        if q:
            if ch == q:
                q = None
        elif ch in "'\"":
            q = ch
        elif ch == "#" and (i == 0 or line[i - 1] in " \t"):
            break
        elif ch in "[{":
            d += 1
        elif ch in "]}":
            d -= 1
    return d


class YamlText:
    """A yaml document as lines, with the two levels FIXS scenario files use
    (Section: / key:) addressable for in-place replacement."""

    def __init__(self, text):
        self.nl = "\r\n" if "\r\n" in text else "\n"
        self.bom = text.startswith("﻿")
        body = text[1:] if self.bom else text
        self.trailing_nl = body.endswith(("\n", "\r\n"))
        self.lines = body.splitlines()

    def text(self):
        out = self.nl.join(self.lines)
        if self.trailing_nl or not self.lines:
            out += self.nl
        return ("﻿" if self.bom else "") + out

    def _extent(self, start, base):
        """End (exclusive) of the block whose header is lines[start], indented `base`."""
        depth = _depth(self.lines[start])
        end, i = start + 1, start + 1
        while i < len(self.lines):
            ln = self.lines[i]
            if depth > 0:
                depth += _depth(ln)
                i += 1
                end = i
                continue
            if _blank(ln):
                i += 1
                continue
            ind = _indent(ln)
            if ind > base or (ind == base and ln.lstrip().startswith("-") and base > 0) \
                    or (base == 0 and ind > 0):
                depth += _depth(ln)
                i += 1
                end = i
                continue
            break
        return end

    def section(self, name):
        pat = re.compile(rf"^{re.escape(name)}\s*:(\s|$)")
        for i, ln in enumerate(self.lines):
            if pat.match(ln):
                return i, self._extent(i, 0)
        return None

    def key(self, sec, key):
        span = self.section(sec)
        if span is None:
            return None
        s, e = span
        base = self.key_indent(sec)
        pat = re.compile(rf"^ {{{base}}}{re.escape(key)}\s*:(\s|$)")
        for i in range(s + 1, e):
            if pat.match(self.lines[i]):
                return i, self._extent(i, base)
        return None

    def key_indent(self, sec):
        span = self.section(sec)
        if span:
            for ln in self.lines[span[0] + 1:span[1]]:
                if not _blank(ln):
                    return _indent(ln)
        return 2 if not self._indents() else min(self._indents())

    def _indents(self):
        return [_indent(ln) for ln in self.lines if not _blank(ln) and _indent(ln) > 0]

    def replace(self, start, end, new):
        self.lines[start:end] = new

    def remove_section(self, name):
        span = self.section(name)
        if span:
            self.replace(*span, [])

    def append_section(self, name, value):
        ind = self.key_indent(name)
        while self.lines and not self.lines[-1].strip():
            self.lines.pop()
        if value is None or value == {}:
            self.lines.append(f"{name}:")
        elif isinstance(value, dict):
            self.lines.append(f"{name}:")
            for k, v in value.items():
                self.lines += emit_key(k, v, ind)
        else:
            self.lines += emit_key(name, value, 0)
        self.trailing_nl = True

    def _items(self, s, e):
        """The `- ` items of a block-list key at lines[s:e]: (lead, [(prefix, entries)]).
        An entry is (field, lines); comment and blank lines are entries with field None."""
        lead, items = [], []
        for i in range(s + 1, e):
            ln = self.lines[i]
            m = re.match(r"^(\s*-\s+)(.*)$", ln)
            if _blank(ln):
                (items[-1][1] if items else lead).append((None, [ln]))
                continue
            if m and (not items or _indent(ln) <= _indent(items[0][0])):
                items.append((m.group(1), []))
                body, first = m.group(2), True
            elif items:
                body, first = ln, False
            else:
                return None
            entries = items[-1][1]
            fm = re.match(r"^\s*([A-Za-z_][\w]*)\s*:", body)
            if fm and (first or _indent(ln) == len(items[-1][0])):
                entries.append((fm.group(1), [ln]))
            elif entries and entries[-1][0] is not None:
                entries[-1][1].append(ln)
            else:
                return None
        return lead, items

    def _list_of_maps(self, s, e, key, value, old, ind):
        """Re-emit a list of mappings, reusing the text of every unchanged item and field
        and keeping every comment where it was."""
        parsed = self._items(s, e)
        if parsed is None or not isinstance(old, list) or len(parsed[1]) != len(old):
            return None
        lead, items = parsed
        block = " ".join(self.lines[s:e])
        quote = '"' if block.count('"') >= block.count("'") else "'"
        prefix = items[0][0] if items else " " * ind + "- "
        inner = " " * len(prefix)
        out = [self.lines[s] if re.match(rf"^\s*{re.escape(key)}\s*:\s*(#.*)?$", self.lines[s])
               else " " * ind + f"{key}:"]
        out += [ln for _f, lines in lead for ln in lines]
        for n, item in enumerate(value):
            known = n < len(old) and isinstance(old[n], dict)
            if known and item == old[n]:
                out += [ln for _f, lines in items[n][1] for ln in lines]
                continue
            entries = items[n][1] if known else []
            orig = {f: lines for f, lines in entries if f is not None}
            trivia = {}                   # comments, re-emitted after the field they followed
            last = None
            for f, lines in entries:
                if f is None:
                    trivia.setdefault(last, []).extend(lines)
                else:
                    last = f
            out += trivia.get(None, [])
            first = True
            for k, x in item.items():
                head = (items[n][0] if known else prefix) if first else inner
                was = orig.get(k)
                if was is not None and old[n].get(k) == x and (first == (list(old[n]).index(k) == 0)):
                    out += was
                else:
                    txt = " ".join(was) if was else ""
                    q = '"' if '"' in txt else "'" if "'" in txt else (None if was else quote)
                    cm = re.search(r"(\s+#[^'\"]*)$", was[0]) if was and len(was) == 1 else None
                    out.append(f"{head}{fmt_scalar(k)}: {fmt_flow(x, q)}" + (cm.group(1) if cm else ""))
                out += trivia.get(k, [])
                first = False
        return out

    def set_key(self, sec, key, value, old=None):
        span = self.key(sec, key)
        ind = self.key_indent(sec)
        if span is None:
            s, e = self.section(sec)
            while e > s + 1 and _blank(self.lines[e - 1]):
                e -= 1
            self.replace(e, e, emit_key(key, value, ind))
            return
        s, e = span
        head = self.lines[s]
        m = re.match(rf"^(\s*){re.escape(key)}\s*:\s*(.*?)(\s+#.*)?$", head)
        raw, comment = (m.group(2), m.group(3) or "") if m else ("", "")
        quote = raw[0] if raw[:1] in ("'", '"') else None
        if not quote:
            q = re.search(r"""(['"])""", " ".join(self.lines[s:e]))
            quote = q.group(1) if q else None
        item_prefix = None
        for ln in self.lines[s + 1:e]:
            mm = re.match(r"^(\s*-\s+)", ln)
            if mm:
                item_prefix = mm.group(1)
                break
        new = None
        if isinstance(value, list) and value and all(isinstance(x, dict) for x in value) \
                and all(_flat(v) for x in value for v in x.values()):
            new = self._list_of_maps(s, e, key, value, old, ind)
        if new is None:
            new = emit_key(key, value, ind, item_prefix, quote)
        if len(new) == 1 and e - s == 1 and comment:
            new[0] += comment
        elif len(new) == 1 and e - s > 1 and isinstance(value, list) and _flat(value):
            new = self._wrap(new[0], self.lines[s:e])
        self.replace(s, e, new)

    @staticmethod
    def _wrap(line, was):
        """A flow list re-wrapped the way the original spread it over lines."""
        width = max(len(ln) for ln in was)
        cont = next((ln[:_indent(ln)] for ln in was[1:] if ln.strip()), "    ")
        head, _, rest = line.partition("[")
        items = [t.strip() for t in rest.rstrip("]").split(",")] if rest.rstrip("]").strip() else []
        out, cur = [], head + "["
        for n, it in enumerate(items):
            piece = it + ("," if n < len(items) - 1 else "]")
            if len(cur.rstrip()) + 1 + len(piece) > width and cur.strip() != head.strip() + "[":
                out.append(cur.rstrip())
                cur = cont
            cur += piece + " "
        out.append(cur.rstrip() if items else head + "[]")
        try:
            same = yaml.safe_load("\n".join(out)) == yaml.safe_load(line)
        except yaml.YAMLError:
            same = False
        return out if same else [line]

    def remove_key(self, sec, key):
        span = self.key(sec, key)
        if span:
            self.replace(*span, [])


def render(text, old, new):
    """`text` (which parses to `old`) edited so that it parses to `new`, touching only
    the sections and keys that differ."""
    yt = YamlText(text)
    for name in [k for k in old if k not in new]:
        yt.remove_section(name)
    for name, sv in new.items():
        if name not in old:
            yt.append_section(name, sv)
            continue
        ov = old[name]
        if sv == ov:
            continue
        span = yt.section(name)
        if not isinstance(sv, dict) or not isinstance(ov, dict) or span is None:
            if span:
                ind = yt.key_indent(name)
                lines = [f"{name}:"] + [ln for k, v in (sv or {}).items()
                                        for ln in emit_key(k, v, ind)] \
                    if isinstance(sv, dict) else emit_key(name, sv, 0)
                yt.replace(*span, lines)
            else:
                yt.append_section(name, sv)
            continue
        for k in [k for k in ov if k not in sv]:
            yt.remove_key(name, k)
        for k, v in sv.items():
            if k not in ov or v != ov[k]:
                yt.set_key(name, k, v, ov.get(k))
    out = yt.text()
    if (yaml.safe_load(out) or {}) != (new or {}):
        raise ModelError("the edited yaml does not read back as edited")
    return out


# --------------------------------------------------------------------------- #
# The graph
# --------------------------------------------------------------------------- #
class Block:
    def __init__(self, id, kind, title, subtitle="", enabled=True, deletable=True):
        self.id, self.kind, self.title = id, kind, title
        self.subtitle, self.enabled, self.deletable = subtitle, enabled, deletable

    def __repr__(self):
        return f"Block({self.id})"


class Wire:
    """`side` wires are fixed links (TraCI, the CARLA server). A client wire is one
    port's subscriptions: refs are (section, sub_key, index, pair) into the doc."""

    def __init__(self, id, a, b, side=False, label="", section=None, ip=None, port=None,
                 refs=(), enabled=True):
        self.id, self.a, self.b, self.side, self.label = id, a, b, side, label
        self.section, self.ip, self.port = section, ip, port
        self.refs, self.enabled = list(refs), enabled

    def __repr__(self):
        return f"Wire({self.id})"


def _pairs(sub):
    ips = sub.get("ip") or []
    ports = sub.get("port") or []
    ips = ips if isinstance(ips, list) else [ips]
    ports = ports if isinstance(ports, list) else [ports]
    for j, port in enumerate(ports):
        ip = ips[j] if j < len(ips) else (ips[-1] if ips else "")
        yield j, str(ip), _int(port, port)


def client_groups(doc):
    """{(section, ip, port): [(section, sub_key, index, pair)]} in file order."""
    groups = {}
    for sec in CLIENT_SECTIONS:
        s = _sec(doc, sec)
        for sk in SUB_KEYS:
            subs = s.get(sk)
            for i, sub in enumerate(subs if isinstance(subs, list) else []):
                if not isinstance(sub, dict):
                    continue
                for j, ip, port in _pairs(sub):
                    groups.setdefault((sec, ip, port), []).append((sec, sk, i, j))
        for port in (s.get("ApplicationPort") or []) if sec == "ApplicationSetup" else []:
            if not any(k[0] == sec and k[2] == _int(port) for k in groups):
                groups.setdefault((sec, "127.0.0.1", _int(port, port)), [])
    return groups


def carla_on(doc):
    return "CarlaSetup" in doc and _flag(_sec(doc, "CarlaSetup").get("EnableCosimulation"), True)


def carmaker_on(doc):
    return _flag(_sec(doc, "CarMakerSetup").get("EnableCosimulation"), False)


def graph(doc):
    """(blocks, wires) for `doc`."""
    sim = _sec(doc, "SimulationSetup")
    simulator = str(sim.get("SelectedTrafficSimulator") or "SUMO").upper()
    traci = _int(sim.get("TrafficSimulatorPort"), 1337)
    fields = sim.get("VehicleMessageField")
    nf = len(fields) if isinstance(fields, list) else len(DEFAULT_FIELDS)
    blocks = [Block("traffic", "traffic", simulator.title() if simulator != "SUMO" else "SUMO",
                    "traffic simulator", deletable=False),
              Block("hub", "hub", "TrafficLayer", f"hub · {nf} message fields", deletable=False)]
    wires = [Wire("w:traffic", "traffic", "hub", side=True,
                  label=f"{'TraCI' if simulator == 'SUMO' else 'DLL'} :{traci}")]
    carla = _sec(doc, "CarlaSetup")
    ego = _sec(doc, "EgoSetup")
    cm = _sec(doc, "CarMakerSetup")
    carla_port = _int(carla.get("CarlaClientPort"), 4440)
    cm_port = _int(cm.get("CarMakerPort"))
    if "CarlaSetup" in doc:
        owns = str(ego.get("Dynamics") or "").lower() == "virenv"
        blocks.append(Block("carla", "carla", "CARLA bridge",
                            ("Python" if _flag(carla.get("EnablePythonBackend"), True) else "C++")
                            + (" · owns the ego" if owns else ""), enabled=carla_on(doc)))
        blocks.append(Block("carla_server", "carla_server", "CARLA server",
                            str(carla.get("CarlaMapName") or "map from the app"),
                            enabled=carla_on(doc), deletable=False))
        wires.append(Wire("w:carla_server", "carla", "carla_server", side=True,
                          label=f":{_int(carla.get('CarlaServerPort'), 2000)}",
                          enabled=carla_on(doc)))
    if "CarMakerSetup" in doc:
        blocks.append(Block("carmaker", "carmaker", "CarMaker",
                            "Simulink ego" if _flag(cm.get("EnableEgoSimulink")) else "IPG driver",
                            enabled=carmaker_on(doc)))
    app_on = _flag(_sec(doc, "ApplicationSetup").get("EnableApplicationLayer"))
    xil = _sec(doc, "XilSetup")
    xil_on = _flag(xil.get("EnableXil"))
    cm_taken = False
    for (sec, ip, port), refs in client_groups(doc).items():
        if sec == "ApplicationSetup" and "CarlaSetup" in doc and port == carla_port:
            target = "carla"
        elif "CarMakerSetup" in doc and (port == cm_port or (
                cm_port is None and sec == "XilSetup" and not cm_taken)):
            target, cm_taken = "carmaker", True
        elif sec == "XilSetup":
            target = f"xil:{port}"
            blocks.append(Block(target, "xil", "XIL",
                                f"{str(xil.get('Transport') or 'inprocess')} · :{port}",
                                enabled=xil_on))
        else:
            target = f"app:{port}"
            blocks.append(Block(target, "app", "Application", f"client · :{port}", enabled=app_on))
        kinds = sorted({r[1] for r in refs}, key=SUB_KEYS.index)
        short = " + ".join({"VehicleSubscription": "veh", "SignalSubscription": "sig",
                            "DetectorSubscription": "det"}[k] for k in kinds)
        on = xil_on if sec == "XilSetup" else (app_on or target == "carla")
        if target == "carla":
            on = on and carla_on(doc)
        wires.append(Wire(f"w:{sec}:{ip}:{port}", "hub", target, section=sec, ip=ip, port=port,
                          refs=refs, label=f":{port}" + (f" · {short}" if short else ""),
                          enabled=on))
    if "DataLogSetup" in doc:
        dl = _sec(doc, "DataLogSetup")
        blocks.append(Block("datalog", "datalog", "Data log",
                            str(dl.get("DataLogPath") or "no file"),
                            enabled=_flag(dl.get("EnableDataLog"))))
        wires.append(Wire("w:datalog", "carla" if "CarlaSetup" in doc else "hub", "datalog",
                          side=True, label="log", enabled=_flag(dl.get("EnableDataLog"))))
    views = _sec(doc, "ViewSetup").get("Views")
    if isinstance(views, list):
        blocks.append(Block("views", "view", "Views",
                            ", ".join(str(v.get("Name") or v.get("Type") or "view")
                                      for v in views if isinstance(v, dict)) or "none"))
        wires.append(Wire("w:views", "carla" if "CarlaSetup" in doc else "traffic", "views",
                          side=True, label="cameras"))
    return blocks, wires


# --------------------------------------------------------------------------- #
# Checks
# --------------------------------------------------------------------------- #
def checks(doc):
    """[(level, message, target id)] with level 'error', 'warning', 'info' or 'ok'."""
    out = []
    sim = _sec(doc, "SimulationSetup")
    simulator = str(sim.get("SelectedTrafficSimulator") or "SUMO").upper()
    blocks, wires = graph(doc)
    names = {b.id: b.title for b in blocks}
    used = {}

    def use(port, who, target):
        if port is not None:
            used.setdefault(port, []).append((who, target))
    use(_int(sim.get("TrafficSimulatorPort"), 1337), f"{simulator} ({'TraCI' if simulator == 'SUMO' else 'DLL'})",
        "traffic")
    for w in wires:
        if not w.side and w.enabled:
            use(w.port, f"{names.get(w.b, w.b)} ({w.section})", w.id)
    if carla_on(doc):
        use(_int(_sec(doc, "CarlaSetup").get("CarlaServerPort"), 2000), "CARLA server", "carla_server")
    cm = _sec(doc, "CarMakerSetup")
    if carmaker_on(doc) and _flag(cm.get("SynchronizeTrafficSignal")):
        use(_int(cm.get("TrafficSignalPort"), 2444), "CarMaker signals", "carmaker")
    for port, who in sorted(used.items(), key=lambda kv: str(kv[0])):
        if len(who) > 1:
            out.append(("error", f"Port {port} is used by " + " and ".join(w for w, _ in who), who[-1][1]))
        else:
            out.append(("ok", f"Port {port}: {who[0][0]}", who[0][1]))

    if carla_on(doc):
        port = _int(_sec(doc, "CarlaSetup").get("CarlaClientPort"), 4440)
        if any(w.b == "carla" for w in wires if not w.side):
            out.append(("ok", f"CARLA bridge port {port} matches a subscription", "carla"))
        else:
            out.append(("error", f"CarlaClientPort {port} has no subscription; TrafficLayer "
                                 f"refuses the bridge", "carla"))
        tick = _sec(doc, "CarlaSetup").get("CarlaTimeStep")
        if tick is not None and not any(abs((_float(tick) or 0) - t) < 1e-9 for t in CARLA_TICKS):
            out.append(("warning", f"CarlaTimeStep {tick} does not divide the 0.1 s feed", "carla"))

    fields = sim.get("VehicleMessageField")
    if isinstance(fields, list):
        have = set(map(str, fields))
        need = [f for f in ("id", "speed") if f not in have]
        if not ({"speedDesired", "accelerationDesired"} & have):
            need.append("speedDesired or accelerationDesired")
        if need:
            out.append(("error", "Message fields lack " + ", ".join(need), "hub"))
        else:
            out.append(("ok", "Message fields include id, speed and a desired value", "hub"))
        unknown = [f for f in fields if str(f) not in MESSAGE_FIELDS]
        if unknown:
            out.append(("warning", "Unknown message fields: " + ", ".join(map(str, unknown)), "hub"))
    else:
        out.append(("warning", "No VehicleMessageField: the default set has no desired speed", "hub"))

    if _flag(sim.get("WarmUpUntilEgoEntry")) and _float(sim.get("WarmUpTime")):
        out.append(("error", "WarmUpUntilEgoEntry and WarmUpTime are mutually exclusive", "hub"))
    if simulator == "VISSIM" and (_flag(sim.get("WarmUpUntilEgoEntry")) or _float(sim.get("WarmUpTime"))):
        out.append(("error", "Warm-up is SUMO only; VISSIM refuses it", "hub"))

    dyn = str(_sec(doc, "EgoSetup").get("Dynamics") or "").strip().lower()
    if dyn not in ("", "traffic", "virenv"):
        out.append(("error", f"EgoSetup.Dynamics '{dyn}' is refused at startup", "carla"))

    for sec in CLIENT_SECTIONS:
        for sk in SUB_KEYS:
            subs = _sec(doc, sec).get(sk)
            for i, sub in enumerate(subs if isinstance(subs, list) else []):
                if isinstance(sub, dict) and (not sub.get("port") or not sub.get("ip")):
                    out.append(("error", f"{sec}.{sk}[{i}] has no ip or no port", "hub"))
    if "XilSetup" in doc and not _flag(_sec(doc, "XilSetup").get("EnableXil")):
        if any(_sec(doc, "XilSetup").get(k) for k in SUB_KEYS):
            out.append(("info", "XIL is disabled; its subscriptions are kept but unused", "hub"))
    if "CarlaSetup" in doc and not carla_on(doc):
        out.append(("info", "CARLA is disabled (EnableCosimulation: false)", "carla"))
    if "CarMakerSetup" in doc and not carmaker_on(doc):
        out.append(("info", "CarMaker is disabled (EnableCosimulation: false)", "carmaker"))
    order = {"error": 0, "warning": 1, "info": 2, "ok": 3}
    return sorted(out, key=lambda c: order[c[0]])


def _float(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


# --------------------------------------------------------------------------- #
# The model
# --------------------------------------------------------------------------- #
class ScenarioModel:
    """One scenario yaml: its original text, the parsed original, the edited copy."""

    def __init__(self, text="", path=None):
        self.path = path
        self.text = text
        try:
            self.orig = yaml.safe_load(text) if text.strip() else {}
        except yaml.YAMLError as exc:
            raise ModelError(f"not valid yaml: {exc}")
        if self.orig is None:
            self.orig = {}
        if not isinstance(self.orig, dict):
            raise ModelError("a scenario yaml is a mapping of sections")
        self.doc = copy.deepcopy(self.orig)

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8", newline="") as f:
            return cls(f.read(), path)

    # ------------------------------------------------------------------ state
    @property
    def dirty(self):
        return self.doc != self.orig

    def graph(self):
        return graph(self.doc)

    def checks(self):
        return checks(self.doc)

    def rendered(self):
        return self.text if not self.dirty else render(self.text, self.orig, self.doc)

    def changed_lines(self):
        """0-based line numbers of rendered() that differ from the original."""
        new = self.rendered().splitlines()
        sm = difflib.SequenceMatcher(a=self.text.splitlines(), b=new, autojunk=False)
        return [j for tag, _a, _b, j1, j2 in sm.get_opcodes() if tag != "equal"
                for j in range(j1, j2)]

    def save(self, path=None):
        path = path or self.path
        if not path:
            raise ModelError("no file to save to")
        text = self.rendered()
        tmp = f"{path}.{os.getpid()}.tmp"
        with open(tmp, "w", encoding="utf-8", newline="") as f:
            f.write(text)
        os.replace(tmp, path)
        self.path, self.text = path, text
        self.orig = copy.deepcopy(self.doc)
        return path

    def revert(self):
        self.doc = copy.deepcopy(self.orig)

    # ------------------------------------------------------------------ values
    def get(self, sec, key, default=None):
        v = _sec(self.doc, sec).get(key)
        return default if v is None else v

    def has(self, sec, key):
        return key in _sec(self.doc, sec)

    def set(self, sec, key, value):
        """Set (or with value None, remove) `sec.key`."""
        s = self.doc.get(sec)
        if not isinstance(s, dict):
            if value is None:
                return
            s = self.doc[sec] = {}
        if value is None:
            s.pop(key, None)
        else:
            s[key] = value

    def fields(self):
        v = self.get("SimulationSetup", "VehicleMessageField")
        return list(v) if isinstance(v, list) else list(DEFAULT_FIELDS)

    def set_fields(self, fields):
        self.set("SimulationSetup", "VehicleMessageField", list(dict.fromkeys(fields)))

    # ------------------------------------------------------------------ subscriptions
    def subs(self, sec, sk):
        v = _sec(self.doc, sec).get(sk)
        return v if isinstance(v, list) else []

    def wire(self, wire_id):
        return next((w for w in self.graph()[1] if w.id == wire_id), None)

    def set_endpoint(self, wire_id, ip, port):
        """Move every subscription of a client wire to ip:port."""
        w = self.wire(wire_id)
        if w is None or w.side:
            return wire_id
        port = _int(port, port)
        for sec, sk, i, j in w.refs:
            sub = self.subs(sec, sk)[i]
            ips = sub.get("ip") if isinstance(sub.get("ip"), list) else [sub.get("ip")]
            ports = sub.get("port") if isinstance(sub.get("port"), list) else [sub.get("port")]
            while len(ips) <= j:
                ips.append(ips[-1] if ips else ip)
            ips[j], ports[j] = ip, port
            sub["ip"], sub["port"] = ips, ports
        if w.b == "carla":
            self.set("CarlaSetup", "CarlaClientPort", port)
        if w.b == "carmaker" and self.has("CarMakerSetup", "CarMakerPort"):
            self.set("CarMakerSetup", "CarMakerPort", port)
        return f"w:{w.section}:{ip}:{port}"

    def add_sub(self, wire_id, sk, sub_type=None):
        w = self.wire(wire_id)
        if w is None or w.side:
            return
        sub_type = sub_type or next(iter(SUB_TYPES[sk]))
        attr = {"all": ["true"]} if "all" in SUB_TYPES[sk][sub_type] else \
            {SUB_TYPES[sk][sub_type][0]: [""]}
        s = self.doc.setdefault(w.section, {}) or {}
        self.doc[w.section] = s
        lst = s.get(sk) if isinstance(s.get(sk), list) else []
        lst.append({"type": sub_type, "attribute": attr, "ip": [w.ip], "port": [w.port]})
        s[sk] = lst

    def update_sub(self, sec, sk, index, sub_type=None, attribute=None):
        sub = self.subs(sec, sk)[index]
        if sub_type is not None:
            sub["type"] = sub_type
        if attribute is not None:
            sub["attribute"] = attribute

    def remove_ref(self, ref):
        """Take one (ip, port) pair out of a subscription; drop it when none is left."""
        sec, sk, i, j = ref
        lst = self.subs(sec, sk)
        sub = lst[i]
        ports = sub.get("port") if isinstance(sub.get("port"), list) else [sub.get("port")]
        if len(ports) <= 1:
            lst.pop(i)
        else:
            for k in ("ip", "port"):
                v = sub.get(k)
                if isinstance(v, list) and len(v) > j:
                    v.pop(j)
        if not lst:
            was = _sec(self.orig, sec)
            self.doc[sec][sk] = None if sk in was and was[sk] is None else []

    def remove_sub(self, sec, sk, index):
        """Remove a whole subscription entry, whichever ports it lists."""
        lst = self.subs(sec, sk)
        lst.pop(index)
        if not lst:
            was = _sec(self.orig, sec)
            self.doc[sec][sk] = None if sk in was and was[sk] is None else []

    # ------------------------------------------------------------------ blocks
    def used_ports(self):
        sim = _sec(self.doc, "SimulationSetup")
        ports = {_int(sim.get("TrafficSimulatorPort"), 1337)}
        ports |= {k[2] for k in client_groups(self.doc)}
        c = _sec(self.doc, "CarlaSetup")
        ports |= {_int(c.get("CarlaServerPort"), 2000), _int(c.get("CarlaClientPort"), 4440)}
        cm = _sec(self.doc, "CarMakerSetup")
        ports |= {_int(cm.get("CarMakerPort")), _int(cm.get("TrafficSignalPort"))}
        return {p for p in ports if isinstance(p, int)}

    def next_port(self, start=4430):
        used, p = self.used_ports(), start
        while p in used:
            p += 10
        return p

    def _subscribe(self, sec, sub):
        s = self.doc.get(sec)
        if not isinstance(s, dict):
            s = self.doc[sec] = {}
        lst = s.get("VehicleSubscription")
        lst = lst if isinstance(lst, list) else []
        lst.append(sub)
        s["VehicleSubscription"] = lst

    def add_block(self, kind):
        """Add a component; clients get a wire to the hub on the next free port.
        Returns the id of what to select."""
        ip = "127.0.0.1"
        if kind in ("sumo", "vissim"):
            self.set("SimulationSetup", "SelectedTrafficSimulator", kind.upper())
            return "traffic"
        if kind == "app":
            port = self.next_port()
            self.set("ApplicationSetup", "EnableApplicationLayer", True)
            self._subscribe("ApplicationSetup", {"type": "ego", "attribute": {"all": ["true"]},
                                                 "ip": [ip], "port": [port]})
            return f"w:ApplicationSetup:{ip}:{port}"
        if kind == "xil":
            port = self.next_port()
            self.set("XilSetup", "EnableXil", True)
            self._subscribe("XilSetup", {"type": "ego", "attribute": {"id": ["ego"], "radius": [0]},
                                         "ip": [ip], "port": [port]})
            return f"w:XilSetup:{ip}:{port}"
        if kind == "carla":
            if "CarlaSetup" in self.doc and carla_on(self.doc):
                return "carla"
            port = _int(self.get("CarlaSetup", "CarlaClientPort")) or self.next_port(4440)
            for k, v in (("EnableCosimulation", True), ("CarlaServerIP", ip),
                         ("CarlaServerPort", 2000), ("CarlaClientIP", ip),
                         ("CarlaClientPort", port)):
                if k == "EnableCosimulation" or not self.has("CarlaSetup", k):
                    self.set("CarlaSetup", k, v)
            if not any(k[2] == port for k in client_groups(self.doc)):
                self.set("ApplicationSetup", "EnableApplicationLayer", True)
                self._subscribe("ApplicationSetup", {"type": "ego", "attribute": {"all": ["true"]},
                                                     "ip": [ip], "port": [port]})
            return "carla"
        if kind == "carmaker":
            if carmaker_on(self.doc):
                return "carmaker"
            port = _int(self.get("CarMakerSetup", "CarMakerPort")) or self.next_port(7330)
            self.set("CarMakerSetup", "EnableCosimulation", True)
            if not self.has("CarMakerSetup", "CarMakerIP"):
                self.set("CarMakerSetup", "CarMakerIP", ip)
            self.set("CarMakerSetup", "CarMakerPort", port)
            self.set("XilSetup", "EnableXil", True)
            if not any(k[2] == port for k in client_groups(self.doc)):
                self._subscribe("XilSetup", {"type": "ego", "attribute": {"id": ["ego"], "radius": [100]},
                                             "ip": [ip], "port": [port]})
            return "carmaker"
        if kind == "datalog":
            for k, v in (("EnableDataLog", True), ("DataLogPath", "_datalog/run.csv"),
                         ("DataLogWho", ["ego"]), ("DataLogFields", ["speed", "speedDesired"])):
                if k == "EnableDataLog" or not self.has("DataLogSetup", k):
                    self.set("DataLogSetup", k, v)
            return "datalog"
        if kind == "view":
            views = self.get("ViewSetup", "Views")
            views = views if isinstance(views, list) else []
            n = len(views) + 1
            views.append({"Name": f"chase{n}", "Simulator": "carla", "Type": "chase", "Target": "ego"})
            self.set("ViewSetup", "Views", views)
            return "views"
        raise ModelError(f"unknown component {kind!r}")

    def delete(self, item_id):
        """Delete a block or a client wire. A wire's subscriptions go; CARLA, CarMaker and
        XIL are switched off first and removed on a second delete."""
        blocks, wires = self.graph()
        w = next((x for x in wires if x.id == item_id), None)
        if w is not None:
            if w.side:
                return False
            for ref in sorted(w.refs, key=lambda r: (r[1], r[2], r[3]), reverse=True):
                self.remove_ref(ref)
            return True
        b = next((x for x in blocks if x.id == item_id), None)
        if b is None or not b.deletable:
            return False
        for wire in [x for x in wires if not x.side and x.b == b.id]:
            self.delete(wire.id)
        if b.kind == "carla":
            if carla_on(self.doc):
                self.set("CarlaSetup", "EnableCosimulation", False)
            else:
                self.doc.pop("CarlaSetup", None)
        elif b.kind == "carmaker":
            if carmaker_on(self.doc):
                self.set("CarMakerSetup", "EnableCosimulation", False)
            else:
                self.doc.pop("CarMakerSetup", None)
        elif b.kind == "datalog":
            self.doc.pop("DataLogSetup", None)
        elif b.kind == "view":
            self.doc.pop("ViewSetup", None)
        return True


# --------------------------------------------------------------------------- #
# Layout, kept outside the repo so a moved block never dirties an app checkout.
# --------------------------------------------------------------------------- #
def layout_path(yaml_path):
    key = hashlib.sha1(os.path.normcase(os.path.abspath(yaml_path)).encode()).hexdigest()[:16]
    return os.path.join(os.path.expanduser("~"), ".fixs", "scenario_layouts", f"{key}.json")


def load_layout(yaml_path):
    try:
        with open(layout_path(yaml_path), encoding="utf-8") as f:
            return {k: tuple(v) for k, v in json.load(f).items()}
    except (OSError, ValueError):
        return {}


def save_layout(yaml_path, positions):
    p = layout_path(yaml_path)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump({k: [round(x), round(y)] for k, (x, y) in positions.items()}, f)


def auto_layout(blocks, wires):
    """Default positions: traffic, hub, then clients in a column, side blocks beside."""
    col = [b for b in blocks if b.id not in ("traffic", "hub", "carla_server")
           and b.kind not in ("datalog", "view")]
    top = 200 - 45 * (len(col) - 1)
    pos = {"traffic": (20, 200), "hub": (240, 200)}
    for n, b in enumerate(col):
        pos[b.id] = (540, top + 90 * n)
    side = [b for b in blocks if b.id == "carla_server"] + \
           [b for b in blocks if b.kind in ("datalog", "view")]
    y = pos.get("carla", (0, top))[1]
    for b in side:
        pos[b.id] = (790, y)
        y += 90
    return pos
