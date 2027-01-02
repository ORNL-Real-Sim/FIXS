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
SUB_NOUN = {"VehicleSubscription": "vehicle subscription", "SignalSubscription": "signal subscription",
            "DetectorSubscription": "detector subscription"}
CLIENT_SECTIONS = ("ApplicationSetup", "XilSetup")
CARLA_TICKS = (0, 0.1, 0.05, 0.025, 0.02, 0.01)

class Field:
    """One editable key: plain-words label, type (bool, int, float, str, enum, list),
    the default the engine uses when the key is absent, and a one-line help."""

    def __init__(self, sec, key, label, typ, default, choices=None, help=""):
        self.sec, self.key, self.label, self.typ = sec, key, label, typ
        self.default, self.choices, self.help = default, choices, help

    def __iter__(self):
        return iter((self.sec, self.key, self.label, self.typ, self.default, self.choices))


F = Field
SIM, SUMO, CARLA, CM, XIL, EGO, LOG = ("SimulationSetup", "SumoSetup", "CarlaSetup",
                                       "CarMakerSetup", "XilSetup", "EgoSetup", "DataLogSetup")

TRAFFIC_LINK = [
    F(SIM, "TrafficSimulatorIP", "Address", "str", "127.0.0.1",
      help="Where TrafficLayer reaches the traffic simulator."),
    F(SIM, "TrafficSimulatorPort", "Port", "int", 1337,
      help="TraCI port for SUMO, the driver-model DLL port for VISSIM."),
]
EGO_FIELDS = [
    F(EGO, "Id", "Ego vehicle id", "str", "ego", help="The vehicle id of the ego in the traffic simulator."),
    F(EGO, "Type", "Type in traffic", "str", "car", help="Vehicle type the traffic simulator gives the ego."),
    F(EGO, "Dynamics", "What moves the ego", "enum", "", ("", "traffic", "virenv"),
      help="traffic: the traffic simulator. virenv: the virtual environment's physics (CARLA)."),
    F(EGO, "ActuationSource", "Who drives it", "enum", "", ("", "simulator", "fixs", "user"),
      help="Who produces pedals and steering. user: the Controller below."),
    F(EGO, "Controller", "Controller", "str", "",
      help="A .py control law (plus arguments) called once per CARLA step; needs 'user' above."),
]
RUN_FIELDS = [
    F(SIM, "SelectedTrafficSimulator", "Traffic simulator", "enum", "SUMO", ("SUMO", "VISSIM"),
      help="Which simulator moves the background traffic."),
    F(SIM, "SimulationEndTime", "End time (s)", "float", 90000,
      help="Simulation time at which the run stops."),
    F(SIM, "WarmUpUntilEgoEntry", "Warm up until the ego enters", "bool", False,
      help="SUMO only: step without clients until the first subscribed ego is in the network."),
    F(SIM, "WarmUpTime", "Warm up until time (s)", "float", 0,
      help="SUMO only: jump to this simulation time before clients join. Not with the option above."),
]

# Inspector groups per block kind: (group title, folded, [Field]).
GROUPS = {
    "traffic": [
        ("Connection", False, [RUN_FIELDS[0]] + TRAFFIC_LINK),
        ("SUMO", False, [
            F(SUMO, "AutoStart", "FIXS starts SUMO", "bool", True,
              help="Off: the run waits for you to start SUMO yourself."),
            F(SUMO, "NumClients", "TraCI clients", "int", 1,
              help="How many TraCI clients SUMO waits for before it steps."),
            F(SUMO, "EnableGuiFollow", "sumo-gui follows a vehicle", "bool", False,
              help="Keep sumo-gui centred on the vehicle below."),
            F(SUMO, "GuiCenteredViewId", "Vehicle to follow", "str", "ego",
              help="Vehicle id sumo-gui stays centred on."),
        ]),
        ("SUMO vehicle control", True, [
            F(SUMO, "SpeedMode", "Speed mode", "int", 0,
              help="SUMO speedMode bits for controlled vehicles (31: all checks on, 32: all off)."),
            F(SUMO, "LaneChangeMode", "Lane-change mode", "int", -1,
              help="-1 keeps SUMO's default; 512: strategic lane changes only."),
            F(SUMO, "ExecutionOrder", "Execution order", "int", 1,
              help="Order relative to other traffic simulators."),
            F(SUMO, "EgoKeepRoute", "Ego keepRoute", "int", 6,
              help="TraCI moveToXY keepRoute value used to place an externally driven ego."),
        ]),
    ],
    "hub": [
        ("Run", False, RUN_FIELDS[1:]),
        ("Behaviour", False, [
            F(SIM, "EnableExternalDynamics", "External dynamics", "bool", False,
              help="An external model (e.g. Simulink) owns the vehicle response."),
            F(SIM, "EnableVerboseLog", "Verbose log", "bool", False,
              help="TrafficLayer writes a detailed log; slows the run."),
        ]),
        ("Network", True, [
            F(SIM, "TrafficLayerIP", "TrafficLayer address", "str", "",
              help="Address TrafficLayer serves its clients on."),
        ]),
    ],
    "carla": [
        ("Server: where CARLA runs", False, [
            F(CARLA, "CarlaServerIP", "Server address", "str", "127.0.0.1",
              help="This machine: FIXS launches CARLA. Another host: CARLA must already run there."),
            F(CARLA, "CarlaServerPort", "Server port", "int", 2000,
              help="CARLA's RPC port (CARLA's own default is 2000)."),
            F(CARLA, "CarlaMapName", "Map", "str", "Town01",
              help="CARLA map to load. An app usually sets it."),
        ]),
        ("Bridge: the co-simulation", False, [
            F(CARLA, "EnablePythonBackend", "Python bridge", "bool", True,
              help="On: the Python bridge. Off: TrafficLayer with the C++ VirCarlaEnv."),
            F(CARLA, "CarlaTimeStep", "World step (s)", "float", 0.0,
              help="CARLA world step; 0 = one step per 0.1 s traffic update. Must divide 0.1."),
            F(CARLA, "RealtimePacing", "Real-time pacing", "bool", False,
              help="Hold the run to wall-clock speed."),
            F(CARLA, "CarlaClientIP", "TrafficLayer address", "str", "127.0.0.1",
              help="Where the bridge reaches TrafficLayer. Its port is the link's: click the wire."),
        ]),
        ("Ego car in CARLA", False, [
            F(CARLA, "EgoBlueprint", "Car model", "str", "vehicle.tesla.model3",
              help="CARLA blueprint of the ego car."),
            F(CARLA, "EgoColor", "Paint (R,G,B)", "str", "",
              help="Empty: CARLA picks the colour."),
        ] + EGO_FIELDS[2:]),
        ("Spectator and vehicles", True, [
            F(CARLA, "CenteredViewId", "Spectator follows", "str", "ego",
              help="Vehicle id the CARLA spectator camera follows."),
            F(CARLA, "InterestedIds", "Vehicles of interest", "list", ["ego"],
              help="Comma-separated vehicle ids the bridge treats as egos."),
            F(CARLA, "SpareVehiclePool", "Spare vehicle pool", "int", 0,
              help="Python bridge: vehicles spawned up front; size it from the peak count."),
        ]),
    ],
    "carmaker": [
        ("Connection", False, [
            F(CM, "CarMakerIP", "Address", "str", "127.0.0.1", help="Where CarMaker runs."),
            F(CM, "CarMakerPort", "Port", "int", 7331,
              help="CarMaker's port; its link to TrafficLayer uses the same one."),
        ]),
        ("Co-simulation", False, [
            F(CM, "EnableEgoSimulink", "Ego from Simulink", "bool", False,
              help="The ego state comes from Simulink instead of the IPG driver."),
            F(CM, "SynchronizeTrafficSignal", "Synchronize traffic lights", "bool", False,
              help="Drive CarMaker's traffic lights from the traffic simulator."),
            F(CM, "TrafficSignalPort", "Signal port", "int", 2444,
              help="Second socket for the signal states; must differ from the vehicle port."),
            F(CM, "MaxVehiclesSent", "Max vehicles sent", "int", 100,
              help="Cap on traffic vehicles sent each step; -1: no cap."),
        ]),
    ],
    "xil": [
        ("Rig", False, [
            F(XIL, "Transport", "Transport", "enum", "inprocess", ("inprocess", "udp", "tcp"),
              help="inprocess: FIXS's simulated dyno. udp: your own rig at the link's address."),
            F(XIL, "AsServer", "TrafficLayer listens", "bool", False,
              help="On: the rig connects to TrafficLayer. Off: TrafficLayer dials the rig."),
        ]),
    ],
    "app": [],
    "datalog": [
        ("Log", False, [
            F(LOG, "DataLogPath", "CSV file", "str", "",
              help="Where the CARLA bridge writes the log, relative to the run. Empty or auto: "
                   "_datalog/vircarla.csv."),
            F(LOG, "DataLogWho", "Vehicles", "list", [],
              help="Comma-separated vehicle ids to log."),
            F(LOG, "DataLogFields", "Fields", "list", [],
              help="Comma-separated message fields to log for each vehicle."),
        ]),
    ],
}

# The one on/off key of each kind that can be switched off: (section, key, default).
TOGGLES = {
    "carla": (CARLA, "EnableCosimulation", True),
    "carmaker": (CM, "EnableCosimulation", False),
    "xil": (XIL, "EnableXil", False),
    "app": ("ApplicationSetup", "EnableApplicationLayer", False),
    "datalog": (LOG, "EnableDataLog", False),
}
FIXED = {
    "traffic": "Every scenario has one traffic simulator. Pick SUMO or VISSIM here, or drop "
               "one from the palette.",
    "hub": "TrafficLayer is the hub every component connects through, so a scenario always "
           "has exactly one.",
}
SHARED_TOGGLE = {
    "app": "One switch for every Application client: ApplicationSetup.EnableApplicationLayer.",
    "xil": "One switch for every XIL client and CarMaker's link: XilSetup.EnableXil.",
}
PURPOSE = {
    "traffic": "Moves the background traffic and the ego's route.",
    "hub": "Relays vehicle, signal and detector data between the simulator and every client.",
    "app": "Your controller (Python or Simulink), a client on its own port.",
    "carla": "3D world: draws the traffic and can drive the ego with its physics.",
    "carmaker": "IPG CarMaker vehicle dynamics, in the office or on a HIL rig.",
    "xil": "A Simulink or dSPACE rig, or FIXS's simulated dyno, as a client.",
    "datalog": "Chosen vehicles' fields to a CSV, written by the CARLA bridge during the run.",
    "view": "Camera windows: chase, bird's-eye, driver view.",
}

PALETTE = (  # palette kind, block kind, title, purpose
    ("sumo", "traffic", "SUMO", "Traffic simulator"),
    ("vissim", "traffic", "VISSIM", "Traffic simulator"),
    ("app", "app", "Application", "Your controller"),
    ("carla", "carla", "CARLA", "3D world, ego physics"),
    ("carmaker", "carmaker", "CarMaker", "Vehicle dynamics"),
    ("xil", "xil", "XIL", "Simulink / dSPACE rig"),
    ("datalog", "datalog", "Data log", "CSV, written by CARLA"),
    ("view", "view", "View", "A camera window"),
)


FIELD_INDEX = {(f.sec, f.key): f for f in TRAFFIC_LINK + EGO_FIELDS + RUN_FIELDS
               + [f for groups in GROUPS.values() for _t, _f, fs in groups for f in fs]}

# --------------------------------------------------------------------------- #
# Templates for a new scenario
# --------------------------------------------------------------------------- #
_SIM = """\
SimulationSetup:
  EnableRealSim: true
  EnableVerboseLog: false
  SimulationEndTime: 3600   # when the run stops, in simulation seconds
  SelectedTrafficSimulator: "{sim}"
  TrafficSimulatorIP: "127.0.0.1"
  TrafficSimulatorPort: 1337
  # Every client decodes with this list; a field not listed never arrives.
  VehicleMessageField: [{fields}]
  EnableExternalDynamics: false
"""
_FIELDS = "id, type, vehicleClass, speed, acceleration, positionX, positionY, heading, speedDesired"
_CARLA_FIELDS = ("id, type, vehicleClass, speed, acceleration, positionX, positionY, positionZ,\n"
                 "     heading, grade, length, width, height, color, linkId, laneId, speedDesired")
_SUMO = """
SumoSetup:
  SpeedMode: 31   # 31: SUMO's default checks. 32: all checks off
"""
_APP = """
ApplicationSetup:
  EnableApplicationLayer: {on}
{subs}
XilSetup:
  EnableXil: false
"""
_APP_SUB = """  VehicleSubscription:
{veh}
  SignalSubscription:
{sig}"""
_SUB = """  - type: "{type}"
    attribute: {attr}
    ip: ["127.0.0.1"]
    port: [{port}]
"""
_CONTROLLER = (_SUB.format(type="ego", attr='{all: ["true"], radius: [0]}', port=4430),
               _SUB.format(type="intersection", attr='{all: ["true"]}', port=4430))
_BRIDGE = (_SUB.format(type="ego", attr='{all: ["true"]}', port=4440),
           _SUB.format(type="intersection", attr='{all: ["true"]}', port=4440))
_CARLA = """
EgoSetup:
  Id: ego
  Dynamics: traffic   # traffic: SUMO moves the ego. virenv: CARLA's physics do.

CarlaSetup:
  EnableCosimulation: true
  EnablePythonBackend: true
  CarlaServerIP: 127.0.0.1   # this machine: FIXS launches CARLA
  CarlaServerPort: 2000
  CarlaClientIP: 127.0.0.1   # where the bridge reaches TrafficLayer
  CarlaClientPort: 4440
  CarlaTimeStep: 0.05
  InterestedIds: ["ego"]
  CenteredViewId: "ego"
"""


def _template(head, sim="SUMO", controller=False, carla=False):
    subs = [s for s, on in ((_CONTROLLER, controller), (_BRIDGE, carla)) if on]
    body = _APP_SUB.format(veh="".join(s[0] for s in subs), sig="".join(s[1] for s in subs)) \
        if subs else ""
    return ("".join(f"# {ln}\n" for ln in head) + "\n"
            + _SIM.format(sim=sim, fields=_CARLA_FIELDS if carla else _FIELDS)
            + (_SUMO if sim == "SUMO" else "")
            + _APP.format(on="true" if subs else "false", subs=body)
            + (_CARLA if carla else ""))


TEMPLATES = (  # key, menu title, one line on what it runs, suggested file name, text
    ("sumo", "SUMO only", "Traffic in SUMO, no clients", "scenario_sumo.yaml",
     _template(["New scenario: SUMO only. SUMO moves every vehicle; no client connects."])),
    ("sumo_app", "SUMO + application", "Your controller on port 4430", "scenario_sumo_app.yaml",
     _template(["New scenario: SUMO and your controller.",
                "The controller connects on port 4430 and is served every vehicle and signal."],
               controller=True)),
    ("sumo_carla", "SUMO + CARLA", "CARLA draws SUMO's traffic", "scenario_sumo_carla.yaml",
     _template(["New scenario: SUMO and CARLA. CARLA draws the traffic SUMO moves.",
                "The CARLA bridge connects on port 4440 (CarlaSetup.CarlaClientPort)."],
               carla=True)),
    ("sumo_carla_app", "SUMO + CARLA + application", "Controller on 4430, CARLA on 4440",
     "scenario_sumo_carla_app.yaml",
     _template(["New scenario: SUMO, CARLA and your controller.",
                "The controller is served on port 4430, the CARLA bridge on 4440."],
               controller=True, carla=True)),
    ("vissim_app", "VISSIM + application", "VISSIM traffic, controller on 4430",
     "scenario_vissim_app.yaml",
     _template(["New scenario: VISSIM and your controller.",
                "VISSIM loads the FIXS driver-model DLL; the controller connects on port 4430."],
               sim="VISSIM", controller=True)),
)


def describe_change(old, new):
    """A few words for what turned `old` into `new`, for an undo step without a label."""
    changed = []
    for sec in list(old) + [s for s in new if s not in old]:
        o, n = old.get(sec), new.get(sec)
        if o == n:
            continue
        if sec not in new:
            return f"remove {sec}"
        if sec not in old:
            return f"add {sec}"
        if isinstance(o, dict) and isinstance(n, dict):
            changed += [(sec, k) for k in list(o) + [k for k in n if k not in o]
                        if (k in o) != (k in n) or o.get(k) != n.get(k)]
        else:
            changed.append((sec, None))
    if len(changed) == 1:
        sec, key = changed[0]
        f = FIELD_INDEX.get((sec, key))
        return f"change {f.label if f else key or sec}"
    return f"edit {len(changed)} settings"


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
    """`toggle` is the (section, key, default) that switches it on and off, None when it
    has no switch; `fixed` says why a block that cannot be removed stays."""

    def __init__(self, id, kind, title, subtitle="", enabled=True, deletable=True):
        self.id, self.kind, self.title = id, kind, title
        self.subtitle, self.enabled, self.deletable = subtitle, enabled, deletable
        self.toggle = TOGGLES.get(kind)
        self.fixed = FIXED.get(kind, "")
        self.warn = ""                    # a short problem shown on the block itself

    def __repr__(self):
        return f"Block({self.id})"


class Wire:
    """`side` wires are fixed links (TraCI, data log, views). A client wire is one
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


def is_local(host):
    """True for an address that names this machine without a lookup."""
    h = str(host or "").strip().lower()
    return h in ("", "localhost", "::1", "0.0.0.0") or h.startswith("127.")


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
        host = str(carla.get("CarlaServerIP") or "127.0.0.1")
        where = str(carla.get("CarlaMapName") or "") if is_local(host) else f"on {host}"
        what = "drives the ego" if owns else (
            "Python bridge" if _flag(carla.get("EnablePythonBackend"), True) else "C++ bridge")
        blocks.append(Block("carla", "carla", "CARLA", " · ".join(x for x in (where, what) if x),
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
        on = _flag(dl.get("EnableDataLog"))
        log = Block("datalog", "datalog", "Data log",
                    str(dl.get("DataLogPath") or "default file"), enabled=on)
        if on and not carla_on(doc):
            log.warn = "not written: no CARLA" if "CarlaSetup" not in doc else "not written: CARLA off"
        blocks.append(log)
        # Only the CARLA bridge writes it, so without CARLA it has no wire at all.
        if "CarlaSetup" in doc:
            wires.append(Wire("w:datalog", "carla", "datalog", side=True,
                              enabled=on and carla_on(doc)))
    views = _sec(doc, "ViewSetup").get("Views")
    if isinstance(views, list):
        vs = [v for v in views if isinstance(v, dict)]
        on = [v for v in vs if _flag(v.get("Enable"), True)]
        blocks.append(Block("views", "view", "Views",
                            ", ".join(str(v.get("Name") or v.get("Type") or "view") for v in on)
                            or ("all switched off" if vs else "none"), enabled=bool(on)))
        in_carla = [v for v in on if str(v.get("Simulator") or "carla").lower() == "carla"]
        src = "carla" if "CarlaSetup" in doc and (in_carla or not on) else "traffic"
        wires.append(Wire("w:views", src, "views", side=True,
                          enabled=bool(on) and (src != "carla" or carla_on(doc))))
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
        use(_int(_sec(doc, "CarlaSetup").get("CarlaServerPort"), 2000), "CARLA server", "carla")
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
            out.append(("ok", f"CARLA's link port {port} matches a subscription", "carla"))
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
    for sec, key in (("ApplicationSetup", "EnableApplicationLayer"), ("XilSetup", "EnableXil")):
        if key not in _sec(doc, sec):
            out.append(("error", f"{sec}.{key} is not set; TrafficLayer refuses a scenario "
                                 f"without it (true or false)", "hub"))
    if "XilSetup" in doc and not _flag(_sec(doc, "XilSetup").get("EnableXil")):
        if any(_sec(doc, "XilSetup").get(k) for k in SUB_KEYS):
            xil = next((b.id for b in blocks if b.kind == "xil"), "hub")
            out.append(("info", "XIL is switched off; its subscriptions are kept but unused", xil))
    if "CarlaSetup" in doc and not carla_on(doc):
        out.append(("info", "CARLA is switched off (EnableCosimulation: false)", "carla"))
    if _flag(_sec(doc, "DataLogSetup").get("EnableDataLog")) and not carla_on(doc):
        out.append(("warning", "Data log has no effect without CARLA: only the CARLA bridge "
                               "writes it" if "CarlaSetup" not in doc else
                    "Data log has no effect while CARLA is switched off: only the CARLA "
                    "bridge writes it", "datalog"))
    if "CarMakerSetup" in doc and not carmaker_on(doc):
        out.append(("info", "CarMaker is switched off (EnableCosimulation: false)", "carmaker"))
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
        self.name = ""                    # what to call it while it has no file
        self._undo, self._redo = [], []   # [(doc before the step, label)]
        self._base = copy.deepcopy(self.doc)

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8", newline="") as f:
            return cls(f.read(), path)

    @classmethod
    def new(cls, key):
        """A model from TEMPLATES, with no file yet."""
        t = next((t for t in TEMPLATES if t[0] == key), None)
        if t is None:
            raise ModelError(f"unknown template {key!r}")
        m = cls(t[4])
        m.name = t[1]
        return m

    # ------------------------------------------------------------------ history
    def commit(self, label=None):
        """Record the edits since the last commit as one undo step; False if none."""
        if self.doc == self._base:
            return False
        self._undo.append((self._base, label or describe_change(self._base, self.doc)))
        self._redo.clear()
        self._base = copy.deepcopy(self.doc)
        return True

    def _step(self, src, dst):
        self.commit()
        if not src:
            return None
        doc, label = src.pop()
        dst.append((copy.deepcopy(self.doc), label))
        self.doc, self._base = copy.deepcopy(doc), copy.deepcopy(doc)
        return label

    def undo(self):
        """Go back one step; returns its label, None when there is nothing to undo."""
        return self._step(self._undo, self._redo)

    def redo(self):
        return self._step(self._redo, self._undo)

    @property
    def undo_label(self):
        return self._undo[-1][1] if self._undo else None

    @property
    def redo_label(self):
        return self._redo[-1][1] if self._redo else None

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

    def _layer_flags(self):
        """TrafficLayer refuses a scenario without both client-layer switches."""
        for sec, key in (("ApplicationSetup", "EnableApplicationLayer"), ("XilSetup", "EnableXil")):
            if not self.has(sec, key):
                self.set(sec, key, False)

    def add_block(self, kind):
        """Add a component; clients get a wire to the hub on the next free port.
        Returns the id of what to select."""
        ip = "127.0.0.1"
        if kind in ("app", "xil", "carla", "carmaker"):
            self._layer_flags()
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

    def can_duplicate(self, block_id):
        b = self.block(block_id)
        return bool(b and b.kind in ("app", "xil"))

    def duplicate(self, block_id):
        """A second client like `block_id` on the next free port, with a copy of every
        subscription on its link. Returns the new block's id, None if it has no copy."""
        if not self.can_duplicate(block_id):
            return None
        w = next(x for x in self.graph()[1] if not x.side and x.b == block_id)
        port = self.next_port()
        for sec, sk, i, _j in w.refs:
            sub = copy.deepcopy(self.subs(sec, sk)[i])
            sub["ip"], sub["port"] = [w.ip], [port]
            self.subs(sec, sk).append(sub)
        if not w.refs:
            self._subscribe(w.section, {"type": "ego", "attribute": {"all": ["true"]},
                                        "ip": [w.ip], "port": [port]})
        return f"{'app' if w.section == 'ApplicationSetup' else 'xil'}:{port}"

    def block(self, block_id):
        return next((b for b in self.graph()[0] if b.id == block_id), None)

    def is_on(self, block_id):
        b = self.block(block_id)
        return bool(b and b.enabled)

    def set_enabled(self, block_id, on):
        """Switch a block on or off through its one key; False if it has no switch."""
        b = self.block(block_id)
        if b is None or b.toggle is None:
            return False
        sec, key, _default = b.toggle
        self.set(sec, key, bool(on))
        return True

    def delete_effects(self, item_id):
        """What delete(item_id) takes out of the yaml, in words; [] if it cannot go."""
        blocks, wires = self.graph()
        w = next((x for x in wires if x.id == item_id), None)
        if w is not None:
            return [] if w.side else [self._refs_words(w)]
        b = next((x for x in blocks if x.id == item_id), None)
        if b is None or not b.deletable:
            return []
        out = [self._refs_words(x) for x in wires if not x.side and x.b == b.id and x.refs]
        section = {"carla": "CarlaSetup", "carmaker": "CarMakerSetup",
                   "datalog": "DataLogSetup", "view": "ViewSetup"}.get(b.kind)
        if section:
            n = len(_sec(self.doc, section))
            out.insert(0, f"the whole {section} section ({n} key{'s' if n != 1 else ''})")
        return out

    def _refs_words(self, w):
        kinds = {}
        for _sec_, sk, _i, _j in w.refs:
            kinds[sk] = kinds.get(sk, 0) + 1
        what = ", ".join(f"{n} {SUB_NOUN[sk]}{'s' if n != 1 else ''}" for sk, n in kinds.items())
        return f"{w.section}: {what or 'nothing'} on port {w.port}"

    def delete(self, item_id):
        """Remove a block or a client wire from the yaml: a wire's subscriptions, and a
        block's own section with every subscription on its link."""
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
        section = {"carla": "CarlaSetup", "carmaker": "CarMakerSetup",
                   "datalog": "DataLogSetup", "view": "ViewSetup"}.get(b.kind)
        if section:
            self.doc.pop(section, None)
        return True


# --------------------------------------------------------------------------- #
# Layout, kept outside the repo so a moved block never dirties an app checkout.
# --------------------------------------------------------------------------- #
def layout_path(yaml_path):
    key = hashlib.sha1(os.path.normcase(os.path.abspath(yaml_path)).encode()).hexdigest()[:16]
    return os.path.join(os.path.expanduser("~"), ".fixs", "scenario_layouts", f"{key}.json")


LAYOUT_VERSION = 2


def load_layout(yaml_path):
    try:
        with open(layout_path(yaml_path), encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict) or data.get("_v") != LAYOUT_VERSION:
        return {}
    return {k: tuple(v) for k, v in data.items() if k != "_v"}


def save_layout(yaml_path, positions):
    p = layout_path(yaml_path)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    data = {k: [round(x), round(y)] for k, (x, y) in positions.items()}
    data["_v"] = LAYOUT_VERSION
    with open(p, "w", encoding="utf-8") as f:
        json.dump(data, f)


CLIENT_ORDER = {"app": 0, "xil": 1, "carmaker": 2, "carla": 3, "datalog": 4, "view": 5}


def auto_layout(blocks, wires, bw=190, bh=62, gap_x=150, gap_y=28):
    """Default positions: the traffic simulator above TrafficLayer, every client in one
    column to its right, CARLA last so the data log and views it runs sit under it;
    the ones it does not run go under TrafficLayer."""
    src = {w.b: w.a for w in wires}
    col = sorted((b for b in blocks if b.kind in CLIENT_ORDER
                  and (b.kind not in ("datalog", "view") or src.get(b.id) == "carla")),
                 key=lambda b: CLIENT_ORDER[b.kind])
    under = [b for b in blocks if b.kind in ("datalog", "view") and b not in col]
    pitch = bh + gap_y
    pos = {b.id: (bw + gap_x, n * pitch) for n, b in enumerate(col)}
    clients = [pos[b.id][1] for b in col if b.kind not in ("datalog", "view")]
    hub_y = (min(clients) + max(clients)) / 2 if clients else pitch
    pos["hub"] = (0, hub_y)
    pos["traffic"] = (0, hub_y - bh - max(gap_y, 44))
    for n, b in enumerate(under, 1):
        pos[b.id] = (0, hub_y + n * pitch)
    return pos
