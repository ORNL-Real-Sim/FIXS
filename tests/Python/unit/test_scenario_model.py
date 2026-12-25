"""Scenario tab model (#142): yaml <-> graph, in-place save, checks."""
import glob
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "scripts", "cosim"))
sys.path.insert(0, os.path.join(ROOT, "CommonLib"))

from gui import scenario_model as sm  # noqa: E402

SECTIONS = ("SimulationSetup", "ApplicationSetup", "XilSetup", "CarlaSetup", "SumoSetup",
            "CarMakerSetup", "EgoSetup")
APP_ROOT = r"C:\src_git\RS_FIXS_Applications\dev\apps"


def _configs():
    paths = glob.glob(os.path.join(ROOT, "tests", "**", "*.yaml"), recursive=True)
    paths += glob.glob(os.path.join(APP_ROOT, "**", "config*.yaml"), recursive=True)
    out = []
    for p in sorted(paths):
        try:
            with open(p, encoding="utf-8") as f:
                doc = yaml.safe_load(f)
        except (yaml.YAMLError, UnicodeDecodeError, OSError):
            continue
        if isinstance(doc, dict) and any(s in doc for s in SECTIONS):
            out.append(p)
    return out


CONFIGS = _configs()
L2 = """\
# Roosevelt L2
SimulationSetup:
  EnableRealSim: true
  SelectedTrafficSimulator: "SUMO"
  WarmUpUntilEgoEntry: true
  VehicleMessageField: [id, type, speed,
     positionX, positionY, speedDesired]
  TrafficSimulatorIP: "127.0.0.1"
  TrafficSimulatorPort: 1337   # TraCI
SumoSetup:
  SpeedMode: 31   # 31: default mode
ApplicationSetup:
  EnableApplicationLayer: true
  VehicleSubscription:
  - type: "ego"
    attribute: {all: ["true"], radius: [0]}
    ip: ["127.0.0.1"]
    port: [4430]
  - type: "ego"
    attribute: {all: ["true"]}
    ip: ["127.0.0.1"]
    port: [4440]
  SignalSubscription:
  - type: "intersection"
    attribute: {all: ["true"]}
    ip: ["127.0.0.1"]
    port: [4430]
XilSetup:
  EnableXil: false
  VehicleSubscription:
  - type: "ego"
    attribute: {id: ["ego"], radius: [0]}
    ip: ["127.0.0.1"]
    port: [4420]
EgoSetup:
  Dynamics: virenv
  Id: ego
CarlaSetup:
  EnableCosimulation: true
  CarlaServerPort: 2000
  CarlaClientPort: 4440
  CarlaTimeStep: 0.05
"""


def test_field_list_matches_the_protocol():
    import MsgHelper
    assert list(sm.MESSAGE_FIELDS) == list(MsgHelper.MsgHelper().vehicle_msg_field_valid)


@pytest.mark.parametrize("path", CONFIGS, ids=lambda p: os.path.relpath(p, ROOT) if p.startswith(ROOT) else os.path.basename(os.path.dirname(p)) + "/" + os.path.basename(p))
def test_every_config_loads_and_round_trips(path):
    with open(path, encoding="utf-8", newline="") as f:
        text = f.read()
    m = sm.ScenarioModel(text, path)
    blocks, wires = m.graph()
    assert {"traffic", "hub"} <= {b.id for b in blocks}
    m.checks()
    assert not m.dirty and m.rendered() == text
    # An edit that is undone renders back to the same bytes.
    m.set("SimulationSetup", "TrafficSimulatorPort", 4999)
    assert m.dirty
    out = m.rendered()
    assert yaml.safe_load(out)["SimulationSetup"]["TrafficSimulatorPort"] == 4999
    m.revert()
    assert m.rendered() == text


@pytest.mark.parametrize("path", CONFIGS[:40], ids=lambda p: os.path.basename(p))
def test_wire_edits_read_back_on_real_configs(path):
    m = sm.ScenarioModel.load(path)
    comments = sum(1 for ln in m.text.splitlines() if ln.strip().startswith("#"))
    for w in [w for w in m.graph()[1] if not w.side]:
        new_id = m.set_endpoint(w.id, w.ip, 5999)
        assert m.wire(new_id) is not None
        out = m.rendered()
        assert sum(1 for ln in out.splitlines() if ln.strip().startswith("#")) == comments
        assert len(m.changed_lines()) <= 2 * len(w.refs) + 1
        m.revert()
    m.add_block("app")
    m.add_block("datalog")
    out = m.rendered()
    assert yaml.safe_load(out) == m.doc


def test_l2_graph():
    m = sm.ScenarioModel(L2)
    blocks, wires = m.graph()
    ids = {b.id for b in blocks}
    assert {"traffic", "hub", "carla", "app:4430", "xil:4420"} <= ids
    w = {x.id: x for x in wires}
    assert w["w:ApplicationSetup:127.0.0.1:4440"].b == "carla"
    app = w["w:ApplicationSetup:127.0.0.1:4430"]
    assert app.label == ":4430 · veh + sig" and len(app.refs) == 2
    assert not w["w:XilSetup:127.0.0.1:4420"].enabled
    assert next(b for b in blocks if b.id == "carla").subtitle.endswith("drives the ego")


def test_scalar_edit_changes_one_line_and_keeps_its_comment():
    m = sm.ScenarioModel(L2)
    m.set("SimulationSetup", "TrafficSimulatorPort", 1400)
    m.set("SumoSetup", "SpeedMode", 32)
    old, new = L2.splitlines(), m.rendered().splitlines()
    diff = [(a, b) for a, b in zip(old, new) if a != b]
    assert len(old) == len(new)
    assert diff == [("  TrafficSimulatorPort: 1337   # TraCI", "  TrafficSimulatorPort: 1400   # TraCI"),
                    ("  SpeedMode: 31   # 31: default mode", "  SpeedMode: 32   # 31: default mode")]


def test_quoted_strings_keep_their_quotes():
    m = sm.ScenarioModel(L2)
    m.set("SimulationSetup", "TrafficSimulatorIP", "10.0.0.2")
    assert '  TrafficSimulatorIP: "10.0.0.2"' in m.rendered().splitlines()


def test_endpoint_moves_only_that_client():
    m = sm.ScenarioModel(L2)
    new = m.set_endpoint("w:ApplicationSetup:127.0.0.1:4430", "127.0.0.1", 4450)
    assert new == "w:ApplicationSetup:127.0.0.1:4450"
    doc = yaml.safe_load(m.rendered())
    subs = doc["ApplicationSetup"]["VehicleSubscription"]
    assert [s["port"] for s in subs] == [[4450], [4440]]
    assert doc["ApplicationSetup"]["SignalSubscription"][0]["port"] == [4450]
    text = m.rendered()
    assert "# Roosevelt L2" in text and "TrafficSimulatorPort: 1337   # TraCI" in text
    assert text.split("XilSetup:")[1] == L2.split("XilSetup:")[1]


def test_carla_wire_port_moves_carla_client_port():
    m = sm.ScenarioModel(L2)
    m.set_endpoint("w:ApplicationSetup:127.0.0.1:4440", "127.0.0.1", 4460)
    assert m.get("CarlaSetup", "CarlaClientPort") == 4460
    assert any(c[0] == "ok" and "4460" in c[1] for c in m.checks())


def test_multiline_flow_list_keeps_order_and_wrapping():
    m = sm.ScenarioModel(L2)
    m.set_fields(m.fields() + ["heading"])
    text = m.rendered()
    doc = yaml.safe_load(text)
    assert doc["SimulationSetup"]["VehicleMessageField"] == \
        ["id", "type", "speed", "positionX", "positionY", "speedDesired", "heading"]
    assert "  VehicleMessageField: [id, type, speed," in text.splitlines()
    assert all(len(ln) <= 41 for ln in text.splitlines()[5:7])
    assert doc["SimulationSetup"]["TrafficSimulatorIP"] == "127.0.0.1"
    assert len(text.splitlines()) - len(L2.splitlines()) in (0, 1)


def test_add_and_remove_subscriptions():
    m = sm.ScenarioModel(L2)
    wid = "w:ApplicationSetup:127.0.0.1:4430"
    m.add_sub(wid, "DetectorSubscription")
    assert m.wire(wid).label == ":4430 · veh + sig + det"
    doc = yaml.safe_load(m.rendered())
    assert doc["ApplicationSetup"]["DetectorSubscription"][0]["port"] == [4430]
    m.remove_sub("ApplicationSetup", "DetectorSubscription", 0)
    m.update_sub("ApplicationSetup", "VehicleSubscription", 0, "link", {"id": ["e1"]})
    doc = yaml.safe_load(m.rendered())
    assert doc["ApplicationSetup"]["VehicleSubscription"][0]["attribute"] == {"id": ["e1"]}


def test_shared_subscription_loses_only_one_port():
    text = L2.replace("port: [4430]\n  - type: \"ego\"\n    attribute: {all: [\"true\"]}",
                      "port: [4430, 4470]\n  - type: \"ego\"\n    attribute: {all: [\"true\"]}")
    text = text.replace('ip: ["127.0.0.1"]\n    port: [4430, 4470]',
                        'ip: ["127.0.0.1", "127.0.0.1"]\n    port: [4430, 4470]')
    m = sm.ScenarioModel(text)
    assert m.wire("w:ApplicationSetup:127.0.0.1:4470") is not None
    m.delete("w:ApplicationSetup:127.0.0.1:4470")
    doc = yaml.safe_load(m.rendered())
    assert doc["ApplicationSetup"]["VehicleSubscription"][0]["port"] == [4430]


def test_palette_drop_wires_clients_to_the_next_free_port():
    m = sm.ScenarioModel(L2)
    assert m.add_block("app") == "w:ApplicationSetup:127.0.0.1:4450"
    assert m.add_block("xil") == "w:XilSetup:127.0.0.1:4460"
    assert m.add_block("carla") == "carla"
    m.add_block("view")
    m.add_block("datalog")
    doc = yaml.safe_load(m.rendered())
    assert doc["XilSetup"]["EnableXil"] is True
    assert doc["ViewSetup"]["Views"][0]["Type"] == "chase"
    assert doc["DataLogSetup"]["EnableDataLog"] is True
    assert "# Roosevelt L2" in m.rendered()


def test_carla_on_a_traffic_only_scenario():
    m = sm.ScenarioModel("SimulationSetup:\n  SelectedTrafficSimulator: SUMO\n")
    assert m.add_block("carla") == "carla"
    doc = yaml.safe_load(m.rendered())
    port = doc["CarlaSetup"]["CarlaClientPort"]
    assert doc["ApplicationSetup"]["VehicleSubscription"][0]["port"] == [port]
    assert not [c for c in m.checks() if c[0] == "error" and "CarlaClientPort" in c[1]]


def test_carla_is_one_block():
    """Server and bridge are one CARLA: no second block, no server wire, one switch."""
    m = sm.ScenarioModel(L2)
    blocks, wires = m.graph()
    assert [b.id for b in blocks if b.kind.startswith("carla")] == ["carla"]
    assert not [w for w in wires if "carla_server" in (w.a, w.b, w.id)]
    carla = m.block("carla")
    assert carla.toggle == ("CarlaSetup", "EnableCosimulation", True) and carla.deletable
    assert any(c[2] == "carla" and "CARLA server" in c[1] for c in m.checks())


def test_every_block_that_can_be_off_has_one_switch():
    text = L2 + "CarMakerSetup:\n  EnableCosimulation: true\n  CarMakerPort: 7331\n" \
                "DataLogSetup:\n  EnableDataLog: true\n"
    m = sm.ScenarioModel(text)
    toggles = {b.kind: b.toggle for b in m.graph()[0]}
    assert toggles["carla"][:2] == ("CarlaSetup", "EnableCosimulation")
    assert toggles["carmaker"][:2] == ("CarMakerSetup", "EnableCosimulation")
    assert toggles["xil"][:2] == ("XilSetup", "EnableXil")
    assert toggles["app"][:2] == ("ApplicationSetup", "EnableApplicationLayer")
    assert toggles["datalog"][:2] == ("DataLogSetup", "EnableDataLog")
    assert toggles["hub"] is None and toggles["traffic"] is None
    fixed = {b.id: b.fixed for b in m.graph()[0] if not b.deletable}
    assert set(fixed) == {"traffic", "hub"} and all(fixed.values())


@pytest.mark.parametrize("bid,key", [("carla", ("CarlaSetup", "EnableCosimulation")),
                                     ("xil:4420", ("XilSetup", "EnableXil")),
                                     ("app:4430", ("ApplicationSetup", "EnableApplicationLayer"))])
def test_switch_changes_one_line_and_switching_back_is_byte_identical(bid, key):
    m = sm.ScenarioModel(L2)
    was = m.is_on(bid)
    assert m.set_enabled(bid, not was)
    assert m.is_on(bid) is (not was) and m.get(*key) is (not was)
    assert len(m.changed_lines()) == 1
    m.set_enabled(bid, was)
    assert not m.dirty and m.rendered() == L2
    assert not m.set_enabled("hub", False) and not m.set_enabled("traffic", False)


def test_switched_off_carla_dims_its_link_and_its_data_log():
    m = sm.ScenarioModel(L2 + "DataLogSetup:\n  EnableDataLog: true\n")
    m.set_enabled("carla", False)
    w = {x.id: x for x in m.graph()[1]}
    assert not w["w:ApplicationSetup:127.0.0.1:4440"].enabled and not w["w:datalog"].enabled
    assert not m.block("carla").enabled


def test_delete_removes_in_one_step_and_says_what():
    m = sm.ScenarioModel(L2)
    eff = m.delete_effects("carla")
    assert eff[0].startswith("the whole CarlaSetup section")
    assert eff[1:] == ["ApplicationSetup: 1 vehicle subscription on port 4440"]
    assert m.delete("carla")
    doc = yaml.safe_load(m.rendered())
    assert "CarlaSetup" not in doc
    assert m.wire("w:ApplicationSetup:127.0.0.1:4440") is None
    assert doc["ApplicationSetup"]["EnableApplicationLayer"] is True
    assert m.delete_effects("hub") == [] and m.delete_effects("w:traffic") == []
    assert not m.delete("hub") and not m.delete("traffic")


def test_delete_keeps_the_required_layer_switches():
    m = sm.ScenarioModel(L2)
    m.delete("xil:4420")
    m.delete("app:4430")
    doc = yaml.safe_load(m.rendered())
    assert doc["XilSetup"]["EnableXil"] is False
    assert doc["ApplicationSetup"]["EnableApplicationLayer"] is True
    assert not [c for c in m.checks() if "TrafficLayer refuses" in c[1]]


def test_missing_layer_switch_is_an_error_and_adding_a_client_sets_it():
    m = sm.ScenarioModel("SimulationSetup:\n  SelectedTrafficSimulator: SUMO\n")
    assert sum("TrafficLayer refuses" in c[1] for c in m.checks() if c[0] == "error") == 2
    m.add_block("app")
    assert not [c for c in m.checks() if "TrafficLayer refuses" in c[1]]
    assert m.get("XilSetup", "EnableXil") is False


def test_remote_carla_server_says_so():
    m = sm.ScenarioModel(L2.replace("  CarlaServerPort: 2000", "  CarlaServerIP: 10.1.2.3\n  CarlaServerPort: 2000"))
    assert "on 10.1.2.3" in m.block("carla").subtitle
    assert sm.is_local("127.0.0.1") and sm.is_local("localhost") and not sm.is_local("10.1.2.3")


def test_auto_layout_has_no_overlaps_and_hangs_extras_under_their_source():
    text = L2 + "DataLogSetup:\n  EnableDataLog: true\nViewSetup:\n  Views:\n" \
                "  - {Name: chase, Type: chase, Target: ego}\n"
    m = sm.ScenarioModel(text)
    blocks, wires = m.graph()
    bw, bh = 190, 60
    pos = sm.auto_layout(blocks, wires, bw, bh)
    assert set(pos) == {b.id for b in blocks}
    boxes = list(pos.items())
    for i, (a, (ax, ay)) in enumerate(boxes):
        for b, (bx, by) in boxes[i + 1:]:
            assert abs(ax - bx) >= bw or abs(ay - by) >= bh, (a, b)
    assert pos["traffic"][0] == pos["hub"][0] and pos["traffic"][1] < pos["hub"][1]
    assert pos["datalog"][0] == pos["carla"][0] and pos["datalog"][1] > pos["carla"][1]
    m.delete("carla")
    blocks, wires = m.graph()
    pos = sm.auto_layout(blocks, wires, bw, bh)
    assert pos["views"][0] == pos["hub"][0] and pos["views"][1] > pos["hub"][1]


def test_checks():
    m = sm.ScenarioModel(L2)
    assert not [c for c in m.checks() if c[0] == "error"]
    assert any(c[0] == "info" and "XIL is switched off" in c[1] for c in m.checks())
    m.set("SimulationSetup", "TrafficSimulatorPort", 4430)
    assert any(c[0] == "error" and c[1].startswith("Port 4430 is used by") for c in m.checks())
    m.revert()
    m.set("CarlaSetup", "CarlaClientPort", 4999)
    assert any(c[0] == "error" and "CarlaClientPort 4999" in c[1] for c in m.checks())
    m.revert()
    m.set_fields(["id", "type", "speed"])
    assert any(c[0] == "error" and "speedDesired or accelerationDesired" in c[1] for c in m.checks())
    m.revert()
    m.set("SimulationSetup", "WarmUpTime", 100)
    assert any(c[0] == "error" and "mutually exclusive" in c[1] for c in m.checks())
    m.revert()
    m.set("EgoSetup", "Dynamics", "xil")
    assert any(c[0] == "error" and "Dynamics" in c[1] for c in m.checks())
    m.revert()
    m.set("CarlaSetup", "CarlaTimeStep", 0.03)
    assert any(c[0] == "warning" and "CarlaTimeStep" in c[1] for c in m.checks())


def test_save_writes_in_place(tmp_path):
    p = tmp_path / "config.yaml"
    p.write_bytes(L2.replace("\n", "\r\n").encode())
    m = sm.ScenarioModel.load(str(p))
    assert m.rendered() == L2.replace("\n", "\r\n")
    m.set("SumoSetup", "SpeedMode", 0)
    m.save()
    raw = p.read_bytes().decode()
    assert "\r\n" in raw and "  SpeedMode: 0   # 31: default mode\r\n" in raw
    assert not m.dirty
    out = tmp_path / "copy.yaml"
    m.set("SumoSetup", "SpeedMode", 7)
    m.save(str(out))
    assert yaml.safe_load(out.read_text())["SumoSetup"]["SpeedMode"] == 7


def test_null_list_and_odd_item_indent_survive():
    text = ("XilSetup:\n    EnableXil: true\n    VehicleSubscription: \n    -   type: ego\n"
            "        attribute: {id: ['egoCm123'], radius: [100]} \n        ip: [\"127.0.0.1\"]\n"
            "        port: [7890]\nApplicationSetup:\n    EnableApplicationLayer: false\n"
            "    VehicleSubscription: \n")
    m = sm.ScenarioModel(text)
    assert m.rendered() == text
    m.set_endpoint("w:XilSetup:127.0.0.1:7890", "127.0.0.1", 7891)
    out = m.rendered()
    assert "    -   type: ego" in out and "        port: [7891]" in out
    assert out.endswith("ApplicationSetup:\n    EnableApplicationLayer: false\n    VehicleSubscription: \n")


def test_comments_inside_a_subscription_list_survive_an_edit():
    text = ("ApplicationSetup:\n  EnableApplicationLayer: true\n  VehicleSubscription:\n"
            "    # the eco controller\n  - type: \"ego\"\n    attribute: {all: [\"true\"]}\n"
            "    ip: [\"127.0.0.1\"]\n    port: [4430]   # advisory\n\n    # the bridge\n"
            "  - type: \"ego\"\n    attribute: {all: [\"true\"]}\n    ip: [\"127.0.0.1\"]\n"
            "    port: [4440]\n")
    m = sm.ScenarioModel(text)
    m.set_endpoint("w:ApplicationSetup:127.0.0.1:4430", "127.0.0.1", 4450)
    out = m.rendered()
    assert out == text.replace("port: [4430]   # advisory", "port: [4450]   # advisory")


def test_layout_lives_outside_the_repo(tmp_path, monkeypatch):
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    monkeypatch.setenv("HOME", str(tmp_path))
    sm.save_layout(r"C:\x\config.yaml", {"hub": (10.4, 20.6)})
    assert sm.load_layout(r"C:\x\config.yaml") == {"hub": (10, 21)}
    assert sm.layout_path(r"C:\x\config.yaml").startswith(str(tmp_path))
    with open(sm.layout_path(r"C:\x\config.yaml"), "w", encoding="utf-8") as f:
        f.write('{"hub": [1, 2], "carla_server": [3, 4]}')     # an older layout: ignored
    assert sm.load_layout(r"C:\x\config.yaml") == {}


@pytest.mark.parametrize("key", [t[0] for t in sm.TEMPLATES])
def test_every_template_is_a_clean_scenario(key):
    m = sm.ScenarioModel.new(key)
    assert m.path is None and m.name and not m.dirty
    assert not [c for c in m.checks() if c[0] in ("error", "warning")]
    ids = {b.id for b in m.graph()[0]}
    assert {"traffic", "hub"} <= ids
    assert ("carla" in ids) == ("carla" in key)
    assert any(b.startswith("app:") for b in ids) == key.endswith("app")
    assert m.rendered().startswith("# New scenario")


def test_undo_redo_steps_and_back_to_the_same_bytes():
    m = sm.ScenarioModel(L2)
    assert m.undo() is None and not m.commit()
    m.set_enabled("carla", False)
    m.commit("switch CARLA off")
    m.set("SimulationSetup", "SimulationEndTime", 3600)
    m.commit()
    assert m.undo_label == "change End time (s)"
    assert m.undo() == "change End time (s)" and m.redo_label == "change End time (s)"
    assert m.undo() == "switch CARLA off"
    assert not m.dirty and m.rendered() == L2 and m.undo_label is None
    assert m.redo() == "switch CARLA off" and m.get("CarlaSetup", "EnableCosimulation") is False
    m.add_block("app")
    m.commit("add Application")
    assert m.redo_label is None            # a new edit drops what could be redone
    m.undo()
    m.undo()
    assert m.rendered() == L2


def test_duplicate_makes_a_second_client_with_the_same_subscriptions():
    m = sm.ScenarioModel(L2)
    new = m.duplicate("app:4430")
    assert new == "app:4450" and m.block(new) is not None
    w = m.wire("w:ApplicationSetup:127.0.0.1:4450")
    assert sorted(r[1] for r in w.refs) == ["SignalSubscription", "VehicleSubscription"]
    assert m.subs("ApplicationSetup", "VehicleSubscription")[-1]["attribute"] == \
        {"all": ["true"], "radius": [0]}
    assert m.duplicate("xil:4420") == "xil:4460"
    assert m.duplicate("carla") is None and not m.can_duplicate("hub")
    assert yaml.safe_load(m.rendered()) == m.doc


def test_the_data_log_hangs_off_carla_only():
    log = "DataLogSetup:\n  EnableDataLog: true\n"
    on = sm.ScenarioModel(L2 + log)
    assert {w.id: w for w in on.graph()[1]}["w:datalog"].a == "carla"
    assert not on.block("datalog").warn
    assert not [c for c in on.checks() if "Data log" in c[1]]
    off = sm.ScenarioModel(L2 + log)
    off.set_enabled("carla", False)
    assert off.block("datalog").warn
    assert any(c[0] == "warning" and c[2] == "datalog" and "only the CARLA bridge" in c[1]
               for c in off.checks())
    none = sm.ScenarioModel(L2 + log)
    none.delete("carla")
    assert "w:datalog" not in {w.id for w in none.graph()[1]}
    assert any(c == ("warning", "Data log has no effect without CARLA: only the CARLA bridge "
                                "writes it", "datalog") for c in none.checks())
    none.set_enabled("datalog", False)
    assert not none.block("datalog").warn and not [c for c in none.checks() if "Data log" in c[1]]
