"""carla.json keeps the folders of every CARLA mode used before, and the usual places are
searched for installs, so switching source <-> packaged never loses a path."""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "cosim"))
import env_setup  # noqa: E402


def _cfg(monkeypatch, tmp_path):
    path = tmp_path / "carla.json"
    monkeypatch.setattr(env_setup, "CONFIG_DIR", str(tmp_path))
    monkeypatch.setattr(env_setup, "CONFIG_PATH", str(path))
    return path


def test_switching_mode_keeps_the_other_folder(monkeypatch, tmp_path):
    path = _cfg(monkeypatch, tmp_path)
    env_setup.save_config({"mode": "source", "carla_root": "C:/Carla", "ue4_root": "C:/UE4",
                           "carla_res": "1280x720"})
    env_setup.save_config({"mode": "packaged", "carla_root": "C:/CARLA_0.9.15"})
    doc = json.loads(path.read_text())
    assert doc["mode"] == "packaged" and doc["carla_res"] == "1280x720"
    assert doc["known"]["source"] == {"carla_root": "C:/Carla", "ue4_root": "C:/UE4"}
    assert doc["known"]["packaged"] == {"carla_root": "C:/CARLA_0.9.15"}
    env_setup.save_config({"mode": "client"})
    assert set(json.loads(path.read_text())["known"]) == {"source", "packaged"}


def test_installs_are_found_two_levels_down(tmp_path):
    pkg = tmp_path / "tools" / "CARLA_0.9.15" / "WindowsNoEditor"
    pkg.mkdir(parents=True)
    (pkg / ("CarlaUE4.exe" if os.name == "nt" else "CarlaUE4.sh")).write_text("")
    if os.name != "nt":
        (tmp_path / "tools" / "CARLA_0.9.15" / "LinuxNoEditor").mkdir()
        (tmp_path / "tools" / "CARLA_0.9.15" / "LinuxNoEditor" / "CarlaUE4.sh").write_text("")
    src = tmp_path / "tools" / "Carla" / "Unreal" / "CarlaUE4"
    src.mkdir(parents=True)
    (src / "CarlaUE4.uproject").write_text("")
    found = env_setup.find_carla_installs([str(tmp_path / "tools")])
    assert found["packaged"] == [os.path.normpath(str(tmp_path / "tools" / "CARLA_0.9.15"))]
    assert found["source"][0]["carla_root"] == os.path.normpath(str(tmp_path / "tools" / "Carla"))
