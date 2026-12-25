"""With no SimulationSetup.VehicleMessageField, every side must assume the same fields (#502).

Records carry no field names, so a client whose default differs from TrafficLayer's
misreads every record. TrafficLayer's default is the list in ConfigHelper.cpp.
"""
import os
import re

import yaml

from CommonLib.ConfigHelper import ConfigHelper, DEFAULT_VEHICLE_MESSAGE_FIELD
from CommonLib.MsgHelper import MsgHelper

ROOT = os.path.join(os.path.dirname(__file__), '..', '..', '..')


def cpp_default():
    text = open(os.path.join(ROOT, 'CommonLib', 'ConfigHelper.cpp'), encoding='utf-8').read()
    body = re.search(r'SimulationSetup\.VehicleMessageField = \{([^}]*)\}', text).group(1)
    return re.findall(r'"(\w+)"', body)


def test_python_default_is_the_cpp_default():
    assert DEFAULT_VEHICLE_MESSAGE_FIELD == cpp_default()


def test_every_default_field_is_packed():
    # A name MsgHelper does not know is silently never sent.
    known = {name for name, _ in MsgHelper._VEH_LAYOUT}
    assert set(cpp_default()) <= known


def test_python_config_without_the_key_gets_the_default(tmp_path):
    cfg = {
        'SimulationSetup': {'SelectedTrafficSimulator': 'SUMO'},
        'ApplicationSetup': {
            'EnableApplicationLayer': True,
            'VehicleSubscription': [{'type': 'ego', 'attribute': {'id': ['ego'], 'radius': [0]},
                                     'ip': ['127.0.0.1'], 'port': [2444]}]},
        'XilSetup': {'EnableXil': False},
    }
    f = tmp_path / 'config.yaml'
    f.write_text(yaml.safe_dump(cfg))
    ch = ConfigHelper()
    ch.getConfig(str(f))
    assert ch.simulation_setup['VehicleMessageField'] == DEFAULT_VEHICLE_MESSAGE_FIELD
    ch.simulation_setup['VehicleMessageField'].append('length')
    assert 'length' not in DEFAULT_VEHICLE_MESSAGE_FIELD


def test_legacy_matlab_default_matches():
    # RealSimInitSimulink.m knows the first 29 fields of the wire layout; its default
    # must turn on exactly the default fields among them.
    text = open(os.path.join(ROOT, 'CommonLib', 'RealSimInitSimulink.m'), encoding='utf-8').read()
    block = re.search(r"if ~isfield\(Config\.SimulationSetup, 'VehicleMessageField'\)(.*?)else", text, re.S).group(1)
    on = [1] * 29
    for idx in re.search(r"VehicleMessageFieldDefInputVec\(\[([\d ]+)\]\) = 0", block).group(1).split():
        on[int(idx) - 1] = 0
    legacy = [name for (name, _), bit in zip(MsgHelper._VEH_LAYOUT[:29], on) if bit]
    assert set(legacy) == set(cpp_default()) & {name for name, _ in MsgHelper._VEH_LAYOUT[:29]}
