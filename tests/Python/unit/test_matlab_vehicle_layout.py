"""The Simulink block's vehicle record layout must match the Python/C++ one.

CommonLib/matlab/+fixs/+internal/vehicleLayout.m lists the fields in wire order with
their type; a field added to MsgHelper but not there would shift every following
field in the Simulink decode.
"""
import os
import re

from CommonLib.MsgHelper import MsgHelper

LAYOUT_M = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'CommonLib', 'matlab',
                        '+fixs', '+internal', 'vehicleLayout.m')


def test_matlab_layout_matches_msghelper():
    text = open(LAYOUT_M, encoding='utf-8').read()
    matlab = re.findall(r"'(\w+)',\s*'(\w)'", text)
    assert matlab == [tuple(x) for x in MsgHelper._VEH_LAYOUT]


READ_CONFIG_M = os.path.join(os.path.dirname(LAYOUT_M), 'readConfig.m')
CONFIG_CPP = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'CommonLib', 'ConfigHelper.cpp')


def test_matlab_default_fields_match_trafficlayer():
    # With no VehicleMessageField, the block must expect what TrafficLayer sends:
    # the C++ default list, less any name MsgHelper does not know (never packed).
    cpp = open(CONFIG_CPP, encoding='utf-8').read()
    cpp_list = re.search(r'SimulationSetup\.VehicleMessageField = \{([^}]*)\}', cpp).group(1)
    known = {name for name, _ in MsgHelper._VEH_LAYOUT}
    sent = {f for f in re.findall(r'"(\w+)"', cpp_list) if f in known}

    m = open(READ_CONFIG_M, encoding='utf-8').read()
    m_list = re.search(r"fields = \{(.*?)\};", m, re.S).group(1)
    assert set(re.findall(r"'(\w+)'", m_list)) == sent
