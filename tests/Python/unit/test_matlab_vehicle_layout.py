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
