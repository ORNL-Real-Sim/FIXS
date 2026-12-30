"""A physics ego's front lands on the SUMO front it is spawned at, whatever its length.

    python -m pytest tests/Python/unit/test_ego_spawn_anchor.py
"""
from __future__ import annotations

import pytest

from CommonLib.VirEnv.IVirEnvBackend import Pose

carla = pytest.importorskip("carla", reason="needs the CARLA PythonAPI")
from Carla.VirEnv.BridgeHelper import BridgeHelper            # noqa: E402
from Carla.VirEnv.CarlaBackend import CarlaBackend            # noqa: E402


class _Actor:
    id = 401

    def __init__(self, tf, halfLength):
        self.tf = tf
        self.bounding_box = carla.BoundingBox(
            carla.Location(0, 0, 0), carla.Vector3D(halfLength, 1.0, 0.8))

    def set_transform(self, tf):
        self.tf = tf

    def set_simulate_physics(self, on):
        pass


class _World:
    def __init__(self, halfLength):
        self.halfLength = halfLength
        self.actor = None

    def try_spawn_actor(self, bp, tf):
        self.actor = _Actor(tf, self.halfLength)
        return self.actor


class _BpLib:
    def find(self, bpId):
        return object()


@pytest.mark.parametrize("halfLength", [2.296, 2.358, 2.602])
def test_the_front_lands_on_the_spawn_pose(halfLength):
    b = CarlaBackend.__new__(CarlaBackend)
    b._world = _World(halfLength)
    b._bpLib = _BpLib()
    b._egoActor = None
    start = Pose(x=0.54, y=1062.82, z=181.56, headingDeg=77.7)
    assert b.spawnEgo('vehicle.test', start, 8000) == 401

    actor = b._world.actor
    front = BridgeHelper.map_transfrom_Carla_to_Sumo(actor.tf, actor.bounding_box.extent)
    assert front.location.x == pytest.approx(start.x, abs=1e-4)
    assert front.location.y == pytest.approx(start.y, abs=1e-4)
