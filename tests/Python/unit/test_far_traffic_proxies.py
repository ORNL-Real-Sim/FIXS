"""Far traffic drawn as static car meshes: CarlaSetup.FarTrafficProxyRadius.

A vehicle actor costs every world.tick by existing; a static.prop.mesh does not. With
the radius set, a vehicle beyond it from every focus point (physics ego, pinned ids,
spectator) is shown by a proxy mesh, and one inside by a vehicle actor. These tests
hold the handover rules: one representation per vehicle per tick, the swap inside the
one batch the tick renders, pinned vehicles never proxied, and radius 0 unchanged.

    python -m pytest tests/Python/unit/test_far_traffic_proxies.py
"""
from __future__ import annotations

import pytest

from CommonLib.VirEnv.IVirEnvBackend import kNoHandle, Pose

carla = pytest.importorskip("carla", reason="needs the CARLA PythonAPI")
from Carla.VirEnv.BridgeHelper import BridgeHelper              # noqa: E402
from Carla.VirEnv.CarlaBackend import (CarlaBackend, kClientTimeoutS,  # noqa: E402
                                        kMeshLoadTimeoutS)
from Carla.VirEnv.FarTraffic import (PROXY_BLUEPRINT, NearFar,  # noqa: E402
                                     kProxyRole, proxyMeshFor)


class _Bp:
    def __init__(self, bpId):
        self.id = bpId
        self.attrs = {}

    def has_attribute(self, name):
        return name in ('role_name', 'mesh_path', 'color')

    def set_attribute(self, name, value):
        self.attrs[name] = value


class _BpLib:
    def find(self, bpId):
        return _Bp(bpId)


class _Actor:
    _next = 100

    def __init__(self, bpId, extentX=2.4, attrs=None):
        _Actor._next += 1
        self.id = _Actor._next
        self.type_id = bpId
        self.attributes = dict(attrs or {})
        self.collisions = True
        self.bounding_box = carla.BoundingBox(carla.Location(0.1, 0, 0.8),
                                              carla.Vector3D(extentX, 1.0, 0.8))

    def set_simulate_physics(self, on):
        pass

    def set_collisions(self, on):
        self.collisions = on

    def destroy(self):
        pass

    def get_location(self):
        return carla.Location(0, 0, 0)


class _Res:
    def __init__(self, actor_id, error=''):
        self.actor_id = actor_id
        self.error = error


class _World:
    def __init__(self, emptyMesh=''):
        self.vehicles = []           # blueprint ids handed to try_spawn_actor
        self.byId = {}
        self.emptyMesh = emptyMesh   # a mesh_path that loads no geometry

    def get_blueprint_library(self):
        return _BpLib()

    def get_map(self):
        return None

    def try_spawn_actor(self, bp, _tf):
        a = _Actor(bp.id)
        self.vehicles.append(bp.id)
        self.byId[a.id] = a
        return a

    def get_actors(self, ids):
        return [self.byId[i] for i in ids if i in self.byId]


class _Client:
    """Records every batch; answers a spawn batch with new proxy ids."""

    def __init__(self, world):
        self.world = world
        self.batches = []
        self.timeout = None
        self.batchTimeouts = []

    def set_timeout(self, seconds):
        self.timeout = seconds

    def apply_batch_sync(self, cmds, _flag):
        self.batches.append(list(cmds))
        self.batchTimeouts.append(self.timeout)
        out = []
        for c in cmds:
            if isinstance(c, _Spawn):
                a = _Actor(c.bp.id, extentX=2.0, attrs=c.bp.attrs)
                if c.bp.attrs.get('mesh_path') == self.world.emptyMesh:
                    inf = float('inf')
                    a.bounding_box = carla.BoundingBox(carla.Location(0, 0, 0),
                                                       carla.Vector3D(-inf, -inf, -inf))
                self.world.byId[a.id] = a
                out.append(_Res(a.id))
        return out


class _Spawn:
    def __init__(self, bp, tf):
        self.bp, self.tf, self.then_ = bp, tf, []

    def then(self, cmd):
        self.then_.append(cmd)
        return self


@pytest.fixture
def spawnCmd(monkeypatch):
    # A real SpawnActor needs a server-made ActorBlueprint; record what was asked instead.
    monkeypatch.setattr(carla.command, 'SpawnActor', _Spawn)


def _pose(x):
    """A vehicle heading east (FIXS heading 90) at x on the SUMO x axis."""
    return Pose(x=x, y=0.0, z=0.0, headingDeg=90.0, gradeRad=0.0)


def _setup(radius=100.0, pinned=('ego',), emptyMesh=''):
    """The driver's order: enable, then the first step's pool init, flush, tick."""
    world = _World(emptyMesh)
    client = _Client(world)
    be = CarlaBackend(world, client, False, False)
    be.enableFarTrafficProxies(radius, pinnedIds=pinned)
    be.initTrafficPool()
    be.flushBatch()
    be.noteWorldTicked()
    return world, client, be


def _step(be, poses):
    """One tick: set every pose, flush; returns the commands of the main batch."""
    for h, p in poses.items():
        be.setVehiclePose(h, p)
    be._client.batches.clear()
    be.flushBatch()
    return be._client.batches


def _kinds(batch):
    return ['spawn' if isinstance(c, _Spawn) else type(c).__name__ for c in batch]


def _meshOf(vehId, vClass='passenger'):
    return proxyMeshFor(BridgeHelper.map_Sumo_vClass_to_Carla_blueprintId(vClass, vehId), vClass)


def _sameMesh(mesh, n, start=2):
    """n vehicle ids whose drawn blueprint has this body."""
    out = []
    k = start
    while len(out) < n:
        if _meshOf('v%d' % k) == mesh:
            out.append('v%d' % k)
        k += 1
    return out


def _movedIds(batch):
    return [c.actor_id for c in batch if type(c).__name__ == 'ApplyTransform']


# --------------------------------------------------------------------------
def test_every_bridge_blueprint_has_its_own_mesh():
    """The fallback is for blueprints FIXS does not deal; every one it deals is mapped."""
    from Carla.VirEnv import FarTraffic
    for vClass, pool in BridgeHelper._BY_VCLASS.items():
        for bpId in pool:
            if vClass == 'pedestrian':
                assert proxyMeshFor(bpId, vClass) == ''
            else:
                assert bpId in FarTraffic._MESH, bpId
                assert proxyMeshFor(bpId, vClass).startswith('/Game/')


def test_near_far_hysteresis():
    nf = NearFar(100.0, hysteresis=10.0)
    focus = [(0.0, 0.0)]
    assert nf.near(99.0, 0.0, focus, wasNear=False)
    assert not nf.near(105.0, 0.0, focus, wasNear=False)     # not yet in
    assert nf.near(105.0, 0.0, focus, wasNear=True)          # not yet out
    assert not nf.near(111.0, 0.0, focus, wasNear=True)
    assert not nf.near(0.0, 0.0, [], wasNear=True)           # no focus: everything far


def test_radius_zero_is_todays_backend():
    world, client, be = _setup(radius=0.0)
    h = be.spawnVehicle('car', 'passenger', _pose(5000.0), 'v1')
    assert h != kNoHandle and be.actorOf(h).id == h          # the handle is the actor id
    batches = _step(be, {h: _pose(5000.0)})
    assert [_kinds(b) for b in batches] == [['ApplyTransform']]
    assert _movedIds(batches[0]) == [h]


def test_one_proxy_per_body_is_made_up_front_and_measured(spawnCmd):
    world, client, be = _setup()
    meshes = set(proxyMeshFor(b, vc)
                 for vc, pool in BridgeHelper._BY_VCLASS.items() for b in pool) - {''}
    assert set(be._proxyFree) == meshes
    assert all(len(v) == 1 for v in be._proxyFree.values())
    assert set(be._meshInfo) == meshes
    a = world.byId[be._proxyFree[_meshOf('v1')][0]]
    assert a.attributes['role_name'] == kProxyRole
    assert float(a.attributes['mass']) > 0          # else CARLA spawns the mesh Static: it never moves
    assert world.vehicles == []                     # no vehicle actor for any of it


def test_a_mesh_with_no_geometry_is_replaced(spawnCmd):
    bad = _meshOf('v1')
    world, client, be = _setup(emptyMesh=bad)
    assert bad not in be._meshInfo and bad not in be._proxyFree
    v = be.spawnVehicle('car', 'passenger', _pose(500.0), 'v1')
    assert be._far[v].mesh == proxyMeshFor('', 'passenger') != bad


def test_far_vehicle_is_a_proxy_not_an_actor(spawnCmd):
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    far = be.spawnVehicle('car', 'passenger', _pose(500.0), 'v1')
    assert world.vehicles == [BridgeHelper.map_Sumo_vClass_to_Carla_blueprintId('passenger', 'ego')]
    batches = _step(be, {ego: _pose(0.0), far: _pose(500.0)})
    assert len(batches) == 1                         # the pooled proxy: nothing to spawn
    pid = be._far[far].proxyId
    assert world.byId[pid].attributes['mesh_path'] == _meshOf('v1')
    assert be.actorOf(far) is None
    assert sorted(_movedIds(batches[0])) == sorted([be.actorOf(ego).id, pid])


def test_proxies_beyond_the_pool_are_spawned_in_one_batch(spawnCmd):
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    ids = _sameMesh(_meshOf('v1'), 3)
    hs = [be.spawnVehicle('car', 'passenger', _pose(500.0 + 10 * k), i) for k, i in enumerate(ids)]
    batches = _step(be, dict([(ego, _pose(0.0))] + [(h, _pose(500.0 + 10 * k)) for k, h in enumerate(hs)]))
    spawn, main = batches
    assert _kinds(spawn) == ['spawn', 'spawn']       # one from the pool, two made
    assert all(isinstance(c, carla.command.SetSimulatePhysics) for s in spawn for c in s.then_)
    assert set(_movedIds(main)) >= {be._far[h].proxyId for h in hs}


def test_crossing_in_swaps_in_one_batch(spawnCmd):
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    v = be.spawnVehicle('car', 'passenger', _pose(150.0), 'v1')
    _step(be, {ego: _pose(0.0), v: _pose(150.0)})
    proxy = be._far[v].proxyId
    batches = _step(be, {ego: _pose(0.0), v: _pose(90.0)})
    assert len(batches) == 1                         # no second RPC before the tick
    actor = be.actorOf(v)
    assert actor is not None
    moved = _movedIds(batches[0])
    assert actor.id in moved and proxy in moved      # actor onto the road, proxy parked
    park = [c for c in batches[0] if c.actor_id == proxy][0]
    assert park.transform.location.z < -100.0
    assert be._far[v].proxyId is None


def test_crossing_out_destroys_the_actor_in_the_same_batch(spawnCmd):
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    v = be.spawnVehicle('car', 'passenger', _pose(50.0), 'v1')
    _step(be, {ego: _pose(0.0), v: _pose(50.0)})
    actor = be.actorOf(v)
    assert actor is not None
    _step(be, {ego: _pose(0.0), v: _pose(105.0)})    # inside the hysteresis band
    assert be.actorOf(v) is actor
    batches = _step(be, {ego: _pose(0.0), v: _pose(120.0)})
    assert len(batches) == 1                         # the pooled proxy takes over
    destroyed = [c.actor_id for c in batches[0] if type(c).__name__ == 'DestroyActor']
    assert destroyed == [actor.id]
    assert be._far[v].proxyId in _movedIds(batches[0])
    assert be.actorOf(v) is None


def test_pinned_vehicle_is_never_proxied(spawnCmd):
    world, client, be = _setup(pinned=('ego', 'lead'))
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    lead = be.spawnVehicle('car', 'passenger', _pose(900.0), 'lead')
    _step(be, {ego: _pose(0.0), lead: _pose(900.0)})
    assert be.actorOf(lead) is not None
    assert be._far[lead].proxyId is None


def test_no_focus_yet_means_far(spawnCmd):
    """Before any pinned vehicle or spectator exists, nothing is near: the burst costs no actors."""
    world, client, be = _setup()
    v = be.spawnVehicle('car', 'passenger', _pose(0.0), 'v1')
    _step(be, {v: _pose(0.0)})
    assert be.actorOf(v) is None and be._far[v].proxyId is not None


def test_a_left_proxy_is_reused_not_respawned(spawnCmd):
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    first, second = _sameMesh(_meshOf('v1'), 2)
    a = be.spawnVehicle('car', 'passenger', _pose(500.0), first)
    _step(be, {ego: _pose(0.0), a: _pose(500.0)})
    proxy = be._far[a].proxyId
    be.despawnVehicle(a)
    b = be.spawnVehicle('car', 'passenger', _pose(600.0), second)
    batches = _step(be, {ego: _pose(0.0), b: _pose(600.0)})
    assert len(batches) == 1                         # nothing spawned
    assert be._far[b].proxyId == proxy


def test_proxy_lands_its_own_nose_on_the_fixs_front(spawnCmd):
    """The proxy is anchored by its mesh's box, not the vehicle blueprint's."""
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    v = be.spawnVehicle('car', 'passenger', _pose(500.0), 'v1')
    batches = _step(be, {ego: _pose(0.0), v: _pose(500.0)})
    pid = be._far[v].proxyId
    tf = [c for c in batches[0] if c.actor_id == pid][0].transform
    bb = world.byId[pid].bounding_box
    # heading east is CARLA yaw 0, so the box front is location.x + bbox.location.x + extent.x
    assert tf.location.x + bb.location.x + bb.extent.x == pytest.approx(500.0)
    assert tf.location.z + bb.location.z - bb.extent.z == pytest.approx(0.0)


def test_every_proxy_is_purely_visual(spawnCmd):
    """Collisions off on each proxy, the pooled ones and those spawned later; never on a vehicle."""
    world, client, be = _setup()
    ego = be.spawnVehicle('car', 'passenger', _pose(0.0), 'ego')
    ids = _sameMesh(_meshOf('v1'), 3)
    hs = [be.spawnVehicle('car', 'passenger', _pose(500.0 + 10 * k), i) for k, i in enumerate(ids)]
    _step(be, dict([(ego, _pose(0.0))] + [(h, _pose(500.0 + 10 * k)) for k, h in enumerate(hs)]))
    proxies = set(be._proxyHome)
    assert len(proxies) > len(be._meshInfo)          # the startup set plus the two spawned now
    assert all(world.byId[i].collisions is False for i in proxies)
    assert be.actorOf(ego).collisions is True


def test_mesh_probe_waits_out_a_cold_mesh_load_then_restores_the_timeout(spawnCmd):
    world, client, be = _setup()
    probe = next(i for i, b in enumerate(client.batches)
                 if b and all(isinstance(c, _Spawn) and c.bp.id == PROXY_BLUEPRINT for c in b))
    assert client.batchTimeouts[probe] == kMeshLoadTimeoutS
    assert client.timeout == kClientTimeoutS
