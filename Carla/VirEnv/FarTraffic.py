"""Far-traffic proxies: which vehicles CARLA draws as a static car mesh instead of a vehicle actor.

CARLA charges every world.tick for each VEHICLE actor that exists, whether it moves
or not, while a static mesh actor costs almost nothing. So with
``CarlaSetup.FarTrafficProxyRadius`` > 0 the backend shows a vehicle as a
``static.prop.mesh`` of its body when it is farther than that radius from every
focus point (the ego, the views' targets, the CARLA window), and as a real vehicle
actor otherwise. This module is the carla-free half: the mesh for each blueprint
and the near/far decision.
"""

__all__ = ['PROXY_BLUEPRINT', 'kProxyRole', 'kProxyMassKg', 'kProxyHysteresisM', 'proxyMeshFor',
           'NearFar']

#: The blueprint every proxy is spawned from; its mesh_path picks the body.
PROXY_BLUEPRINT = 'static.prop.mesh'
#: Any mass > 0 makes CARLA spawn the mesh Movable; physics is switched off right after.
kProxyMassKg = '1000'
#: role_name stamped on each proxy, so a later run can find and clear what a crash left behind.
kProxyRole = 'fixs_far_proxy'
#: A proxy becomes a vehicle inside the radius and goes back only beyond radius + this.
kProxyHysteresisM = 10.0

_CAR = '/Game/Carla/Static/Car/4Wheeled/'
_PARKED = _CAR + 'ParkedVehicles/'


def _p(path):
    """'/Game/.../SM_X' -> '/Game/.../SM_X.SM_X', the object path mesh_path takes."""
    return '%s.%s' % (path, path.rsplit('/', 1)[1])


#: Blueprint -> body mesh shipped in CARLA 0.9.15's content. Where CARLA has no static
#: body for a model, or its body loads empty (SM_Etron, SM_Cybertruck_v2), the nearest
#: one in size and shape stands in.
_MESH = {
    'vehicle.audi.a2': _p(_CAR + 'AudiA2/SM_AudiA2'),
    'vehicle.audi.etron': _p(_CAR + 'BmwGranTourer/SM_BMWGrandTourer'),
    'vehicle.audi.tt': _p(_CAR + 'AudiTT/SM_AudiTT'),
    'vehicle.bmw.grandtourer': _p(_CAR + 'BmwGranTourer/SM_BMWGrandTourer'),
    'vehicle.chevrolet.impala': _p(_CAR + 'Chevrolet/SM_ChevroletImpala'),
    'vehicle.citroen.c3': _p(_CAR + 'Citroen/SM_Citroen_C3'),
    'vehicle.dodge.charger_2020': _p(_PARKED + 'Charger/SM_ChargerParked'),
    'vehicle.ford.crown': _p(_PARKED + 'FordCrown/SM_FordCrown_parked'),
    'vehicle.ford.mustang': _p(_CAR + 'Mustang/SM_Mustang_prop'),
    'vehicle.jeep.wrangler_rubicon': _p(_CAR + 'Jeep/SM_JeepWranglerRubicon'),
    'vehicle.lincoln.mkz_2017': _p(_CAR + 'LincolnMKZ2017/SM_LincolnMkz2017_prop'),
    'vehicle.lincoln.mkz_2020': _p(_PARKED + 'Lincoln/SM_LincolnParked'),
    'vehicle.mercedes.coupe': _p(_CAR + 'Mercedes/SM_MercedesBenzCoupeC'),
    'vehicle.mercedes.coupe_2020': _p(_PARKED + 'MercedesCCC/SM_MercedesCCC_Parked'),
    'vehicle.micro.microlino': _p(_CAR + 'BmwIsetta/SM_BMWIsetta'),
    'vehicle.mini.cooper_s': _p(_CAR + 'MIni/SM_MiniCooperS'),
    'vehicle.mini.cooper_s_2021': _p(_PARKED + 'Mini2021/SM_Mini2021_parked'),
    'vehicle.nissan.micra': _p(_CAR + 'Nissan_Micra/SM_NissanMicra'),
    'vehicle.nissan.patrol': _p(_CAR + 'Nissan_Patrol/SM_NissanPatrolST'),
    'vehicle.nissan.patrol_2021': _p(_PARKED + 'NissanPatrol2021/SM_NissanPatrol2021_parked'),
    'vehicle.seat.leon': _p(_CAR + 'Leon/SM_SeatLeon'),
    'vehicle.tesla.model3': _p(_PARKED + 'TeslaM3/SM_TeslaM3_parked'),
    'vehicle.toyota.prius': _p(_CAR + 'Leon/SM_SeatLeon'),
    'vehicle.carlamotors.carlacola': _p('/Game/Carla/Static/Truck/CarlaCola/SM_CarlaCola'),
    'vehicle.carlamotors.european_hgv': _p('/Game/Carla/Static/Truck/Truck/SM_Truck'),
    'vehicle.tesla.cybertruck': _p(_CAR + 'Cybertruck/SM_Cybertruck'),
    'vehicle.mercedes.sprinter': _p('/Game/Carla/Static/Truck/VolkswagenT2/SM_Van_VolkswagenT2_parked'),
    'vehicle.volkswagen.t2': _p('/Game/Carla/Static/Truck/VolkswagenT2/SM_Van_VolkswagenT2_parked'),
    'vehicle.volkswagen.t2_2021': _p(_PARKED + 'VolkswagenT2/SM_VolkswagenT2_2021_Parked'),
    'vehicle.mitsubishi.fusorosa': _p('/Game/Carla/Static/Truck/Truck/SM_Truck'),
    'vehicle.harley-davidson.low_rider': _p('/Game/Carla/Static/Motorcycle/Harley/SM_Harley'),
    'vehicle.kawasaki.ninja': _p('/Game/Carla/Static/Motorcycle/kawasakiNinja/SM_Kawasaki'),
    'vehicle.vespa.zx125': _p('/Game/Carla/Static/Motorcycle/Vespa/SM_Vespa'),
    'vehicle.yamaha.yzf': _p('/Game/Carla/Static/Motorcycle/Yamaha/SM_Yamaha'),
    'vehicle.bh.crossbike': _p('/Game/Carla/Static/Bicycle/Roadbike/SM_RoadBike'),
    'vehicle.diamondback.century': _p('/Game/Carla/Static/Bicycle/Roadbike/SM_RoadBike'),
    'vehicle.gazelle.omafiets': _p('/Game/Carla/Static/Bicycle/Roadbike/SM_RoadBike'),
    'vehicle.ford.ambulance': _p('/Game/Carla/Static/Truck/VolkswagenT2/SM_Van_VolkswagenT2_parked'),
    'vehicle.carlamotors.firetruck': _p('/Game/Carla/Static/Truck/Truck/SM_Truck'),
    'vehicle.dodge.charger_police': _p(_PARKED + 'Charger/SM_ChargerParked'),
    'vehicle.dodge.charger_police_2020': _p(_PARKED + 'Charger/SM_ChargerParked'),
}

#: A blueprint the table does not know (a library vehicle, a vType used as blueprint) by its vClass.
_BY_VCLASS = {
    'passenger': _MESH['vehicle.tesla.model3'],
    'truck': _MESH['vehicle.carlamotors.european_hgv'],
    'van': _MESH['vehicle.volkswagen.t2'],
    'bus': _MESH['vehicle.mitsubishi.fusorosa'],
    'motorcycle': _MESH['vehicle.yamaha.yzf'],
    'bicycle': _MESH['vehicle.bh.crossbike'],
    'emergency': _MESH['vehicle.ford.ambulance'],
}


def proxyMeshFor(bpId, vClass):
    """(string, string) -> mesh path, or '' when this vehicle is never proxied (pedestrians)."""
    mesh = _MESH.get(bpId)
    if mesh:
        return mesh
    if bpId.startswith('walker.') or vClass == 'pedestrian':
        return ''
    return _BY_VCLASS.get(vClass, _BY_VCLASS['passenger'])


class NearFar:
    """Near/far with hysteresis, on plan distance (x, y) to the nearest focus point."""

    def __init__(self, radius, hysteresis=kProxyHysteresisM):
        self.radius = float(radius)
        self._inSq = self.radius * self.radius
        out = self.radius + float(hysteresis)
        self._outSq = out * out

    def near(self, x, y, focus, wasNear):
        """(float, float, [(x, y)], bool) -> bool. No focus at all means everything is far."""
        limit = self._outSq if wasNear else self._inSq
        for fx, fy in focus:
            dx, dy = x - fx, y - fy
            if dx * dx + dy * dy < limit:
                return True
        return False
