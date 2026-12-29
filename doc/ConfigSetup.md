# Configuration Reference

The Real-Sim interface is configured through YAML files (for example `config.yaml`). Each top-level section maps directly to structures parsed in `CommonLib/ConfigHelper`. This document describes the supported keys, their defaults, and any special behaviour such as derived paths.

> **Path handling.** Unless stated otherwise, relative paths are resolved against the directory that contains the config file. The interface also accepts absolute paths.

## SimulationSetup

| Key | Type | Default | Notes |
| --- | --- | --- | --- |
| EnableRealSim | bool | true | Master switch for the interface. |
| EnableVerboseLog | bool | false | Enables detailed logging in TrafficLayer and companion tools. |
| EnableTimingReport | bool | false | TrafficLayer prints one line every 10 s of simulation time: wall ms per tick, the real-time factor, the split into SUMO step / reading SUMO / clients / writing SUMO, and each client's share with its relayed TraCI calls. A whole-run line follows at the end. Off, TrafficLayer still warns once per client whose relayed TraCI calls take more than 10% of the tick. |
| PublishSubscribedOnly | bool | false | TrafficLayer sends each client only the vehicles its own `VehicleSubscription` covers, instead of every client receiving every subscribed vehicle. A port subscribing `ego` at radius 0 then gets the ego alone even when another port subscribes `all`. Radius subscriptions are checked against that port's own radius, which needs `positionX`/`positionY` in `VehicleMessageField`; without them a vehicle inside the largest radius is delivered. SUMO only; CarMaker ports are unaffected. |
| SimulationEndTime | double | 90000 | End time (seconds). Large default keeps the session open until external shutdown. |
| EnableExternalDynamics | bool | false | When true, SUMO speed updates use `setPreviousSpeed` so acceleration limits are respected. |
| VehicleMessageField | string list | All supported fields | Controls which vehicle fields are exchanged. Provide a subset if bandwidth is a concern. Must include `id`, `speed`, and one of `speedDesired` or `accelerationDesired`. |
| SelectedTrafficSimulator | string | `"SUMO"` | Use `"SUMO"` or `"VISSIM"`. |
| TrafficSimulatorIP | string | `"127.0.0.1"` | Host for TraCI/VISSIM connections. |
| TrafficSimulatorPort | int | 1337 | Port for the selected simulator. |
| WarmUpUntilEgoEntry | bool | false | Run the traffic simulator with the FIXS boundary closed until the first subscribed ego is in the network. SUMO only. |
| WarmUpTime | double | 0 | Run the traffic simulator with the FIXS boundary closed until this **absolute** simulation time, in one batch step. SUMO only. |
| TrafficLayerIP | string | inferred | Defaults to the first vehicle subscription IP if not provided. |
| TrafficLayerPort | int | inferred | Defaults to the first vehicle subscription port if not provided. |

### Warm-up

XIL testing usually cares about the simulation only from the moment the ego is on the
road. A warm-up runs the traffic simulator up to that moment with the **FIXS boundary
closed**: no message reaches any client, and no client is accepted yet, so CARLA's map
load and CarMaker's start-up overlap the warm-up instead of queueing ahead of it. The
sockets are bound and listening the whole time, so a client's `connect()` succeeds
exactly as it always did — it simply gets no data until the warm-up ends.

Pick the trigger by who knows the entry time:

- `WarmUpUntilEgoEntry: true` — the warm-up ends when the first ego appears. Use this
  when a controller inserts the ego: the controller keeps owning the entry time and no
  number is duplicated in this file. The ids watched are the **union** of the by-id
  vehicle subscriptions in `ApplicationSetup` and `XilSetup`; with several egos the
  *first* to arrive ends the warm-up, because an ego on the road while the boundary is
  still closed would be driven by the traffic model rather than by its XIL.
- `WarmUpTime: <absolute simulation time>` — the warm-up ends at that time, reached in a
  single batch step. Use this when nothing else inserts the ego, i.e. the CarMaker path
  where TrafficLayer injects it and has to be told when. Note it is absolute simulation
  time, not a duration: a scenario that begins at 28800 warms up to, say, 28985.

The two are mutually exclusive: a batch step observes nothing on the way, so it cannot
also watch for an ego. Setting both warns and uses ego entry. Setting neither means no
warm-up — the interface syncs from the first step.

Both are SUMO-only today; TrafficLayer does not own the VISSIM clock (the DriverModel
DLL does), and a VISSIM config that sets either key is rejected at startup rather than
silently ignored.

> **Renamed (#86).** `SimulationMode` and `SimulationModeParameter` are gone —
> the "bitfield" never behaved like one (`5` was a duplicate of `4`, and `3`/`6`/`7`
> silently meant `0`). `SimulationMode: 1` becomes `WarmUpUntilEgoEntry: true`,
> `SimulationMode: 4` + `SimulationModeParameter: T` becomes `WarmUpTime: T`, and
> `SimulationMode: 0` means removing the key. No config in either FIXS or
> FIXS_Applications set them, so they are simply gone: an old config that still does is
> ignored like any other unknown key, and runs with no warm-up.

## SumoSetup

| Key | Type | Default | Notes |
| --- | --- | --- | --- |
| SpeedMode | int | 0 | Passed to `Vehicle::setSpeedMode` for each vehicle a client commands, once when it is first commanded and again only if it left the network and came back (SUMO keeps the mode until then). Common values: 31 (SUMO's default, all checks on), 32 (all checks off), 0 (most checks off, which is also what an absent key gives). |
| LaneChangeMode | int | -1 | Passed to `Vehicle::setLaneChangeMode` together with SpeedMode, and as rarely. -1 leaves SUMO's default; 512 allows strategic changes only, so the vehicle follows its route but never changes lane by choice. |
| EgoModesOnEntry | bool | false | When true, the ego also gets SpeedMode and LaneChangeMode as it enters the network, even when no client commands it (e.g. a baseline run that leaves SUMO to drive the ego). The ego is `EgoSetup.Id` plus every id a VehicleSubscription in ApplicationSetup or XilSetup names by `id`. Only the configured modes are applied: an absent SpeedMode leaves SUMO's default (31) rather than the 0 above, and LaneChangeMode -1 leaves SUMO's default. Not applied to an ego that CarMaker or the virtual environment drives, or with `EnableExternalDynamics: true`. A client that later commands the ego still applies SpeedMode/LaneChangeMode as above. |
| ExecutionOrder | int | 1 | Order passed to `Simulation::setOrder`. |
| EgoKeepRoute | int | 6 | `keepRoute` bitmask of the `Vehicle::moveToXY` that writes an externally driven ego (CarMaker, or CARLA under `EgoSetup.Dynamics: virenv`) into SUMO. Not used with `EnableExternalDynamics: true`. |
| EnableAutoLaunch | bool | false | When true, TrafficLayer starts SUMO automatically; otherwise it expects a running instance. |
| SumoConfigFile | string | `""` | Path to `.sumocfg` used when auto-launching. Relative paths resolved against config file directory. |
| NumClients | int | 1 | Number of SUMO clients negotiated during auto-launch. |
| RuntimeLibraryPath | string | `""` | Optional override for the SUMO runtime directory (DLL/.so path). |
| EnableTraciRelay | bool | false | Lets a client run TraCI commands on TrafficLayer's connection through `import fixs.sumo.traci as traci`. SUMO with a libtraci build only; rejected at startup otherwise. Experimental, so off by default — see `SUMOdoc.md`. |
| EnableGuiFollow | bool | false | sumo-gui tracks `GuiCenteredViewId` whenever it is in the network, the counterpart of `CarlaSetup.EnableSpectatorFollow`. No effect on headless `sumo`; TrafficLayer prints one line and carries on. |
| GuiCenteredViewId | string | `"ego"` | Vehicle id sumo-gui follows. |
| GuiZoom | double | 600 | sumo-gui zoom (%) set when following starts; changing it in the GUI afterwards is kept. |

These three keys are the short form of one sumo view; see [ViewSetup](#viewsetup).

When `RuntimeLibraryPath` is omitted the executable searches for the libsumo runtime in the following order:

1. `libsumo\bin` located next to `TrafficLayer.exe`.
2. `CommonLib\libsumo\bin` relative to the executable, walking up to four parent directories (covers `TrafficLayer/x64/<Config>` and `build`).
3. `CommonLib\libsumo\bin` relative to the current working directory.

On Windows the resolved folder is supplied to `SetDllDirectory`. On Linux the folder is prepended to `LD_LIBRARY_PATH`. Leave the field commented out unless you intentionally repackage the SUMO binaries elsewhere.

## ApplicationSetup

| Key | Type | Default | Notes |
| --- | --- | --- | --- |
| EnableApplicationLayer | bool | false | Enables the application message bus. |
| ApplicationPort | int list | [] | Ports that receive messages (alternative to subscription-based port definition). |
| VehicleSubscription | list of subscription blocks | [] | Each block has `type`, an `attribute` map, `ip`, and `port`. |
| DetectorSubscription | list of subscription blocks | [] | Detector data subscriptions. |
| SignalSubscription | list of subscription blocks | [] | Traffic signal subscriptions. |

### Subscription Types

**VehicleSubscription** supports the following types:
- `ego`: Subscribe by vehicle ID. Attributes: `id` (list), `radius` (list), or `all` (bool).
- `link`: Subscribe by edge/link ID. Attributes: `id` (list).
- `point`: Subscribe by geographic point. Attributes: `x`, `y`, `z`, `radius` (all lists).
- `vehicleType`: Subscribe by vehicle type. Attributes: `id` (list), `radius` (list).

**SignalSubscription** supports:
- `intersection`: Subscribe by signal controller. Attributes: `name` or `id` (list).

**DetectorSubscription** supports:
- `detector`: Subscribe by detector pattern. Attributes: `pattern`, `name`, or `id` (list).

A subscription's `ip` is the address its client dials to reach TrafficLayer. When every such
address in the config is local (`127.x`, `localhost`) — subscription `ip`s in ApplicationSetup
and XilSetup, `CarMakerIP`, `CarlaClientIP` and `CarMakerSetup.TrafficLayerIP` — TrafficLayer
listens on 127.0.0.1 only, so Windows Firewall does not prompt. Any other address makes it
listen on all interfaces, which a client on another computer needs; TrafficLayer prints which
one it chose at startup.

Example subscription block:

```yaml
VehicleSubscription:
-   type: ego
    attribute: {id: ['ego'], radius: [0]}
    ip: ['127.0.0.1']
    port: [2444]
```

## XilSetup

| Key | Type | Default | Notes |
| --- | --- | --- | --- |
| EnableXil | bool | false | Enables the co-simulation bridge. |
| AsServer | bool | false | When true, TrafficLayer listens for XIL connections; otherwise acts as client. |
| VehicleSubscription | list | [] | Same schema as the application-layer subscriptions. |
| SignalSubscription | list | [] | Signal subscriptions for XIL. |
| DetectorSubscription | list | [] | Detector subscriptions for XIL. |
| Transport | string | inprocess | `inprocess`: FIXS's simulated dyno (`fixs.xil.dynosim()`). `udp`: the application talks to its own rig at the first VehicleSubscription's ip and port; FIXS opens no socket. `tcp`: reserved. |
| Rig | mapping | (none) | `udp` only: how long the controller waits on the rig, and whether it sends EMERGENCY. Leave it out for the defaults below; 0 is no limit. |

`XilSetup.Rig`, read by `UdpRig.fromConfig(fixs.config.get('xil'))`:

| Key | Default | Notes |
| --- | --- | --- |
| StartTimeout | 0 | Seconds to wait for the rig to answer START. The run is paused at ego entry meanwhile, so the default waits as long as it takes, saying so every 30 s. |
| StopTimeout | 60 | Seconds to wait for the rig to answer STOP; then the controller exits and the rig, or its driver, has the car. |
| StepTimeout | 1 | Seconds to wait for the answer to each command during the run. |
| MaxMisses | 5 | Unanswered commands in a row that end the run with an error. |
| EmergencyCode | false | `true` for a rig that knows the EMERGENCY code (-5): a step on which CARLA's agent brakes for an emergency is sent as `(-5, aref)`, and the rig brakes toward rest at the car's hardest rate. `false` sends it as an ordinary `(0, aref)`, with aref at most the car's braking limit. |

```yaml
XilSetup:
  Transport: udp
  Rig:
    StopTimeout: 120     # a driver ramps down by hand
```

### Rig protocol (`Transport: udp`)

`UdpRig` (`CommonLib/xil/link.py`) talks to the rig in lockstep over UDP: commands go to
the `XilSetup` ip and port, answers come back on the controller's reply port. Every
packet is little-endian float32. The first value is a speed, or a control code when it
is a negative whole number, so a receiver reads the code from the first value, not from
the packet's size.

| Direction | Packet | Bytes | Meaning |
| --- | --- | --- | --- |
| host -> rig | `(-2, v0, HHMMSS)` | 12 | START: ramp to `v0` m/s and start logging. |
| host -> rig | `(vref, aref)` | 8 | One step. |
| host -> rig | `(-5, aref)` | 8 | EMERGENCY step (only with `Rig.EmergencyCode: true`). |
| host -> rig | `(-3, 0)` | 8 | STOP: the car goes back to the rig. |
| rig -> host | `(-1, 0)` | 8 | HELLO, on start-up. |
| rig -> host | `(-2, v)` | 8 | START answered, settled at `v`. |
| rig -> host | `(speed, 0)` | 8 | The answer to one step. |
| rig -> host | `(-3, v)` | 8 | STOP answered, released at `v`. |
| rig -> host | `(-4, v)` | 8 | FAULT or e-stop. The run ends with an error. |

START and STOP are resent every second until answered, and the rig answers each repeat.
The rig must ramp down on its own when no packet arrives for a few seconds, since a
killed FIXS never sends STOP.

`HHMMSS` is FIXS's local clock at the run's first START as a whole number (14:32:05 is
`143205`), the same on every resend. The rig names its log `dyno_<its date>_<HHMMSS>.csv`,
so a log can be matched to its FIXS run. The rig takes the date from its own clock: if it
receives `23xxxx` while its clock reads `00xxxx` it uses yesterday's date, and for
`00xxxx` at `23xxxx` tomorrow's.

FIXS records the stamp in the run's `dyno_events.txt` (in `FIXS_RUN_DIR`) as a line
`HH:MM:SS  [rig] START stamp 143205 (2026-12-08 14:32:05)`, and on the rig object as
`rig.start_stamp`. A `run_cosim --run-info` file gets `start_stamp` and `start_date`, and
`"rig_fault": true` when the rig reported FAULT during the run.

When the application layer is disabled but XIL is enabled, the interface automatically reuses the XIL vehicle subscriptions to seed outbound traffic.

A controller reads this section with `fixs.config.get('xil')`: keys in snake_case (`transport`, `enable_xil`), plus `ip` and `port` from the first VehicleSubscription.

## EgoSetup

The ego vehicle, described once for every component that reads `config.yaml`: TrafficLayer, the CarMaker library and both CARLA bridges (`VirCarlaEnv.exe` and the Python bridge). It replaces the ego keys that used to live in `CarMakerSetup` and `CarlaSetup`; those are still read, as fallbacks (see [Legacy ego keys](#legacy-ego-keys)). Every key is optional.

```yaml
EgoSetup:
  Id: ego                    # FIXS id of the ego
  Type: passenger            # vehicle type the traffic simulator knows it by
  Dynamics: virenv           # traffic | virenv
  ActuationSource: user      # simulator | fixs | user
  Controller: apps/<app>/my_controller.py   # user control law, Python bridge only
```

| Key | Type | Default | Used by | Notes |
| --- | --- | --- | --- | --- |
| Id | string | inferred, see below | TrafficLayer, CarMaker library, CARLA bridges | The ego's id in the traffic simulator. **TrafficLayer**, when `CarMakerSetup.EnableCosimulation` is true: on SUMO it adds this vehicle at the first step if the scenario has not (red, no route), writes CarMaker's pose into it every step (its speed instead, with `SimulationSetup.EnableExternalDynamics: true`), always forwards it to CarMaker, and ranks the other vehicles by distance from it when limiting what CarMaker is sent. It is also one of the vehicles `SumoSetup.EgoModesOnEntry` applies to. **CarMaker library**: the record it never spawns as a traffic object, and the id it sends its own vehicle's state under. **CARLA bridges**: the vehicle spawned as a physics ego under `Dynamics: virenv`. |
| Type | string | `"car"` with `CarlaSetup.EnableCosimulation: true`, else `""` | TrafficLayer, CarMaker library, CARLA bridges | The ego's vehicle type in the traffic simulator, **not** how it looks in CarMaker or CARLA (see [Ego vehicle type](#ego-vehicle-type)). SUMO: the type id TrafficLayer passes to `Vehicle::add` when it adds the ego; `""` adds it with SUMO's default type. VISSIM (DSProxy mode): the VISSIM vehicle type number. |
| Dynamics | string | `""` | TrafficLayer, CARLA bridges | What computes the ego's motion. `traffic` (or unset): the traffic simulator. `virenv`: the virtual environment's physics (CARLA). `xil` is refused at startup: an external plant owning the ego is the CarMaker path, switched on by `CarMakerSetup.EnableCosimulation`, so leave Dynamics unset for a CarMaker/XIL run. Any other value is refused. Case-insensitive. |
| ActuationSource | string | `""` | CARLA bridges | Who produces the pedals and steer of a CARLA physics ego. `simulator` (or unset): CARLA's Traffic Manager autopilot. `fixs`: FIXS's own pure-pursuit driver along `CarlaSetup.EgoRoutePoints`, for a map the Traffic Manager cannot route. `user`: a user control law, which runs in-process when `Controller` names one and otherwise arrives in the ego's record each feed. Any other value is refused. Case-insensitive. |
| Controller | string | `""` | Python CARLA bridge | The user control law for `ActuationSource: user`: `path/to/file.py`, `path/to/file.py:attribute` or `package.module:attribute`, optionally followed by ` --options` for the controller. A relative path resolves against the directory the bridge was started from, not the config file's. The Python bridge calls it every CARLA step. `VirCarlaEnv.exe` does not load it; there, a `user` ego with a Controller is driven by the Traffic Manager. |

There is no `KeepRoute` key here: the keepRoute bitmask for an externally driven ego is `SumoSetup.EgoKeepRoute`.

**How `Id` is resolved**, first match wins:

1. `EgoSetup.Id`
2. `CarlaSetup.EgoId`
3. `CarMakerSetup.EgoId`
4. the id, if there is exactly one, named by `type: ego` VehicleSubscriptions with `id` and `radius` — XilSetup's when `ApplicationSetup.EnableApplicationLayer` is false and `XilSetup.EnableXil` is true, otherwise ApplicationSetup's
5. `"ego"` when `CarlaSetup.EnableCosimulation` is true
6. startup error when `CarMakerSetup.EnableCosimulation` is true
7. `""`: no component in this run owns an ego

**With `Dynamics: virenv`:**

- TrafficLayer treats every id in `CarlaSetup.InterestedIds` as driven by CARLA (only when `CarlaSetup.EnableCosimulation` is true): it inserts the vehicle into SUMO from CARLA's pose if the scenario has not, then writes CARLA's pose and speed into it every step (its speed only, with `SimulationSetup.EnableExternalDynamics: true`). Keep `EgoSetup.Id` in `InterestedIds`; `VirCarlaEnv.exe` leaves the ego to the traffic simulator and only mirrors it when it is not there.
- The bridge spawns the ego with `CarlaSetup.EgoBlueprint`. With `CarlaSetup.EgoSpawnPose` set (4 values) it spawns there before the run; without it, it waits for the traffic simulator to insert the ego and spawns it at the first pose it reports.
- `XilSetup.SpeedToTraffic: xil` and `XilSetup.SpeedToApplication: xil` require it (among other settings; the startup error lists them).

**`ActuationSource: user` without a Controller** takes `acceleratorPedalDesired`, `brakePedalDesired` and `steerAngleDesired` from the ego's record each 0.1 s feed. All three must be in `VehicleMessageField`, or the config is refused at startup. It is also refused when `CarlaSetup.EnableCosimulation` and `CarlaSetup.EnablePythonBackend` are both true (the Python bridge), because at the feed the record's `speed` is the advisory, not the measured speed: name a Controller, or set `EnablePythonBackend: false` to use `VirCarlaEnv.exe`.

**`ActuationSource: user` with a Controller and `Dynamics: traffic`** (Python bridge): no physics ego is spawned. The controller is called every CARLA step as a cell in the speed loop, and what it commands is sent to TrafficLayer as the ego's `speedDesired`.

### Ego vehicle type

`EgoSetup.Type` names the ego **in the traffic simulator**. It does not choose the ego's model in CarMaker or CARLA:

| Where | The ego's look comes from | What `EgoSetup.Type` does there |
| --- | --- | --- |
| SUMO | — | The type id of the `Vehicle::add` that inserts the ego: by TrafficLayer at the first step of a CarMaker run, and when it injects a CARLA physics ego the scenario did not declare. An ego the scenario already declares keeps its own type. |
| VISSIM (DSProxy) | The VISSIM vehicle type | Read as the VISSIM vehicle type number. Empty, non-numeric or ≤ 0 gives 100, the network's car type. |
| CarMaker | CarMaker's own vehicle | Sent as the `type` of the ego record. The CarMaker library never spawns the ego as a traffic object. |
| CARLA | `CarlaSetup.EgoBlueprint` (default `vehicle.tesla.model3`) when CARLA owns the ego | Sent as the `type` of the ego record. With `Dynamics: traffic` the ego is mirrored like any other vehicle, by the rules below, unless the yaml sets `CarlaSetup.EgoBlueprint` (Python bridge). |

Every vehicle CarMaker or CARLA mirrors from the traffic simulator — including an ego another client drives — is chosen by the `vehicleClass` field of its record (SUMO's `vClass`), not by its type:

- **CarMaker** draws from two pools of traffic objects defined in the TestRun: names containing `RS_C` (cars) and `RS_T` (trucks). A vehicle class containing `car`, `passenger` or `private` takes a car; one containing `truck` takes a truck; any other class (motorcycle, bus, bicycle, ...) is not shown. A vehicle is also not shown when its pool is empty.
- **CARLA** picks a blueprint per vehicle class from fixed pools: `passenger`, `truck`, `van`, `bus`, `motorcycle`, `bicycle`, `pedestrian`, `emergency`. Within a pool the choice is a hash of the vehicle id, so a vehicle keeps its model across runs and in both bridges. An unknown class gets `vehicle.tesla.model3`. With `CarlaSetup.UseVehicleTypeAsBlueprint: true` the SUMO type id is used as the blueprint id instead.

On dSPACE the CarMaker library does not read `config.yaml`: it gets `EgoId` and `EgoType` as name/value pairs through `VirEnv_readConfig`, and EgoSetup and its fallbacks do not apply.

### Legacy ego keys

Still accepted so older configs run unchanged. An `EgoSetup` key wins over its legacy keys. For `Id`, `Type` and `Controller`, the C++ components (TrafficLayer, the CarMaker library, `VirCarlaEnv.exe`) also print a warning for each legacy key whose value differs.

| Legacy key | Fallback for | Mapping |
| --- | --- | --- |
| `CarlaSetup.EgoId` | `Id` | Tried before `CarMakerSetup.EgoId`. |
| `CarMakerSetup.EgoId` | `Id` | |
| `CarlaSetup.EgoSumoType` | `Type` | Tried before `CarMakerSetup.EgoType`. |
| `CarMakerSetup.EgoType` | `Type` | |
| `CarlaSetup.EgoController` | `Controller` | Tried before `CarMakerSetup.EgoController`. |
| `CarMakerSetup.EgoController` | `Controller` | |
| `CarlaSetup.EgoMode` + `CarlaSetup.EnableExternalControl` | `Dynamics` | Read when either is present: `virenv` when `EnableExternalControl` is true **and** `EgoMode` ≥ 1, otherwise `traffic`. |
| `CarlaSetup.EgoL0Driver` | `ActuationSource` | Case-insensitive. `tm` → `simulator`; `pursuit`, `fallback`, `egodriver` → `fixs`; `actuation`, `embedded` → `user`. Any other value leaves ActuationSource unset. |

## CarMakerSetup

| Key | Type | Default | Notes |
| --- | --- | --- | --- |
| EnableCosimulation | bool | false | Turn on integration with IPG CarMaker. |
| EnableEgoSimulink | bool | false | When true, ego state comes from Simulink; when false, from User.cpp. |
| CarMakerIP | string | inferred or `"127.0.0.1"` | Connection IP for CarMaker. Inferred from subscription if single vehicle subscribed. |
| CarMakerPort | int | inferred or 7331 | Connection port for CarMaker. Inferred from subscription if single vehicle subscribed. |
| TrafficRefreshRate | double | 0.001 | How often traffic poses are re-applied to CarMaker, i.e. CarMaker's own step. **Not** the FIXS exchange period, which is a fixed 0.1 s — the core interpolates each sample (position, heading, grade) across the sub-steps in between, so 0.001 means smooth 1 kHz traffic motion off a 10 Hz feed. |
| EgoId | string | — | Legacy; use `EgoSetup.Id`. See [Legacy ego keys](#legacy-ego-keys). |
| EgoType | string | — | Legacy; use `EgoSetup.Type`. See [Legacy ego keys](#legacy-ego-keys). |
| SynchronizeTrafficSignal | bool | false | If enabled, subscribes to all signal controllers for synchronization. |
| TrafficSignalPort | int | 2444 or inferred | Port for signal data. Inferred from SignalSubscription if available. |
| MaxVehiclesSent | int | 100 | SUMO only. Most vehicles sent to CarMaker per step, nearest to the ego first; `-1` sends every subscribed vehicle. Keep it at or below the number of `RS_C*`/`RS_T*` traffic objects in the TestRun: CarMaker gives slots first-come, so a vehicle sent beyond the pool may take a slot a nearer one needed. TrafficLayer prints one warning the first time the cap drops vehicles. |

## CarlaSetup

| Key | Type | Default | Notes |
| --- | --- | --- | --- |
| EnableVerboseLog | bool | false | Verbose logging for the CARLA bridge. |
| EnableCosimulation | bool | false | Enables CARLA co-simulation. |
| EnableExternalControl | bool | — | Legacy; use `EgoSetup.Dynamics`. Together with `EgoMode` ≥ 1 it means `Dynamics: virenv`. See [Legacy ego keys](#legacy-ego-keys). |
| UseVehicleTypeAsBlueprint | bool | false | Interpret SUMO vehicle types as CARLA blueprints. |
| CarlaServerIP | string | `"127.0.0.1"` | CARLA server endpoint IP. |
| CarlaServerPort | int | 2000 | CARLA server endpoint port. |
| CarlaClientIP | string | `"127.0.0.1"` | **Not CARLA.** Where VirCarlaEnv reaches **TrafficLayer** — `mainVirCarla` assigns it to `core.trafficLayerIP_`. Keep it local even when the CARLA server is on another machine: TrafficLayer runs beside VirCarlaEnv, not beside CARLA. |
| CarlaClientPort | int | 430 | TrafficLayer's bridge port for this client (`core.vehDataPort_`); pair it with `ApplicationSetup.VehicleSubscription[].port`. Nothing to do with CARLA's streaming port. |
| CarlaMapName | string | `"Town01"` | Desired CARLA map name. |
| CenteredViewId | string | `"ego"` | Actor id used for camera centering. With `EnableSpectatorFollow` (true), `SpectatorHeight` (50) and `SpectatorAlignYaw` (false) it is the short form of the carla spectator view; see [ViewSetup](#viewsetup). |
| CarlaTimeStep | double | 0 (= the FIXS feed) | CARLA world step, i.e. `fixed_delta_seconds`. Must be the FIXS feed period or an exact divisor of it (0.1 / 0.05 / 0.025 / 0.02 / 0.01): the exchange boundary is tested on the feed grid, so a tick that does not divide it never lands on one and the bridge would exchange nothing. Finer than the feed makes the bridge interpolate traffic — position **and** heading — across the sub-steps, exactly as the CarMaker host does at 0.001 s. |
| TrafficRefreshRate | double | 0 (= every tick) | How often traffic poses are **re-applied**. Same meaning as the CarMakerSetup key above; **not** the feed period. Must be ≥ `CarlaTimeStep` and have a whole reciprocal. Coarser than the tick = fewer `ApplyBatch` calls on a heavy scene while physics and sensors still run at the tick rate. |
| InterestedIds | string list | `["ego"]` | Vehicle IDs that receive mirrored CARLA updates. Should be subset of VehicleSubscription. |
| FarTrafficProxyRadius | double | 0 (off) | Metres. Traffic farther than this from the ego, every `InterestedIds` vehicle, every carla `ViewSetup` target and the CARLA window is drawn as a static car body (`static.prop.mesh`) instead of a vehicle actor; inside it, and for those vehicles themselves, it is a vehicle actor as before. CARLA charges every tick for each vehicle actor that exists, so on a heavy scene this is most of the tick. A vehicle crossing the radius changes body in the tick it crosses (10 m hysteresis). A proxy is purely visual (collisions off: rays, sensors and physics pass through it), has no wheels turning, no lights and the mesh's own paint, so pick a radius beyond what a camera shows in detail. Python bridge only. |
| FarTrafficProxyPool | int | 0 | Proxies made at start-up, during the warm-up, so the traffic's arrival does not spawn them in one exchange. Spread over the bodies the way the vehicles draw their models; when a body runs out, a free one of the nearest length stands in. Proxies are kept for the whole run (a parked mesh costs next to nothing per tick). The bridge prints the size that would have covered the run at shutdown. 0 spawns them on demand. Python bridge only. |
| ParkOutOfView | bool | true | Where parked actors (unused `SpareVehiclePool` vehicles and `FarTrafficProxyPool` proxies) wait: 15 km above the map's centre, where no view camera's frame reaches, instead of 200–300 m below it, where a street-level camera still sees and draws them. Python bridge only. |
| DestroyActorsOnExit | bool | true | When the bridge exits it destroys every vehicle and proxy it made (a physics ego is destroyed in any case), so a CARLA kept running starts the next run empty. Python bridge only. |
| ViewPrewarm | bool | true | CARLA `ViewSetup` cameras are made unattached at start-up and rendered for a few ticks, then moved onto their target each tick, instead of being attached to it when it first appears. A camera attached mid-run slows the steps right after it, most on Linux. A target driven by CARLA physics (a `EgoSetup.Dynamics: virenv` ego) has no exact pose before the tick, so its cameras are attached when it first appears instead of moved. Python bridge only. |
| RenderWhileWaiting | bool | true | While the bridge waits more than 0.5 s for an exchange before the ego enters (a warm-up it sits out), CARLA renders asynchronously; synchronous mode is restored before the exchange is processed. A synchronous CARLA draws nothing while it waits, the GPU drops to its idle clock, and the first frames after the ego enters then run at a fraction of its speed. Python bridge only. |
| EgoBlueprint | string | `"vehicle.tesla.model3"` | Blueprint of the ego. A physics ego (`EgoSetup.Dynamics: virenv`) always uses it. A mirrored ego (`Dynamics: traffic`) uses it only when the yaml sets this key; otherwise it is drawn from the vehicle-class pools like any other vehicle (Python bridge; `VirCarlaEnv.exe` keeps the pools). A library vehicle installed with `Carla/import_vehicle.py` is named here like a stock one, e.g. `vehicle.kia.ev6`; `run_cosim` checks before launch that the local CARLA has it and offers to import it if not. |
| EgoColor | string or list | `""` (the blueprint's own pick) | Paint of the ego, `"R,G,B"` or `[R, G, B]`, integers 0..255; anything else is refused at startup. Applied through the blueprint's `color` attribute, to a physics ego and to a mirrored ego. Python bridge only. |
| EgoVehicleManifest | string | `""` | The `vehicle.yaml` of a library vehicle, relative to where the run is started. Empty: the manifest `import_vehicle.py` installed for `EgoBlueprint` (`~/.fixs/vehicles/<id>/bundle/vehicle.yaml`), if there is one. When a manifest applies, a physics ego gets its `physics` and `wheels` values through `apply_physics_control` right after spawning; values the manifest leaves out keep the blueprint's. A stock blueprint has no manifest and is unaffected. A manifest whose `id` is not `EgoBlueprint` is refused. Python bridge only. |

> **The FIXS feed period is not configurable.** It is 0.1 s (`fixs::kFeedPeriodS` in
> `CommonLib/FixsProtocol.h`): every VirEnvCore host tests its send/recv boundary
> against that grid on its own sim clock, and TrafficLayer steps the traffic simulator
> exactly once per exchange. The traffic simulator's step length therefore **is** that
> value — `run_cosim` passes `--step-length 0.1` to both bridges rather than offering
> it as a choice. Give SUMO a different step and the two clocks run at different rates:
> at 0.05 s, CARLA advances two ticks per SUMO step, so every sample is drawn twice and
> the scene plays back at half speed.
>
> Before #219, `CarlaSetup.TrafficRefreshRate` doubled as the feed period *and* as the
> tick whenever `CarlaTimeStep` was unset — so setting it to 0.05 silently turned
> interpolation off. They are separate keys now and neither falls back to the other. An
> older yaml carrying a feed-period value in it is migrated (generated yamls) or
> reported (app-owned ones) by `run_cosim`.

## ViewSetup

A list of co-sim views, for CARLA and sumo-gui. Each camera view opens its own
window titled `FIXS view: <Name>`, so a screen recorder can capture it by title.

```yaml
ViewSetup:
  Views:
    - Name: pov            # unique; camera window title "FIXS view: pov"
      Simulator: carla     # carla | sumo
      Type: chase          # carla: spectator | bev | chase | driver; sumo: follow | fixed
      Target: ego          # vehicle id
      Size: [960, 540]
    - Name: junction
      Simulator: sumo
      Type: fixed
      Boundary: [100, 200, 400, 350]
```

| Key | Applies to | Default | Notes |
| --- | --- | --- | --- |
| Name | all | the Type | Unique across the list. Camera windows and added sumo-gui views are titled `FIXS view: <Name>`. |
| Simulator | all | `carla` | `carla` or `sumo`. |
| Type | all | carla `chase`, sumo `follow` | carla `spectator`: the CARLA window itself, a top-down snap (at most one). carla `bev` / `chase` / `driver`: an RGB camera on Target (rigidly attached, but for a north-up `bev`), in its own window. sumo `follow`: tracks Target. sumo `fixed`: shows Boundary. |
| Target | all but sumo `fixed` | `"ego"` | Vehicle id. A camera attaches when the vehicle exists, re-attaches if it is respawned, and waits while it is gone. |
| Enable | all | true | |
| Height | carla `spectator`, `bev` | 50 | Metres above the target. |
| AlignYaw | carla `spectator`, `bev` | spectator false, bev true | Rotate the view with the target's heading. A `bev` with `AlignYaw: false` keeps north (SUMO's +y) at the top, as sumo-gui does. |
| Offset | carla `bev`, `chase`, `driver` | bev `[0, 0, Height]`, chase `[-6.5, 0, 2.8]`, driver `[0.5, 0, 1.5]` | Camera position in the target's frame, metres: x forward, y right, z up. |
| Pitch | carla `bev`, `chase`, `driver` | bev -90, chase -12, driver -5 | Degrees; negative looks down. |
| Size | carla cameras | `[960, 540]` | Image and window size, pixels. |
| Fov | carla cameras | 90 | Horizontal field of view, degrees. |
| SensorTick | carla cameras | 0 | Seconds between camera frames; 0 is every world tick. A larger value renders less often and is the cheapest way to cut a camera's cost. |
| Display | carla cameras | true | Show the camera in its window. |
| Record | carla cameras | `""` (off) | Write the camera to this `.mp4` or `.avi` file (relative to where the bridge was started). Exactly one video frame per world tick, ordered by the frame's world frame number rather than its arrival, so video time is sim time: a world frame with no camera image (`SensorTick`, gaps up to 2 s) repeats the previous image, and longer gaps are left out. CARLA delivers images in bursts, so a frame is only called missing after waiting 2 s of sim time for it (wider if worse lateness is seen), holding at most 256 MB of frames per recording (129 frames at 960x540) while it waits. The video starts at the camera's first frame. An `.mp4` is only playable once the bridge exits normally (end of run or Ctrl+C); if the run may be killed, record `.avi` (MJPG, larger). |
| Overlay | carla cameras | `[]` (no HUD) | HUD elements drawn onto the camera image, in its window and its video: `signal`, `speed`, `pedals`, `advisory`. Each is drawn only on frames where its data exists (see below). |
| OverlayUnits | carla cameras | `mph` | `mph` or `kmh`, for the speed dial. |
| OverlaySpeedMax | carla cameras | 40 (mph), 60 (km/h) | Full scale of the speed dial, in OverlayUnits. |
| Zoom | sumo `follow` | 600 | Zoom (%) set when following starts; a zoom changed in the GUI afterwards is kept. |
| Boundary | sumo `fixed` | required | `[xmin, ymin, xmax, ymax]` in SUMO coordinates. |

**HUD.** A compact panel in the top-right of the camera image (286x178 px at 960x540, scaled with `Size`). Its values are sampled once per world tick, after the tick, and drawn on the display and encoder threads onto the image of that same world frame:

- `signal`: a vertical red/amber/green light and the distance to the stop bar, from the target's FIXS record (`signalLightColor`, `signalLightDistance`; both must be in `VehicleMessageField`). Hidden when there is no signal ahead (-1). Code 4 (SUMO `u`) lights red and amber; 0, 5 and 6 show the housing with no lamp lit.
- `speed`: a 270-degree dial with a digital value. A physics ego (`EgoSetup.Dynamics: virenv`) shows CARLA's measured speed; any other target shows `speed` from its FIXS record.
- `advisory`: an amber mark on the dial at the record's `speedDesired`, when it is positive. List it only where an application sends an advisory: a baseline run's `speedDesired` is not one.
- `pedals`: throttle and brake bars, from the control CARLA applied to a physics ego that tick. Hidden for a mirrored target.

**Legacy keys.** The CARLA window and sumo-gui's own view are each one slot:

- If the list has no carla `spectator` entry, one is implied from
  `CarlaSetup.EnableSpectatorFollow / CenteredViewId / SpectatorHeight / SpectatorAlignYaw`.
- If the list has no sumo entry, one sumo `follow` is implied from
  `SumoSetup.EnableGuiFollow / GuiCenteredViewId / GuiZoom`.
- A declared entry replaces the implied one, and the parser writes it back into those
  legacy keys. A scenario without `ViewSetup` behaves exactly as before.

The first sumo entry drives sumo-gui's own view. Each further sumo entry is a view
added with `GUI::addView`, named `FIXS view: <Name>`; these are panes inside the
sumo-gui window, not separate OS windows. sumo-gui creates an added view
asynchronously, so TrafficLayer waits up to 10 s of sim time for it before giving up.
Headless `sumo` ignores the sumo views.

CARLA camera views need the Python engine (`CarlaSetup.EnablePythonBackend: true`)
and `opencv-python`; the cpp engine says so once and shows only the spectator. A
camera never ticks the world, and the bridge thread only hands its frames to an
OpenCV window thread and, with `Record`, an encoder thread. The cost that remains is
the extra render pass on the CARLA server, which shows up in the bridge's
`world.tick` timing row; lower it with `SensorTick`, a smaller `Size`, or fewer
cameras. At shutdown the bridge prints each camera's callback, draw and encode cost.
Closing a camera window removes that camera unless it is also recording.

## PlotSetup

Live Plotly plots fed by the Python bridge, each in a bare browser window titled
`FIXS plot: <Name>`: stacked panels of the last `Window` seconds, one per entry in
`Panels`. A panel lists its series as `[command, actual, ...]`: the first is drawn
dashed, the rest solid, so a panel reads as command against response. The panels share
a time axis in seconds since the plot's first sample. TrafficLayer ignores this section.

```yaml
PlotSetup:
  Plots:
    - Name: ego                              # window "FIXS plot: ego"
      Target: ego
      Size: [760, 480]
      Window: 60                             # seconds shown
      Panels:
        - [speedDesired, speed]              # title, unit and legend from the series names
        - Series: [steerAngleDesired, steerAngle]
          Title: Front wheel angle
          Labels: [command, actual]
        - Series: [app.laneTarget, app.lateralOffset]
          Title: Lateral offset
          Unit: m                            # app.<name> values have no unit of their own
```

A series is one of:

- a field of the target's FIXS record listed in `VehicleMessageField`. For the ego this is
  the record the embedded controller writes, so `steerAngleDesired` and the pedals are its
  command;
- `steerAngle`, `throttle`, `brake`: what PhysX applied to a physics ego that tick
  (`steerAngle` is the mean of the front wheels' angles);
- `app.<name>`: a value an embedded controller sets with `fixs.plot.put(name, value)`.
  `fixs.plot.mark(label)` draws a labelled line at the current time on every plot.

Steer angles are shown in degrees. The bridge keeps about two samples per pixel of
`Size` width and serves them on a local port; the page polls at 10 Hz. The window is
Edge or Chrome in app mode, `Size` pixels; without either, open the printed address in
any browser. In a `run_cosim` run, `<run dir>/plots.json` lists each plot's address and
`clock` (the sim time), so a recorder can show a plot as an OBS browser source. Plotly
comes from the installed `plotly` package, else its CDN. Needs the Python engine.

## Port slots: several co-sims on one machine

The ports in a scenario yaml are the ports a run uses. A person running one co-sim
passes no flag: `run_cosim` uses the yaml's ports as written (port slot 0) and, if
another run or any other program holds one of them, refuses up front and names the
holder. A run against a physical rig (`XilSetup.Transport: udp` with a non-local ip)
only ever runs this way.

Co-sims run side by side (for example several AI agents on one machine) pass
`--slot auto`, which takes the first free slot, or `--slot N` for one slot. Slot
k >= 1 moves every port the run uses into the block at `20000 + 100*k`, in a copy of
the yaml written to the run's dir; the yaml itself is never edited:

| offset | port |
|---|---|
| +0 | `SimulationSetup.TrafficSimulatorPort` (SUMO TraCI) |
| +20 | `XilSetup` subscription ports (tcp) |
| +30 | `ApplicationSetup` subscription ports and `WarmUpServePorts` |
| +40 | `CarlaSetup.CarlaClientPort` (TrafficLayer bridge) |
| +50..+52 | `CarlaSetup.CarlaServerPort` (CARLA RPC, streaming, secondary) |
| +60 | `CarlaSetup.TrafficManagerPort` |
| +70 / +71 | UDP dyno (`XilSetup` port, `Transport: udp`) / the controller's reply port (`fixs.xil.replyPort()`) |

On slot k >= 1, relative `DataLogSetup.DataLogPath` and `ViewSetup` `Record` paths get the
run id as their last folder. Every run (slot 0 included) writes `fixs_run.json` (slot,
ports, the yaml the stack read and its sha256) and `stack_config.yaml` (a copy of that
yaml) into its run dir, `FIXS_RUN_DIR`, for the application to keep with its results.
Under `run_cosim --batch` that dir is the run's `fixs/` folder in the batch folder, and is
kept. `run_cosim --list` shows each run's slot and ports.

An application ends a run cleanly with `fixs.finish(reason)`, for example when its trip
is done. In the calling process `fixs.running` goes false and the next `fixs.recv()`
raises `fixs.Shutdown`. The Python bridge stops at its next tick boundary and runs its
normal shutdown, the rig's STOP included, and `run_cosim` exits with the bridge's code (0
for a clean shutdown). Only the Python bridge stops at that tick. Outside `run_cosim` the
call only ends the caller's own loop.

`run_cosim` exits non-zero when a component of the stack (TrafficLayer, the app, the CARLA
host's connection) breaks while the co-sim is running.

## Vehicle Message Field Specifications

This is the full list of available vehicle message fields that can be specified in `VehicleMessageField`:

| Field | Type | Description |
| --- | --- | --- |
| id | string | Vehicle ID (VISSIM integer converted to string, e.g., 8 → "8"). **Required.** |
| type | string | Vehicle type (VISSIM integer converted to string, e.g., 100 → "100") |
| vehicleClass | string | Vehicle class (car, truck in VISSIM; private, passenger, truck in SUMO) |
| speed | float | Current speed (m/s). **Required.** |
| acceleration | float | Current acceleration (m/s²) |
| positionX | float | X position (m) in simulator coordinates |
| positionY | float | Y position (m) in simulator coordinates |
| positionZ | float | Z position (m) in simulator coordinates |
| heading | float | Heading in degrees (north = 0°, clockwise, east = 90°) |
| color | uint32 | Combined RGBA bits (8-bit each, leftmost = R) |
| linkId | string | Link ID (VISSIM integer converted to string) |
| laneId | int32 | Lane ID (rightmost lane = 1, consistent with VISSIM) |
| distanceTravel | float | Cumulative driving distance since entering network (m) |
| speedDesired | float | Desired speed (m/s). **Required if accelerationDesired not specified.** |
| accelerationDesired | float | Desired acceleration (m/s²). **Required if speedDesired not specified.** |
| hasPrecedingVehicle | int8 | 1 = has preceding vehicle, 0 = none |
| precedingVehicleId | string | ID of preceding vehicle |
| precedingVehicleDistance | float | Distance to preceding vehicle (m), -1 if none |
| precedingVehicleSpeed | float | Speed of preceding vehicle (m/s), -1 if none |
| signalLightId | string | Signal controller ID |
| signalLightHeadId | int32 | Signal head index |
| signalLightDistance | float | Distance to next signal (m), -1 if none |
| signalLightColor | int8 | 1=red, 2=amber, 3=green, 4=red/amber, 5=amber flashing, 6=off, 0=other, -1=none |
| speedLimit | float | Current speed limit (m/s), -1 if none |
| speedLimitNext | float | Next speed limit ahead (m/s), -1 if none |
| speedLimitChangeDistance | float | Distance to speed limit change (m), -1 if none |
| linkIdNext | string | Next link ID |
| grade | float | Road grade angle (radians), positive = uphill |
| activeLaneChange | int8 | 1 = left, -1 = right, 0 = stay |
| lightIndicators | - | Turn signal indicators |
| length | float | Vehicle length (m) |
| width | float | Vehicle width (m) |
| height | float | Vehicle height (m) |

## Example Configuration

Below is a comprehensive example configuration demonstrating SimulationSetup, SumoSetup, ApplicationSetup, XilSetup, CarMakerSetup, and CarlaSetup:

```yaml
# NOTE: YAML files do not allow tabs. use 2 or 4 spaces for indentation
#
# Reserved TCP/IP port by RealSim: 1337, 1338
# DO NOT use these ports when setting up clients to RealSim
#
# TCP/IP connection port config
#               1337/1338                 ApplicationPort                                   XilPort
#   VISSIM/SUMO ---------> Traffic Layer -----------------> Application Layer (controller) -----------> XIL Clients

# =============================================================================
# Global Simulation Setup
# =============================================================================
SimulationSetup:
    # Master Switch to turn on/off RealSim interface
    EnableRealSim: true

    # Whether or not to save verbose log during the simulation
    EnableVerboseLog: false

    # Simulation end time in seconds
    SimulationEndTime: 300

    # Specify which traffic simulator: 'SUMO' or 'VISSIM'
    SelectedTrafficSimulator: 'SUMO'

    # Traffic simulator connection parameters
    TrafficSimulatorIP: "127.0.0.1"
    TrafficSimulatorPort: 1337

    # Vehicle message fields to exchange
    # Must include: id, speed, and one of speedDesired or accelerationDesired
    VehicleMessageField: [id, type, vehicleClass, speed, acceleration, positionX,
        positionY, positionZ, heading, color, linkId, laneId, distanceTravel,
        speedDesired, grade, length, width, height]

    # Use setPreviousSpeed instead of setSpeed to respect SUMO's acceleration dynamics
    EnableExternalDynamics: true

# =============================================================================
# SUMO Setup
# =============================================================================
SumoSetup:
    # Speed mode bitmask: 0 = default safety, 31 = default mode, 32 = all checks off
    SpeedMode: 32

    # Auto-launch SUMO directly from TrafficLayer
    EnableAutoLaunch: true

    # Path to SUMO configuration file (.sumocfg)
    # Relative paths are resolved against the config file directory
    SumoConfigFile: "./network.sumocfg"

    # Number of SUMO client instances
    NumClients: 1

    # Optional override for SUMO runtime library directory
    # RuntimeLibraryPath: '../../../CommonLib/libsumo/bin'

# =============================================================================
# Application Layer Setup
# =============================================================================
ApplicationSetup:
    # Enable application layer to receive vehicle data
    EnableApplicationLayer: true

    # Vehicle subscriptions
    VehicleSubscription:
    # Subscribe to ego vehicle with 50m radius for surrounding vehicles
    -   type: ego
        attribute: {id: ['ego'], radius: [50]}
        ip: ['127.0.0.1']
        port: [440]

    # Subscribe to vehicles by geographic point
    -   type: point
        attribute: {radius: [200], x: [100.0], y: [500.0], z: [0]}
        ip: ['127.0.0.1']
        port: [441]

    # Signal subscriptions for traffic light data
    SignalSubscription:
    -   type: intersection
        attribute: {name: ['signal_1', 'signal_2', 'signal_3']}
        ip: ['127.0.0.1']
        port: [440]

    # Detector subscriptions
    DetectorSubscription:
    -   type: detector
        attribute: {pattern: ['det_*']}
        ip: ['127.0.0.1']
        port: [442]

# =============================================================================
# XIL Setup (Simulink / Hardware-in-the-Loop)
# =============================================================================
XilSetup:
    # Enable/disable XIL
    EnableXil: true

    # Set to true if TrafficLayer should act as server
    AsServer: false

    # Vehicle subscription for XIL client
    # Typically ego vehicle with radius 0 (only ego data sent to XIL)
    VehicleSubscription:
    -   type: ego
        attribute: {id: ['ego'], radius: [0]}
        ip: ['127.0.0.1']
        port: [420]

    # Signal subscription for XIL
    SignalSubscription:
    -   type: intersection
        attribute: {name: ['signal_1']}
        ip: ['127.0.0.1']
        port: [420]

# =============================================================================
# Ego Setup (the ego, for every component)
# =============================================================================
EgoSetup:
    # Ego id and vehicle type in the traffic simulator
    Id: ego
    Type: passenger

# =============================================================================
# CarMaker Setup (IPG CarMaker Co-simulation)
# =============================================================================
CarMakerSetup:
    # Enable CarMaker co-simulation
    EnableCosimulation: true

    # If true, ego state comes from Simulink; if false, from User.cpp
    EnableEgoSimulink: true

    # CarMaker connection settings
    CarMakerIP: 127.0.0.1
    CarMakerPort: 7890

    # Traffic objects update rate (seconds)
    TrafficRefreshRate: 0.001

    # Synchronize traffic signals with CarMaker
    SynchronizeTrafficSignal: true
    TrafficSignalPort: 2444

    # Most vehicles sent to CarMaker per step, nearest to ego first (-1 = all)
    MaxVehiclesSent: 100

# =============================================================================
# CARLA Setup (Virtual Environment Co-simulation)
# =============================================================================
CarlaSetup:
    # Enable verbose logging for CARLA bridge
    EnableVerboseLog: false

    # Enable CARLA co-simulation
    EnableCosimulation: true

    # Use vehicle type as CARLA blueprint
    UseVehicleTypeAsBlueprint: true

    # CARLA server connection
    CarlaServerIP: 127.0.0.1
    CarlaServerPort: 2000

    # CARLA client binding
    CarlaClientIP: 127.0.0.1
    CarlaClientPort: 440

    # CARLA map name
    CarlaMapName: Town01

    # Traffic objects update rate (seconds)
    TrafficRefreshRate: 0.1

    # Vehicle IDs to mirror in CARLA (subset of VehicleSubscription)
    InterestedIds: ['ego']

    # Center camera view on this vehicle
    CenteredViewId: ego
```

## Updating the YAML

1. Copy an existing configuration (for example `tests/Python/SimpleEchoClient/config.yaml` or `tests/SumoCarla/test_scenarios/Town01_with_ego_type_as_blueprint/defaultConfig.yaml`).
2. Adjust the sections described above.
3. If SUMO auto-launch is enabled, ensure the `.sumocfg` path is valid and that either `RuntimeLibraryPath` is set or the default `CommonLib/libsumo/bin` directory remains beside the executable.
4. Keep indentation spaces (YAML does not support tabs).

For quick reference, see the inline comments in the test configuration files, which demonstrate various setup combinations.
