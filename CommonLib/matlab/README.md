# FIXS Simulink block

One block connects a Simulink model to FIXS TrafficLayer as one or more ego vehicles, on a host
PC or on dSPACE. It replaces the RealSim subsystem copied into each model and the
`RealSimInitSimulink` call in the model's `InitFcn`: the block reads `config.yaml`
itself every time the model updates.

## Setup

Once per PC, from the repo that holds FIXS:

```bat
FIXS.bat --setup matlab
```

In a FIXS source checkout, the same is `python scripts\cosim\run_cosim.py --setup matlab`.
It puts this folder (`CommonLib/matlab`) first on your `MATLABPATH`, replacing any other
FIXS copy there; run it again from another FIXS to switch. Every MATLAB started afterwards
has the block in the Simulink Library Browser under **FIXS**. A MATLAB that is already
open needs no restart: run the `addpath(...)` line the command prints, and refresh the
Library Browser if it is open. Models need no callbacks for it.

![The FIXS library: the FIXS block and the FIXS Test Vehicle](../../doc/images/simulink/fixs_library.png)

The library file is `CommonLib/matlab/FIXS.slx`; `open_system('FIXS')` opens it too.

After updating FIXS, run `close_system('FIXS')` or restart MATLAB before opening a model.
MATLAB keeps a library it has loaded in memory, so a model opened afterwards would still
link to the old one. If that happens, the FIXS block stops with an error saying so; close
the model without saving and open it again.

The folder holds `FIXS.slx` (the library), `FIXS.sldd` (the `FixsVehBus` and
`FixsStatusBus` types), the `+fixs` code the block runs, and `fixs_socket.mexw64`
(the host-PC transport, built by `scripts/dispatch/6_mex_realsim_socket.ps1`).

## Use

1. Drag **FIXS** from the Library Browser into your model.
2. Double-click it and set **Config file**. A relative path is taken from the model's
   folder.
3. Connect your vehicle's actual speed (m/s) and acceleration (m/s^2) to the two
   inputs, `speedCmd` to your vehicle's speed controller and, if it takes one, `accelCmd`
   as its feed-forward (see *Speed*). With several egos these
   are vectors, one element per ego: see *Several egos*. To send the ego's position
   too, see *Ego pose* below. No vehicle model yet? See *Test vehicle*.

![One ego: the commands go to the vehicle model, its speed and acceleration come back](../../doc/images/simulink/fixs_one_ego.png)

Each field in the dialog says what to enter (`[text]`, `[number > 0]`, `[whole number]`,
...), and hovering over it gives an example. A value of the wrong kind is refused when
you enter it.

| Output | What it is |
|---|---|
| `speedCmd`, `accelCmd` | Command for each ego's vehicle model (see *Speed* below) |
| `ego` | Each ego as TrafficLayer sent it: one `FixsVehBus` per ego |
| `traffic` | Every subscribed vehicle this step, `Max traffic vehicles` rows of `FixsVehBus` |
| `status` | `connected`, `simState`, `trafficTime`, `nVeh` (rows of `traffic` filled), `nEgoInNetwork`, `newData` (1 in the step a message arrived), `nDropped` |

Fields not in `SimulationSetup.VehicleMessageField` stay 0. Strings (`id`, `linkId`, ...)
are `uint8` arrays of 50 with a `<name>Length` element.

Keep the block linked to the library. The bus types come from the library's
dictionary, so a block whose link is broken no longer finds them.

### What it reads from config.yaml

- `SimulationSetup.VehicleMessageField`: the fields on the wire.
- The vehicle subscription of `XilSetup` (or `ApplicationSetup` when XIL is off): IP,
  port, and the egos (its `id` list, in that order). With no `id`, the first vehicle
  received is the ego.
- **Max traffic vehicles** `auto` uses one row per id when the subscription is by id with
  radius 0, so an ego-only setup gets exactly one. A radius, link or `all`
  subscription has no fixed count, so set a number. The block's memory is sized from
  it when the model compiles; nothing is allocated while it runs.

Editing `config.yaml` takes effect on the next run. On dSPACE, rebuild the real-time
application.

### Several egos

Every id in the subscription is an ego. `speed`, `accel`, `speedCmd`, `accelCmd` and
`ego` then carry one element per ego, in the order `config.yaml` lists the ids. The
block's icon shows that order, and so does **Ego order** on the Vehicles
tab.

- Different vehicle models: Demux `speedCmd` and `accelCmd`, feed each ego's model,
  and Mux their speeds and accelerations back in the same order (`fixs_echo.slx`,
  *vehicle models*). The same model for every ego fits a For Each subsystem.
- One field of one ego: a Selector (index k) on `ego`, then a Bus Selector. A Bus
  Selector cannot take the whole array.
- One field of every ego: a For Each subsystem with a Bus Selector inside, as
  `fixs_echo.slx` does for the speed.
- `status.nEgoInNetwork` counts the egos in the traffic network this step.

![Three egos, each with its own vehicle model: Demux the commands, Mux the answers back in config order](../../doc/images/simulink/fixs_echo_three_egos.png)

The order is recorded in the block when you choose the config file. If the ids are later
reordered in `config.yaml`, the model stops with an error naming both orders, so a
vehicle model is never silently wired to the wrong ego. Rewire, then press **Update ego
order from config file**.

### Speed

The traffic simulator plans each ego's next step from the speed your model sent:

- `accelCmd` is the acceleration it planned (the ego's `acceleration` field, so
  `VehicleMessageField` must list `acceleration`).
- `speedCmd` is its desired speed, plus **Lead time** x `accelCmd`, never below 0.

Your vehicle's speed controller lags the command, and the traffic simulator plans from
the speed it gets back, so a lagging vehicle that only follows the desired speed falls
further behind every step: it accelerates slowly and can run through a stop it should
brake for. Either use `accelCmd` as feed-forward in your vehicle's controller, or, if it
takes a speed only, set **Lead time** to about its speed response time (the time
constant of a first-order lag). Lead time makes the command briefly ask for more than
the planned acceleration when that changes suddenly; your vehicle's own limits apply.

Until an ego is in the network its command holds **Speed before entering**, with
`accelCmd` 0.

In SUMO, give the ego's vType `sigma="0"`. The vehicle model is the ego's driver, and
SUMO's random driver imperfection otherwise shows up as noise in `accelCmd`.

With VISSIM, `acceleration` comes from the driver model DLL; check it before relying on
`accelCmd`.

### Test vehicle

**FIXS Test Vehicle**, next to FIXS in the library, stands in for a vehicle model so you
can run a co-simulation before yours is ready. Wire `speedCmd` and `accelCmd` into it and
its `speed` and `accel` back into FIXS. *Ideal* returns the command as is; *First-order
lag* follows `speedCmd` with the time constant you set and adds `accelCmd` as
feed-forward, as a vehicle with a speed controller would. It is discrete, so any solver
works.

### Ego pose

Turn on **Pose input** (Vehicles tab) when your model computes the ego's motion
and should place it in the traffic simulator, as CarMaker does. A third input, `pose`,
appears:

| Element | Unit |
|---|---|
| `x`, `y` | the vehicle's front bumper in the traffic network frame (m) |
| `z` | height (m) |
| `heading` | degrees clockwise from north (east is 90) |

These are the units TrafficLayer sends and expects on the wire. From a CarMaker-style
yaw (rad, counter-clockwise from east) the heading is `90 - yaw*180/pi`, wrapped to
[0, 360).

Pose input works with one ego: TrafficLayer places one vehicle by pose. The block sends
the pose under the ego id, even before TrafficLayer has sent the ego back.
`VehicleMessageField` must list `positionX`, `positionY` and `heading`. TrafficLayer
places the ego at the pose only when it hands the ego to a vehicle simulator:
`CarMakerSetup.EnableCosimulation: true` and `EnableExternalDynamics: false`, with the
ego named by `EgoSetup.Id` or by the only subscribed id. Otherwise it reads the speed alone, as before.
`tests/Simulink/FixsEcho/config_pose.yaml` is an example.

### dSPACE

Set **Runs on** to *dSPACE real-time (ConfigurationDesk TCP)*. The block then uses the
ConfigurationDesk TCP model port blocks of `CommonLib/RealSimTemplate_dSPACE.slx`;
map them in ConfigurationDesk as described in the dSPACE guide (`doc/dSPACEDoc.md`).
On a PC with dSPACE installed, dSPACE writes its own callbacks into any model holding its
blocks (`PostLoadFcn`, `InitFcn`, `CloseFcn`, `PreSaveFcn`: `dsmpb_private ...`,
`dsrtsu_mdlpostloadfcn ...`). They come with the FIXS block because its dSPACE choice
uses those blocks. Leave them: each is guarded by `exist`, so it does nothing without
dSPACE. Nothing needs adding by hand.

The block reassembles TrafficLayer's messages from the TCP stream, so a message larger
than one TCP read is no longer misread.

## Try it

`tests/Simulink/FixsEcho` runs the block against SUMO with three egos and the Test
Vehicle: `run_fixs_echo.bat` starts SUMO and TrafficLayer, then open `fixs_echo.slx` and
press Run (`run_fixs_echo.bat one` for a single ego). `verify_fixs_echo.m` runs the same
thing headless and checks the result.

## For developers

- `tools/buildFixsLibrary.m` regenerates `FIXS.slx` and `FIXS.sldd`. Change the block
  there, not by editing the library by hand. Building needs the dSPACE RTI; using
  the library does not. It draws every line from explicit points;
  `tests/Matlab/TestFixsLibrary.m` fails on a diagonal line, a kink, overlapping
  blocks, or a dialog field without a type hint.
- `tools/makeDocImages.m` redraws the pictures in `doc/images/simulink` from the library
  and `fixs_echo.slx`. Run it after changing either.
- `+fixs/+internal/vehicleLayout.m` is the vehicle record layout. Keep it in step with
  `MsgHelper.py`; `tests/Python/unit/test_matlab_vehicle_layout.py` checks it.
- Unit tests: `matlab -batch "runtests('tests/Matlab')"`.
