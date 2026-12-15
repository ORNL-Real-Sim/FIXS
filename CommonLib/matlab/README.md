# FIXS Simulink block

One block connects a Simulink model to FIXS TrafficLayer as one ego vehicle, on a host
PC or on dSPACE. It replaces the RealSim subsystem copied into each model and the
`RealSimInitSimulink` call in the model's `InitFcn`: the block reads `config.yaml`
itself every time the model updates.

## Setup

Put this folder (`CommonLib/matlab` in a FIXS checkout or release) on the MATLAB path:

```matlab
addpath('C:\path\to\FIXS\CommonLib\matlab')
```

Or set it once for every MATLAB you start, without changing MATLAB itself:

```bat
setx MATLABPATH "C:\path\to\FIXS\CommonLib\matlab"
```

MATLAB reads `MATLABPATH` when it starts, so restart it afterwards. The block then
appears in the Simulink Library Browser under **FIXS**.

The folder holds `FIXS.slx` (the library), `FIXS.sldd` (the `FixsVehBus` and
`FixsStatusBus` types), the `+fixs` code the block runs, and `fixs_socket.mexw64`
(the host-PC transport, built by `scripts/dispatch/6_mex_realsim_socket.ps1`).

## Use

1. Drag **FIXS** from the Library Browser into your model.
2. Double-click it and set **Config file**. A relative path is taken from the model's
   folder.
3. Connect your vehicle's actual speed (m/s) and acceleration (m/s^2) to the two
   inputs, and `speedCmd` to your vehicle's speed controller. To send the ego's
   position too, see *Ego pose* below.

| Output | What it is |
|---|---|
| `speedCmd`, `accelCmd` | Command for your vehicle model (see *Speed* below) |
| `ego` | The ego vehicle as TrafficLayer sent it (`FixsVehBus`) |
| `traffic` | Every subscribed vehicle this step, `Max vehicles` rows of `FixsVehBus` |
| `status` | `connected`, `simState`, `trafficTime`, `nVeh` (rows of `traffic` filled), `egoInNetwork`, `newData` (1 in the step a message arrived), `nDropped` |

Fields not in `SimulationSetup.VehicleMessageField` stay 0. Strings (`id`, `linkId`, ...)
are `uint8` arrays of 50 with a `<name>Length` element.

Keep the block linked to the library. The bus types come from the library's
dictionary, so a block whose link is broken no longer finds them.

### What it reads from config.yaml

- `SimulationSetup.VehicleMessageField`: the fields on the wire.
- The vehicle subscription of `XilSetup` (or `ApplicationSetup` when XIL is off): IP,
  port, and the ego id (its first `id`).
- **Max vehicles** `auto` uses one row per id when the subscription is by id with
  radius 0, so an ego-only setup gets exactly one. A radius, link or `all`
  subscription has no fixed count, so set a number. The block's memory is sized from
  it when the model compiles; nothing is allocated while it runs.

Editing `config.yaml` takes effect on the next run. On dSPACE, rebuild the real-time
application.

### Speed

- **Speed command:** *Traffic desired speed* passes the traffic simulator's desired
  speed through. *Look-ahead from actual speed* advances your actual speed by
  **Look-ahead time** toward it. Until the ego is in the network the command holds
  **Speed before the ego enters**.
- **Speed sent back to traffic:** *Input ports* sends your vehicle's speed. *Ideal*
  and *First-order lag of the command* need no vehicle model, which lets you run a
  co-simulation before yours is ready. The lag is a continuous block, so use a
  continuous solver.

### Ego pose

Turn on **Pose input port** (Vehicles tab) when your model computes the ego's motion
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

The block sends the pose under the ego id, even before TrafficLayer has sent the ego back.
`VehicleMessageField` must list `positionX`, `positionY` and `heading`. TrafficLayer
places the ego at the pose only when it hands the ego to a vehicle simulator:
`CarMakerSetup.EnableCosimulation: true` and `EnableExternalDynamics: false`, with the
ego named by `EgoSetup.Id` or by the only subscribed id. Otherwise it reads the speed alone, as before.
`tests/Simulink/FixsEcho/config_pose.yaml` is an example.

### dSPACE

Set **Transport** to *dSPACE (ConfigurationDesk TCP)*. The block then uses the
ConfigurationDesk TCP model port blocks of `CommonLib/RealSimTemplate_dSPACE.slx`;
map them in ConfigurationDesk as described in the dSPACE guide (`doc/dSPACEDoc.md`).
The model needs the dSPACE model port block callback in its `InitFcn`, which
ConfigurationDesk adds to the models it manages:

```matlab
if any(exist('dsmpb_private', 'file') ~= 0), dsmpb_private('dsmpb_mdlclblib', 'Init', bdroot); end
```

The block reassembles TrafficLayer's messages from the TCP stream, so a message larger
than one TCP read is no longer misread.

## Try it

`tests/Simulink/FixsEcho` runs the block against SUMO with no vehicle model:
`run_fixs_echo.bat` starts SUMO and TrafficLayer, then open `fixs_echo.slx` and press
Run. `verify_fixs_echo.m` runs the same thing headless and checks the result.

## For developers

- `tools/buildFixsLibrary.m` regenerates `FIXS.slx` and `FIXS.sldd`. Change the block
  there, not by editing the library by hand. Building needs the dSPACE RTI; using
  the library does not.
- `+fixs/+internal/vehicleLayout.m` is the vehicle record layout. Keep it in step with
  `MsgHelper.py`; `tests/Python/unit/test_matlab_vehicle_layout.py` checks it.
- Unit tests: `matlab -batch "runtests('tests/Matlab')"`.
