# The FIXS window (`FIXS.bat --gui`)

One window for running a co-sim and, next, for setting its scenario up (#78).
Two tabs are working today (**Run** and **Machine**). The third, **Scenario**, is
where the yaml editor designed in [wireframes.md](wireframes.md) (#121, #142) will
go.

```
FIXS.bat --gui          (Windows)      ./FIXS.sh --gui          (Linux)
run_cosim.py --gui      (from a source checkout: scripts/cosim/run_cosim.py --gui)
```

Double-clicking `FIXS.bat` (or running `./FIXS.sh` with no arguments from a
terminal) prints the common options and asks for them once. Type `gui` there to
open the window.

## The Run tab

The top bar picks the **TestRun**, a saved run setup (a combo; **All TestRuns** shows
the full list beside the form, and the window remembers that choice), and holds
**Run** / **Stop**. Below it, the left column has one row each for the **car** (its
picture; a click opens the car picker), controller, scenario, driver, simulators and
the machine's **CARLA**, with the log under them. The right column is the **track**,
full height: the map picker and the map, where a click opens the map and route editor. Dragging the line between the columns gives either side more room, and the window remembers it. The controller is the app's script: a map change switches to a controller
that lists the map and keeps the rest, and a controller change keeps the map (and
the same scenario yaml when the new one offers it). The rows read
the scenario yaml, so they show what the run will actually do. Options, the bridge
engine, app arguments and the command sit under **Options and command**.

The tabs stay in step: coming back to the Run tab re-reads the scenario yaml, and
a CARLA change saved in the Machine tab (or made to `~/.fixs/carla.json` outside
the window) re-reads the machine, so the header, the CARLA row and what is
installed in CARLA follow it.

**Machine tab.** One row each for FIXS, CARLA, Python, SUMO and Maps, with a status
dot; CARLA and Python open their editor in place. **Check this machine** runs the
Doctor and puts each problem under its row (the full report is folded under *Every
check*). `carla.json` keeps a `known` entry per CARLA mode and `--version --json`
reports it with the installs found on disk (`carla_known`), so switching between a
source build and a packaged release loses neither path; the form says when it
differs from what the machine uses until it is saved.

**Look.** `gui/style.py` holds one base font (10 pt) and theme-aware colours.
Secondary text is muted by colour, never shrunk, and text wraps or elides with a
tooltip instead of being cut. `test_gui_style.py` checks the rules.

**Car.** The row shows the ego car the scenario drives, with a picture and its
paint. **Change car…** opens the car picker:

- A list of the vehicle library's cars and a few stock CARLA cars.
- A header with a turntable picture (24 views, drag to turn), the headline numbers,
  the paint swatches (the car's factory colours, the scenario's own, or a custom
  colour) and a plate text on a real state plate (from the vehicle library) or a plain one.
- A **data set** selector and one page per subsystem (Powertrain, Battery & energy,
  Brakes & regen, Tires, Aero & road load, Body), laid out like CarMaker's vehicle
  data set. Each backend keeps its own model of a car: the CARLA data set comes from
  the bundle's `vehicle.yaml`, and others (a CarMaker vehicle, a Simulink
  calibration) from `datasets.yaml` beside it in the library. Values the library
  marks as placeholders are tagged *estimate*.

The pick is remembered per scenario (`~/.fixs/gui_state.json`) and reaches the run
as `--ego` / `--ego-color` / `--ego-plate` + `--ego-plate-style`. The engine writes them
into the run's copy of the yaml (`CarlaSetup.EgoBlueprint` / `EgoColor` / `EgoPlate`);
the scenario file itself is not edited. The plate shows in CARLA on a car built with a
plate part (see Carla/README.md); an older build keeps its own.

**Pictures.** `Carla/vehicles/preview.py` renders the bundle's source model on this
machine, once, into `~/.fixs/vehicles/<id>/preview/`. A render is stored as the car
with grey paint plus the paint mask (from the manifest's `materials.paint`), so a new
paint colour is a blend, not a re-render. A rig-only release, which has no source
model, ships the same layers in its `preview/` (`prep_vehicle.py --pack` adds them).

**Track and route.** The Track card is a live map of the run's map (`mapview.MapPreview`:
scroll zooms, drag pans, Shift+scroll turns) with the app's own route dashed (read
from the app's `ego.rou.xml`) and a custom route solid. **Open map…** opens the map
window: the OpenDRIVE roads and the SUMO network on a Roads / Street map / Satellite
background, a picker of every map (a library-only map can **Download road files**,
`run_cosim --fetch-map NAME`, which caches the bundle without cooking it into CARLA),
and the **Map library** panel (GitHub CLI installed and signed in, releases
listable). **Edit route…** draws the ego route: click where it starts and where it
ends, add stops by dragging the line; a click near a road takes whichever direction
and carriageway routes. The route is saved under `~/.fixs/routes/`, remembered per
scenario, and reaches the run as `--ego-route FILE`: `fixs.sumo.scenario()` swaps it
in for the ego of any app with an `ego.rou.xml`, and a scenario with CARLA also gets
`CarlaSetup.EgoRoutePoints` in the run's copy of the yaml.

## The Scenario tab

The Scenario tab shows the scenario yaml the Run tab points at as a board
(`gui/scenario_canvas.py` over `gui/scenario_model.py`): the traffic simulator,
TrafficLayer, application and XIL clients, CARLA, CarMaker, the data log and the
views as blocks, and TraCI and the client subscriptions as wires labelled with
their port and message kinds. Every block that can be off has one switch (CARLA is
one block, server and bridge together); the data log is wired to CARLA because only
the CARLA bridges write `DataLogSetup`. The inspector edits a block's keys in plain
words, the checks catch port clashes and settings TrafficLayer refuses, and the
YAML strip shows what Save writes.

**New ▾** starts from a template or duplicates the file; **Undo / Redo** cover every
edit. **Save** edits the file in place and keeps its comments: an untouched file
round-trips byte-identical. **Use in Run tab** points the Run tab at a saved file,
and a save refreshes the Run tab. Block positions are kept per file in
`~/.fixs/scenario_layouts/`.

## How it is built: the engine is the backend

The window does not implement co-simulation. Each button starts `run_cosim` with
flags, the same command a terminal user would type, and the Run tab shows that
command before it runs. The engine therefore behaves identically from a terminal
and from the window, and nothing has to be kept in sync between the two.

| Layer | Where | What it owns |
|---|---|---|
| Qt widgets | `scripts/cosim/gui/app.py` | layout, and turning the form into a request |
| toolkit-free core | `scripts/cosim/gui/core.py` | form -> flags, starting / reading / stopping the child, log tagging |
| engine | `scripts/cosim/run_cosim.py` | everything a run does |

The Scenario editor will use the same split. It will load and save yaml through
`CommonLib/ConfigHelper.py` and write back with comments preserved, so it never
duplicates the engine's defaults.

## Engine hooks the window relies on

These are ordinary `run_cosim` flags. Scripts can use them too.

| Flag | What it does |
|---|---|
| `--list apps\|maps\|setups\|vehicles` | the declared apps (with the staged path of each scenario yaml), the maps on this machine merged with the map library, the saved run setups, the ego cars (library and stock) with their data sets |
| `--ego BLUEPRINT`, `--ego-color R,G,B` | the ego car and paint for this run, instead of the scenario's; saved with the setup like the other flags |
| `--ego-plate TEXT`, `--ego-plate-style own\|generic\|IL\|TN\|CA\|VA\|GA\|AZ` | the ego's licence plate (`CarlaSetup.EgoPlate`); either alone keeps the other half of the saved plate, `--ego-plate ""` clears it; saved with the setup |
| `--json` | with `--list`, `--doctor`, `--version`: one JSON document on stdout; anything else printed on the way goes to stderr |
| `--stop-file PATH` | stops the run as Ctrl+C would, as soon as `PATH` exists (env `FIXS_STOP_FILE`) |
| `--setup --carla-mode packaged\|source\|client` | CARLA setup with no prompts: `--carla-root`, `--ue4-root`, `--env-python` |
| `--app-args "..."` | arguments for the application, passed to it as `COSIM_APP_ARGS` (the contract FIXS_Applications' `run_cosim.bat` already uses) |

**Why a stop file and not a signal.** Every teardown in a run (SUMO,
TrafficLayer, the bridge, the app, CARLA) sits in a `finally` block, and only
Ctrl+C unwinds those. On Windows a GUI parent can't deliver Ctrl+C to a child,
and `CTRL_BREAK` kills Python without running any `finally`. The stop file
becomes a KeyboardInterrupt in the run's main thread instead, so it goes through
exactly the Ctrl+C path. Measured on a SUMO + TrafficLayer stack: stopped in
1.5 s, exit 130, no process left behind.

If a run doesn't stop within 20 s (it is blocked in one long subprocess call, such
as a cook or the standalone bridge), **Stop** turns into **Force stop**, which ends
the whole process tree. **Machine > Clean up** (`--cleanup`) sweeps up anything
left over.

## Rules for the child process

- **stdin is closed.** The engine uses `stdin.isatty()` to decide whether it may
  ask a human, and every prompt answers EOF with a default or a clean exit. An
  open pipe that nobody writes to would park an unguarded `input()` forever.
- **Own process group.** Force stop uses it to take the whole tree.
- **`FIXS_REEXEC` is not passed on.** Each run decides for itself whether to
  switch to the configured python, as it does from a terminal.

## Installing the toolkit

The window needs PySide6 (Qt for Python). `environment.yml` includes
`PySide6-Essentials`. For an env built before that line, the first `--gui`
installs it:

1. The python that ran `--gui` already has PySide6: the window opens there.
2. Else, the env in `~/.fixs/carla.json` has it: the window opens there.
3. Else, it installs `PySide6-Essentials` into that env and opens there. This
   goes through `env_setup`'s usual install rule: a FIXS conda env is written to
   without asking, a shared interpreter only after a yes.

**Windows + conda: ICU.** Qt6Core imports ICU by its unversioned names from
Windows' own `icuuc.dll`. A conda env that has the `icu` package (libxml2 pulls it
in) puts ICU 75 on the DLL path, and that copy exports only versioned names.
Importing Qt then fails with *"DLL load failed ... The specified procedure could
not be found"*. `gui.prefer_system_icu()` loads the System32 copy first. It
affects only the window's own process.

**Linux.** Qt 6.5+ needs `libxcb-cursor0` from the system
(`sudo apt install libxcb-cursor0`). Without it Qt reports that it *could not
load the Qt platform plugin "xcb"*. A headless host (a CARLA render box over SSH)
doesn't need the window; it keeps using `--serve` / `--peer`.

## Tests

- `tests/Python/unit/test_frontend_hooks.py`: the engine flags above.
- `tests/Python/unit/test_gui_core.py`: flags, log tagging, and stop / force-stop
  against real child processes.
- `tests/Python/unit/test_gui_window.py`: the window against a canned backend,
  offscreen. Skipped when PySide6 isn't installed.
- `tests/Python/unit/test_gui_car.py`: the car row, the flags a pick becomes, the
  car picker.
- `tests/Python/unit/test_ego_vehicle_row.py`: `--ego` / `--ego-color` in the engine.
- `tests/Python/unit/test_vehicle_summary_preview.py`: `--list vehicles` and the
  repaintable preview.
