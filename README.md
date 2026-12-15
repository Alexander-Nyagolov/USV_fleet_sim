# Multi-USV simulation: Gazebo Harmonic + ArduPilot Rover SITL

Simulates a fleet of USVs. Each boat is a Gazebo model with buoyancy,
hydrodynamic damping and thrusters, flown by its own ArduPilot Rover (boat
frame) SITL through the
[ArduPilot ↔ Gazebo JSON interface](https://ardupilot.org/dev/docs/sitl-with-gazebo.html).

You can control the boats in two ways, and mix them across the fleet:

* **Manual:** drive with the keyboard (`control/teleop.py`), with a joystick or
  gamepad in QGroundControl, or with RC commands in MAVProxy.
* **Autopilot:** HOLD, LOITER, GUIDED goto, formations, AUTO missions and RTL,
  from `control/fleet_cli.py`, QGroundControl or Mission Planner.

> The default vessel is **`models/hydra_460`**: a 4.6 m HDPE hull,
> 550 kg, with a single steerable outboard, built from `Hydra 460.obj`
> (see [Hydra 460 model](#hydra-460-model)). `models/sea_storm` (5.2 m,
> 980 kg, from a STEP file) is the previous vessel; switch back with
> `model_template: sea_storm` in `config/fleet.yaml`. `models/usv_template` is
> a small generic twin-thruster catamaran, kept as a third example.

```
Windows 10 host                         WSL2 Ubuntu 22.04
┌───────────────────────┐   UDP 14550   ┌──────────────────────────────────────────────┐
│ QGroundControl /      │◄──────────────┤ MAVProxy usv_0 ◄─TCP 5760─ ardurover -I0 ◄┐ │
│ Mission Planner       │  (all sysids) │ MAVProxy usv_1 ◄─TCP 5770─ ardurover -I1 ◄┤ │
└───────────────────────┘               │   │  └─ UDP 14560+10i → fleet_cli.py   JSON │ │
                                        │   └──── UDP 14561+10i → teleop.py   9002+10i│ │
                                        │                                           │ │
                                        │ gz sim (one world) ── ArduPilotPlugin per ┘ │
                                        │   model; Buoyancy, Hydrodynamics, Thruster  │
                                        └──────────────────────────────────────────────┘
```

## Layout

| Path | What |
|---|---|
| `config/fleet.yaml` | **Fleet definition**: vehicles, spawn poses, world origin and parameter files |
| `config/params/usv.parm` | ArduPilot parameters for the boats (frame, servos, starting tune) |
| `models/usv_template/` | Vessel template (`model.sdf.in`) plus shared meshes |
| `worlds/usv_water.sdf.in` | World template: flat water at z=0, buoyancy and reference buoys |
| `tools/generate_fleet.py` | Builds `generated/` from the yaml: one model per boat, the world, and the port map |
| `scripts/launch_fleet.sh` | Starts the Gazebo server and GUI, plus one SITL per boat, in tmux |
| `scripts/launch_sitl.sh` | Starts one SITL instance (called by `launch_fleet.sh`) |
| `scripts/stop_fleet.sh` | Stops everything |
| `control/fleet_cli.py` | Autopilot commands: status, arm, mode, goto, formation, rtl |
| `control/teleop.py` | Keyboard manual driving, one boat at a time |
| `control/fleet.py` | pymavlink helper used by the two scripts above |
| `setup/install_linux_deps.sh` | One-time install on native Ubuntu 24.04 + ROS 2 Jazzy (reuses its Gazebo) |
| `setup/install_waves.sh` | Optional: builds gz-waves (asv_wave_sim) into `~/gz_ws` for wave simulation |
| `plugins/` | This project's Gazebo plugins (power-limited thruster, hull manoeuvring); build with `bash plugins/build.sh` |
| `models/sea_storm/model.waves.sdf.in` | Sea Storm variant for waves: hull-mesh hydrodynamics (used when `SEA=waves`) |
| `missions/` | Example waypoint paths for `fleet_cli.py mission` |
| `HANDOFF.md` | Current state, verified results, estimates, known traps and open work |
| `models/hydra_460/` | Default vessel: Hydra 460 meshes (glTF, CAD colours), collision hull, flat and waves templates |
| `tools/cad/obj_to_gazebo.py` | CAD OBJ export (+ .mtl) to model meshes and hydrostatics report |
| `tools/cad/make_collision_mesh.py` | Decimates the CAD hull into the watertight collision mesh gz-waves needs |
| `setup/install_wsl_deps.sh` | One-time install of Gazebo Harmonic, ArduPilot and ardupilot_gazebo (WSL2 / 22.04) |

## 1a. One-time setup (native Ubuntu 24.04, or an Ubuntu 24.04 VM)

Start from a plain Ubuntu 24.04. The installer adds ROS 2 Jazzy (`ros-base`,
from packages.ros.org) if it is missing; Gazebo Harmonic comes from Jazzy's
`gz_*_vendor` packages, so nothing extra is installed for Gazebo. `scripts/env.sh` sources `/opt/ros/jazzy` and
`~/venv-ardupilot` by itself (override with `ROS_SETUP=...`).

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/Alexander-Nyagolov/USV_fleet_sim.git ~/USV_fleet_sim
cd ~/USV_fleet_sim                   # or wherever this folder lives
bash setup/install_linux_deps.sh     # needs sudo; ROS 2 + ArduPilot, 30-60 min
bash setup/install_waves.sh          # optional: gz-waves + custom plugins, for SEA=waves
cd ~/usv_sim && bash scripts/launch_fleet.sh
```

**Ubuntu VM on Windows (VirtualBox, VMware, Hyper-V):** use an Ubuntu 24.04
guest and follow the same steps. Give it at least 4 cores and 8 GB RAM, and
turn on 3D acceleration. Gazebo falls back to software rendering in most VMs,
so the GUI is slow. If the real-time factor drops, run without the window:
`HEADLESS=1 bash scripts/launch_fleet.sh`. The autopilots only need the
Gazebo server.

The installer installs ROS 2 Jazzy if needed, builds ArduPilot in `~/ardupilot`, the plugin in
`~/ardupilot_gazebo`, and links `~/usv_sim` to this folder (no spaces).
QGroundControl on the same machine receives UDP 14550 directly.

## 1b. One-time setup (Windows 10)

ArduPilot SITL and Gazebo Harmonic run on Linux, so on Windows they run in
**WSL2 + Ubuntu 22.04**. WSLg shows the Gazebo window on your Windows desktop.
WSLg on Windows 10 needs build 19044 or newer; this machine has 19045.

1. In an **Administrator** PowerShell, install WSL and Ubuntu, then reboot:
   ```powershell
   wsl --install -d Ubuntu-22.04
   ```
   After the reboot, open "Ubuntu 22.04" from the Start menu and create your Linux user. Then update WSL:
   ```powershell
   wsl --update
   ```
2. Optional: give WSL more resources. Create `%UserProfile%\.wslconfig` containing:
   ```ini
   [wsl2]
   memory=12GB
   processors=8
   ```
   Then run `wsl --shutdown` and reopen Ubuntu.
3. In Ubuntu, link this folder to a path without spaces. Some ArduPilot tools
   mishandle spaces in paths. Then run the installer, which takes 20–40 minutes:
   ```bash
   ln -s "/mnt/c/Project files/Work/Nous Autonoma/Simulation" ~/usv_sim
   cd ~/usv_sim
   bash setup/install_wsl_deps.sh
   ```
   The installer puts ArduPilot in `~/ardupilot` (tag `Rover-4.7.3` by default;
   set `ARDUPILOT_REF` to pin a version) and the plugin in `~/ardupilot_gazebo`.
4. On Windows, install [QGroundControl](https://qgroundcontrol.com) or
   Mission Planner. Allow it through the Windows Firewall on **public**
   networks, because the WSL virtual network counts as public. Without this,
   no UDP 14550 traffic gets through.

## 2. Run the fleet

```bash
cd ~/usv_sim
bash scripts/launch_fleet.sh               # uses config/fleet.yaml (3 boats)
bash scripts/launch_fleet.sh --count 6     # quick test: 6 boats in a line
HEADLESS=1 bash scripts/launch_fleet.sh    # no Gazebo GUI (faster)
SITL_CONSOLE=1 SITL_MAP=1 bash scripts/launch_fleet.sh   # MAVProxy console/map per boat
```

This opens a tmux session `usv`. Switch windows with `Ctrl-b n` / `Ctrl-b p`;
each `usv_N` window is a MAVProxy prompt for that boat. Detach with `Ctrl-b d`
and stop everything with `bash scripts/stop_fleet.sh`.

The first start of each instance takes longer while it loads default
parameters. If you change `usv.parm`, restart once with `SITL_WIPE=1` so the
stored parameters are replaced.

### Recording video

The Gazebo window has a **video recorder** button in the top toolbar (camera
icon, next to the screenshot button). Click it and pick a format (mp4) to
start; click again and choose Stop, and a dialog asks where to save. It
records the 3D view as you see it, so frame the shot first, or right-click a
boat and choose **Follow** to track it.

Settings are in `config/gui.config` under `<record_video>`:
- **Sim time:** the video plays at simulated speed even when the real-time
  factor is below 1.
- **Lockstep off:** recording never slows the fleet down.
- **Bitrate:** 4 Mbit/s.

The launcher loads this layout instead of your personal
`~/.gz/sim/8/gui.config`. To use your own, set `GZ_GUI_CONFIG=/path/to/gui.config`.

There is no recording with `HEADLESS=1`: the recorder is part of the window.

### Rendered camera videos (top view, first and third person)

Each launch adds render cameras, set in `config/fleet.yaml` under `cameras:`:

| Camera | View |
|---|---|
| `top` | overhead, straight down, North up (default 220 m above (0, 30), 254 m wide) |
| `<boat>/fpv` | first person from the bow console |
| `<boat>/chase` | third person, 14 m behind and 6 m above, fixed to the hull |

They are rendered by the Gazebo server, so they work without the window
(`HEADLESS=1`) and record each camera to its own mp4 in `recordings/`:

```bash
python3 control/fleet_cli.py record start top            # overhead
python3 control/fleet_cli.py record start usv_0/chase    # usv_0/fpv for first person
python3 control/fleet_cli.py record start usv_1          # both views of usv_1
python3 control/fleet_cli.py record start all            # every camera
python3 control/fleet_cli.py record stop                 # stop and save everything
```

To watch a camera live in the Gazebo window, add an **Image Display** from
the top-right menu and pick its topic, e.g. `/model/usv_0/camera/chase/image`.

Defaults: 1280×720, 30 fps, 4 Mbit/s. Edit poses and fields of view in
`fleet.yaml`; `CAMERAS=0` leaves the cameras out.

**Recording slows the simulation down.** Gazebo holds physics until each
camera frame is drawn. The video uses sim time, so it always plays back at
true speed, and ArduPilot stays in lock-step, so missions behave the same, but
they take longer in wall-clock time. Idle cameras cost nothing.

In waves mode the cost is mostly rebuilding the drawn sea surface on the CPU
at each scene update, not the cameras themselves. Its grid is `sea.cell_count`
in `fleet.yaml`, and the physics uses the same grid. It has to: gz-waves draws
a different random sea for each cell count, so a coarser drawn grid shows
waves the boats aren't riding, and they look like they float in air and then
sink into crests. Measured on a laptop (RTX 3050 Ti), one 720p chase camera,
wind 7.5 m/s:

| Wave grid (physics + drawn) | Recording speed |
|---|---|
| 256 (1 m cells) | 0.02× real time |
| **128 (default, 2 m cells)** | ~0.06× |

128 resolves everything longer than 4 m, and the swell at wind 7.5 is about
45 m long. The fine ripples come from the surface texture. Flat water records
at about 0.3× even on integrated graphics. To speed recording up: record
fewer cameras at once, or lower `fps` or the resolution.

**Laptops with NVIDIA and Intel graphics:** `scripts/env.sh` sends Gazebo to
the NVIDIA GPU automatically when its driver is loaded (`nvidia-smi` works).
`GZ_GPU=integrated` keeps the Intel GPU. If `nvidia-smi` fails after a kernel
update, the NVIDIA module for the new kernel is missing:
`sudo apt install linux-modules-nvidia-580-open-generic-hwe-24.04`, then reboot.

In waves mode the rendered sea surface is one 256 m tile centred on the
origin (the physics waves extend everywhere). Boats more than about 128 m
from the origin appear to float over empty sky, so keep filmed runs near the
centre; `mission ... --offset 200` puts usv_1 and usv_2 outside it.

### Ports and IDs (vehicle *i*, 0-based)

| | |
|---|---|
| MAVLink sysid | *i*+1 |
| Gazebo JSON (ArduPilotPlugin `fdm_port_in`) | 9002 + 10*i* |
| SITL TCP (MAVProxy) | 5760 + 10*i* |
| fleet_cli UDP | 14560 + 10*i* |
| teleop UDP | 14561 + 10*i* |
| GCS | `udp:<windows host>:14550`, all vehicles, told apart by sysid |

`generated/fleet.json` lists the actual values.

## 3. Control

### Autopilot
```bash
python3 control/fleet_cli.py status
python3 control/fleet_cli.py arm all
python3 control/fleet_cli.py goto usv_0 40 30                    # GUIDED to x_E=40, y_N=30
python3 control/fleet_cli.py formation line 50 50 --heading 0 --spacing 8 --arm
python3 control/fleet_cli.py formation circle 0 0 --radius 20
python3 control/fleet_cli.py mode LOITER all                     # station keeping
python3 control/fleet_cli.py rtl all
```
#### Waypoint paths (AUTO missions)

`mission` uploads a path as an ArduPilot AUTO mission. Waypoints use the same
world metres as `goto`: x = East, y = North from the Gazebo origin. The boats
spawn near (0..20, 0).

```bash
python3 control/fleet_cli.py mission usv_1 0,60 60,60 60,0 0,0 --loop --start   # typed points
python3 control/fleet_cli.py mission usv_1 --file missions/patrol.yaml --start   # 120 m loop
python3 control/fleet_cli.py mission all --file missions/survey.yaml --offset 15 --start
python3 control/fleet_cli.py mode HOLD usv_1      # stop;  mode AUTO usv_1  resumes
```

* `--start` sets AUTO, restarts at the first waypoint and arms the boat. It
  retries for up to 45 s while pre-arm checks settle. In waves, "Accels
  inconsistent" can take a minute after boot.
* `--loop` repeats the path forever. `--speed` overrides the default (`WP_SPEED`, 5 m/s).
* `--offset` shifts each boat's copy of the path that many metres East, so a
  fleet can run parallel tracks.
* Path files are YAML (`points`, optional `speed`, `loop`); see `missions/`.
* AUTO ignores RC overrides, so a running teleop doesn't interfere. The
  boat holds position at the last waypoint of a non-looping path.

QGroundControl on UDP 14550 can also plan and upload missions, one vehicle
at a time via the top-bar vehicle selector, and shows them on the map.

Waves-mode autopilot tune: `config/params/sea_storm.waves.parm` loads on
top of `sea_storm.parm` when `SEA=waves`. The most important setting is
`MOT_SPD_SCA_BASE 5`. Rover's default of 1 m/s scales steering down above
1 m/s, which left only 20 % helm at cruise, so corners went 40–50 m wide.
With the tune, the 1.2 m-sea patrol holds legs within about 1 m and
overshoots 90° corners by about 10 m. Stored parameters win over `.parm`
files, so after changing a `.parm`, launch once with `SITL_WIPE=1`.

### Manual
* **Keyboard:** `python3 control/teleop.py`. Select a boat with Tab or 1–9,
  press `m` for MANUAL, `A` to arm, then `w/s/a/d` to drive. The other boats
  stay under autopilot.
* **Joystick or gamepad:** in QGroundControl, open Vehicle Setup → Joystick,
  calibrate, and enable it. It controls the vehicle selected in QGC.
* **MAVProxy** (in a `usv_N` tmux window): `mode MANUAL`, `arm throttle`,
  `rc 3 1700`, `rc 1 1400`.

Positions in the scripts are Gazebo world ENU metres from the origin
(x = East, y = North), the same frame as `pose` in `fleet.yaml`. The Gazebo
world origin and the SITL home location both come from `world.origin`, so
Gazebo and ArduPilot positions match.

## Hydra 460 model

| | |
|---|---|
| Size (from CAD) | 4.52 m hull (4.67 m with outboard) × 1.85 m beam, keel to the top of the console fittings 1.96 m |
| Hull material | HDPE (rotomoulded polyethylene) |
| Mass | **550 kg** total [EST]: HDPE hull, deck and fittings ~320 kg, outboard 164 kg, fuel and electronics ~65 kg. In the model: hull link 386 kg + outboard 159 kg + prop 5 kg. Change `--mass` and re-run the converter when the real figure is known |
| CG | Over the centre of buoyancy (level trim), 0.30 m above the waterline [EST: no measured CG yet] |
| Hydrostatics | Draft 0.230 m, waterline length 3.97 m, freeboard 0.87 m, GM_T 1.98 m, GM_L 9.5 m |
| Propulsion | Same as the Sea Storm: 58.8 kW (80 hp) power-limited thruster, 5.5 kN bollard ahead, ±35° steering. The outboard shape and colours are the Hydra CAD's own. In waves the propeller ventilates: thrust fades to zero as the hub rises to the wave surface |
| Roll damping | `HullManoeuvring` `kP` −600 N·m·s/rad, `kPabsP` −300 [EST, ~20 % of critical]. gz-waves supplies almost none |
| Speed (sim, waves mode) | Calm: 20.1 m/s (39 kn), ~1.7° bow-up. Wind 7.5 m/s: 15.9 m/s |
| Turning (sim, waves mode) | Full helm: ~49°/s at 8 m/s. Calm: 8° peak roll. Wind 7.5 m/s, full-speed reversal: 14° peak roll, no capsize |
| Autopilot | `config/params/sea_storm.parm` (+ `.waves.parm`), unchanged; AUTO patrol at 5 m/s in wind 7.5: 13° max tilt |

It was built from the Fusion OBJ export with `tools/cad/obj_to_gazebo.py`:

```bash
~/venv-meshtools/bin/python tools/cad/obj_to_gazebo.py ~/Downloads/"Hydra 460.obj" models/hydra_460/meshes \
    --mass 550 --hull-groups Hull,Top_2 \
    --outboard-groups Body1,Body9,Body10,Body11,Body12,Body13,Body14,Body15,Body16,Body17,Body18 \
    --steer-x -2.80 --prop-xz=-3.00,-0.76
~/venv-meshtools/bin/python tools/cad/make_collision_mesh.py \
    models/hydra_460/meshes/hull_envelope.stl models/hydra_460/meshes/hull_collision.stl
```

What it does:
- **Hydrostatics:** the CAD hull body is U-shaped (open cockpit), so it
  slices it every 5 mm, fills the cockpit and finds the 550 kg waterline on
  that outer envelope.
- **Meshes:** `hull.glb` (hull, deck, console, seat, fittings) and
  `outboard.glb` (outboard with its cowling, in the steering link's frame)
  keep every CAD triangle (no decimation), the CAD's own vertex normals
  (smooth curves, crisp edges) and the `.mtl` colours. Each triangle is wound
  to agree with its CAD normal, so back-face culling can't open holes in
  open shells such as the cowling. HDPE parts (`--hdpe-materials`) get a
  waxy plastic finish, glass is translucent, and nothing is metallic
  (metal renders near-black in Gazebo).
- **Collision hull:** the filled envelope as a watertight mesh, which
  `make_collision_mesh.py` decimates to 348 triangles with the exact
  displacement and centre of buoyancy.
- **Report:** `hull_report.json` holds the flat-water buoyancy boxes, swivel
  axis, propeller hub and link masses copied into the templates.

The swivel axis and propeller hub positions are estimates from the outboard
geometry; the CAD has no separate propeller. Install the mesh tools once:
`python3 -m venv ~/venv-meshtools && ~/venv-meshtools/bin/pip install trimesh fast-simplification shapely manifold3d scipy networkx rtree scikit-image`.

To refine: a measured CG (height matters most for roll), the real outboard
and its power, and sea-trial data (top speed, turning circle, roll decay).

## Sea Storm model

| | |
|---|---|
| Size (from CAD) | 5.22 m LOA × 2.07 m beam, keel to cabin top 1.5 m |
| Mass | **980 kg** total, measured: hull 816 kg + F80 outboard 159 kg + prop 5 kg |
| CG | CAD (410.83, 0.13, −272.55) mm, measured. In the model frame: 74 mm aft of the CoB, 0.42 m above the waterline |
| Hydrostatics | Draft 0.359 m, waterline length 4.75 m, freeboard 0.70 m, GM_T 0.79 m, GM_L 8.6 m, static trim about 0.5° bow-up |
| Propulsion | Yamaha F80 (58.8 kW, 6000 rpm, 2.15:1). Swivel joint ±35° at 0.7 rad/s. Propeller thruster gives about 5.5 kN ahead and 2.2 kN astern (estimated from engine power) |
| Speed (sim) | Drag 100u + 18u². That is about 950 N at a 5 m/s cruise. Measured top speed in sim is 12.7 m/s (25 kn) |
| Turning (sim) | Full helm at top speed: about 22°/s yaw rate, 8.5° peak roll, ~2° steady inward bank. Full helm reversal at top speed: 16° peak, no capsize. Sway→roll coupling `kV`/`kVabsV` compensates for Gazebo applying hydrodynamic forces at the waterline origin instead of the CG (see the comment in `model.sdf.in`) |
| ArduPilot | `-f motorboat`. SERVO1 = GroundSteering (26), SERVO3 = Throttle (70). Parameters in `config/params/sea_storm.parm` |

`tools/cad/step_to_gazebo.py` is a headless FreeCAD script. It reads the STEP
assembly and computes hydrostatics on the hull's outer shell, which finds the
waterline for the given mass. From that it builds per-station buoyancy boxes
that match the hull's displaced volume and waterplane area. It also exports
`hull.stl` and `outboard.stl` in the model frame and writes
`meshes/hull_report.json`. With `CG_CAD_MM` set, it also splits the measured
CG across the hull, outboard and propeller links, and reports GM and static
trim. Rerun it whenever the CAD, mass or CG changes, then copy the values
marked `[CAD]` into `models/sea_storm/model.sdf.in`. Those are the boxes, the
swivel axis, the propeller position and the link CoMs (`links` in the
report):

```powershell
$env:STEP_IN="C:\Users\Alex\Downloads\hull_sea storm.step"; $env:OUT_DIR="$PWD\models\sea_storm\meshes"; $env:MASS_KG="980"; $env:CG_CAD_MM="410.83,0.13,-272.55"; $env:OUTBOARD_KG="159"; $env:PROP_KG="5"; & "C:\Program Files\FreeCAD 0.19\bin\FreeCADCmd.exe" tools\cad\step_to_gazebo.py
```

Values marked `[EST]` in the SDF are still estimates: inertia, propeller
diameter and thrust, steering rate, and damping. Refine them from sea trials,
for example acceleration runs, top speed, turning circles and roll decay. In flat mode, Gazebo models the boat in displacement mode only, so there
is no planing lift and speeds above about 5 m/s are qualitative. The waves
mode (next section) models planing from the hull mesh.

## Waves (realistic sea states)

The default sea is flat water with box buoyancy (`sea.mode: flat`). For waves,
the fleet can use [gz-waves](https://github.com/srmainwaring/asv_wave_sim)
instead. It provides an FFT wave field built from a wind-driven spectrum, plus
hydrodynamics computed per triangle of the hull mesh. That gives buoyancy,
skin friction, and pressure drag, which also produces planing lift.

One-time setup (about 10 minutes; uses sudo for apt):

```bash
bash ~/usv_sim/setup/install_waves.sh
```

(It also runs `plugins/build.sh`; rerun that alone after editing `plugins/`.)

Run with waves by setting `sea.mode: waves` in `config/fleet.yaml`, or per launch:

```bash
SEA=waves SEA_WIND_SPEED=7.5 bash ~/usv_sim/scripts/launch_fleet.sh
```

The wind speed sets the sea state (fully developed). `SEA_WIND_ANGLE_DEG`,
`SEA_STEEPNESS` and the other `sea:` keys can also be overridden as `SEA_<KEY>`.

| Wind (m/s) | Hs (m) | Sea Storm in sim (full throttle, helm reversal) |
|---|---|---|
| 0.5 | calm | 13.3 m/s, 14° peak roll (40°/s turn) |
| 5 | 0.5 | 13 m/s, 13° peak roll |
| 7.5 | 1.2 | 12–13 m/s, 16° peak roll, airborne off crests |
| 10 | 2.1 | 12–13 m/s, 26° peak roll, no capsize |

All of these run at real-time factor ≈ 1 with three boats (RTX 3050 Ti).
The rough-sea rows were measured before the outboard leg lift was added,
which makes turns sharper. In autopilot patrols at Hs 1.2 m, roll peaked
at about 40° without capsizing.

How the waves variant of Sea Storm (`model.waves.sdf.in`) differs:

* **Hull**: `meshes/hull_collision.stl` is the CAD hull decimated to 350
  triangles. Its volume is matched to the CAD displacement (0.977 m³). More
  triangles cost real-time factor: 700 triangles drops it to about 0.6.
  Regenerate with `tools/cad/make_collision_mesh.py` (needs `~/venv-meshtools`).
* **Drag**: Kerner pressure drag `cPDrag1/2 = 150/5`, `fPDrag = 0.1` (same
  for suction). Calibrated [EST] against typical resistance for a 1 t planing
  hull: 650 N gives 4.5 m/s, 1.3 kN gives 8 m/s, 2.2 kN gives 12.6 m/s, with
  3–5° bow-up trim when planing. Calm roll decay: period 1.4 s (theory
  1.5 s), damping ratio about 0.08.
* **Thrust**: `nous_usv::PowerLimitedThruster`: T = u·min(5.5 kN, η·P/Va),
  with P = 58.8 kW and η = 0.5 [EST]. Astern thrust is 2.2 kN. The result is
  full bollard pull at low speed and about 2 kN at 14 m/s. gz-sim's own
  Thruster could not be used: in propeller-speed mode (gz-sim 8.10) it
  produced runaway forces (165 kN, then NaN). Optional
  `<ventilation_depth>` (the Hydra uses 0.05 m) fades thrust to zero as the
  propeller hub reaches the gz-waves surface, so a prop out of the water on a
  crest stops pushing.
* **Outboard leg lift**: gz-sim's `LiftDrag` on the outboard link treats the
  gearcase and skeg as a 0.10 m² vertical foil [EST]. At cruise this is
  most of the steering force, because cruise thrust is small. Full helm at
  13 m/s gives a 40°/s turn, bleeding speed to about 7.5 m/s.
* **Manoeuvring**: `nous_usv::HullManoeuvring` supplies the sway and yaw
  damping, plus the `kV` roll coupling, from the flat model, and optional
  roll damping (`kP`, `kPabsP`; used by the Hydra). Panel drag alone
  gives almost no lateral grip: the boat spun out at 146°/s and capsized on a
  helm reversal.
* gz-sim's stock `Hydrodynamics` plugin is **not** loaded here. gz-waves
  registers a class under the same name, so loading both makes Gazebo
  instantiate gz-waves twice, which doubles the buoyancy.

Limits: speed barely drops in big seas (about 13 m/s even at Hs 2 m).
Added resistance from slamming and green water isn't modelled, and real
skippers throttle back anyway. Wave forces are only as good as the 350-triangle
mesh. Wind loads on the hull aren't modelled.

## Swapping in your USV model

1. Copy `models/usv_template` to `models/<your_usv>`. Put the meshes in `meshes/`
   and reference them as `model://@ASSETS@/meshes/<file>`.
2. In `model.sdf.in`, replace the geometry, mass and inertia. Keep these parts:
   * `@NAME@` and `@FDM_PORT@` placeholders, which the generator fills in.
   * An IMU sensor named `imu_sensor` on the base link, referenced by `<imuName>`,
     with `<pose degrees="true">0 0 0 180 0 0</pose>` (Z-down, as in the
     ardupilot_gazebo models). Without it ArduPilot's DCM sees the boat upside
     down and refuses to arm ("DCM Roll/Pitch inconsistent 178 deg").
   * Model frame x forward, y left, z up. Otherwise adjust
     `modelXYZToAirplaneXForwardZDown`.
   * **Buoyancy:** simple box or sphere `<collision>` shapes whose volume
     matches the hull's displacement. Use meshes for visuals only.
     Name them `buoy_*`: `tools/generate_fleet.py` splits each into
     `BUOY_STRIPS` (default 8) strips across the beam. Gazebo Harmonic's graded
     buoyancy slices every box in its own frame, so a tilted full-beam box gives
     no righting moment and a boat with its CG above the waterline capsizes.
     Strips restore the roll stiffness (BM x (1 - 1/n²)). Gazebo also
     overestimates the submerged box volume, so the Sea Storm floats about
     5 cm higher than its 0.359 m design draft.
   * **Hydrodynamics:** set damping (`xU`, `xUabsU`, … `nR`) and optionally
     added mass from tow tests or system identification.
   * **Propulsion:** one Thruster system per thruster joint, plus a `<control>`
     block in the ArduPilotPlugin for each.
     `<control channel="N">` is driven by ArduPilot `SERVO(N+1)`. PWM is mapped
     to thrust as `multiplier * ((pwm - servo_min)/(servo_max - servo_min) + offset)`.
3. Point `model_template:` in `config/fleet.yaml` at the new folder, or set it
   per vehicle.
4. Adjust `config/params/usv.parm` to match. For skid steering, use
   ThrottleLeft/Right (73/74). For a single thruster with a rudder, use
   `SERVO1_FUNCTION 26` (steering) and `SERVO3_FUNCTION 70` (throttle), switch
   the SITL frame in `launch_sitl.sh` to `-f motorboat`, and drive the rudder
   joint with a `JointPositionController` plus a `<control>` block of type
   `COMMAND`. Ideally use the same parameter file as the real boat.

## Troubleshooting

* **SITL stays at "Waiting for connection" / "No JSON sensor message received"**:
  Gazebo isn't running, isn't stepping (it must run with `-r`), or the
  vehicle's `fdm_port_in` doesn't match its instance. Check
  `generated/models/<name>/model.sdf`.
* **Gazebo GUI crashes or shows black on WSLg**: try
  `GZ_RENDER_ENGINE=ogre bash scripts/launch_fleet.sh`, update your GPU
  driver, or run with `HEADLESS=1` and use QGC only.
* **QGC sees nothing**: check the Windows Firewall rule for public networks and
  the GCS IP printed by the SITL window. To send elsewhere, override it with
  `GCS_HOST=<ip> bash scripts/launch_fleet.sh`.
* **Sim runs slower than real time with many boats**: ArduPilot uses lock-step,
  so each SITL waits for Gazebo. Use `HEADLESS=1` and give WSL more CPUs.
* **Throttle keeps dropping back / boat crawls at 1–2 m/s under a script**:
  a `teleop.py` still running somewhere keeps sending neutral (1500) overrides
  to its boat, which fights other scripts. Quit teleop (`q`) before running
  scripts on the same boat.
* **All boats "NO HEARTBEAT" / MAVProxy shows "no link"** while Gazebo
  still runs: the Gazebo clock was reset or jumped back, for example by the
  GUI's reset button. ArduPilot runs in lock-step with Gazebo and can't
  recover. Restart with `stop_fleet.sh` and `launch_fleet.sh`. Don't use
  Gazebo's reset or pause; use `fleet_cli.py reset <boat>` to right or move boats.
* **Boat capsized** (keel up in Gazebo): right it without restarting anything:
  ```bash
  python3 control/fleet_cli.py reset usv_0            # upright in place, same heading
  python3 control/fleet_cli.py reset all --spawn      # everyone back to the spawn poses
  python3 control/fleet_cli.py autoright              # leave running: rights any boat
                                                      # tilted >70 deg for 3 s
  ```
  Both disarm the boat and switch it to HOLD (so it doesn't resume an old
  GUIDED target). Re-arm with `arm usv_0` or `A` in teleop. If arming
  reports "Accels inconsistent", wait about 15 s. The teleport keeps the boat's
  velocity, and water drag damps it out. `autoright` sends its disarm on SITL's
  spare SERIAL1 port (TCP 5762+10*i), so `fleet_cli.py` and teleop keep working alongside it.
  Gazebo's *Reset* button is not a substitute: with lock-step SITL attached it
  resets Gazebo's clock under ArduPilot and the boats can lose buoyancy and sink.
* **Boat capsizes in hard turns at speed**: check the `kV`/`kVabsV` terms in the
  Hydrodynamics block. Without them a full-helm reversal at top speed rolls the Sea
  Storm over. If you change the CG height, damping (`yV`, `yVabsV`) or thrust,
  re-tune them: start from `kV = -h*yV` with h = half the CG height above the
  model origin, and the same for `kVabsV`.
* **Boat flips or jitters**: lower the CoM, increase roll/heave damping (`kP`,
  `zW`), or make sure the collision volume supports the mass.

## Useful references
* ArduPilot SITL with Gazebo: https://ardupilot.org/dev/docs/sitl-with-gazebo.html
* ArduPilot boat setup: https://ardupilot.org/rover/docs/boat-configuration.html
* ardupilot_gazebo plugin: https://github.com/ArduPilot/ardupilot_gazebo
* Example USV (BlueBoat) for Gazebo: https://github.com/ArduPilot/SITL_Models
