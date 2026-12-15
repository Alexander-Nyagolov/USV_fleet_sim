# Handoff: multi-USV simulation (Gazebo Harmonic + ArduPilot Rover SITL)

Last updated 2026-12-15. How to install and use everything is in
[README.md](README.md); this file is the state of the work, what has been
verified, what is still an estimate, and the traps found along the way.

## Where things stand

- **Repo:** https://github.com/Alexander-Nyagolov/USV_fleet_sim (public),
  branch `main`. Pushed: the base sim and the automatic ROS 2 install.
  **Not yet committed:** everything from "Video" and "Hydra 460" below
  (`git status` shows it).
- **Machine:** Ubuntu 24.04 laptop, ROS 2 Jazzy (its Gazebo Harmonic, gz-sim
  8.10), ArduPilot Rover-4.7.3 in `~/ardupilot`, gz-waves in `~/gz_ws`,
  RTX 3050 Ti (driver 580.196) + Intel UHD. The project folder has a space in
  its path; always run it as `~/usv_sim` (a symlink), since ArduPilot tools
  break on spaces.
- **Default run:** 3 × Hydra 460 in waves at wind 7.5 m/s:
  ```bash
  SEA=waves SEA_WIND_SPEED=7.5 bash ~/usv_sim/scripts/launch_fleet.sh
  ```
  Runs at ~0.98× real time with the Gazebo window open.
- **Next target:** the same repo on an Ubuntu 24.04 VM under Windows. The
  installer (`setup/install_linux_deps.sh`) now installs ROS 2 Jazzy itself;
  untested on a clean VM.

## What exists

| Area | State |
|---|---|
| Fleet | N boats from `config/fleet.yaml`; generator builds models, world and port map into `generated/` |
| Vessels | **`hydra_460`** (default, 4.6 m HDPE, 550 kg), `sea_storm` (5.2 m, 980 kg), `usv_template` (small catamaran) |
| Sea | `flat` (box buoyancy) or `waves` (gz-waves FFT sea + hull-mesh hydrodynamics) |
| Plugins (`plugins/`) | `PowerLimitedThruster` (thrust = min(bollard, ηP/V), propeller ventilation on the gz-waves surface), `HullManoeuvring` (sway/yaw grip, roll coupling, roll damping) |
| Control | `fleet_cli.py`: status, arm, mode, goto, formation, mission (AUTO, YAML paths), reset/autoright, record; `teleop.py` keyboard |
| Video | GUI record button (`config/gui.config`); server-side cameras per boat (`fpv`, `chase`) and `top`, recorded with `fleet_cli.py record` |
| CAD tools | `tools/cad/obj_to_gazebo.py` (OBJ+MTL → glTF meshes, hydrostatics, boxes), `make_collision_mesh.py` (348-tri gz-waves hull), `step_to_gazebo.py` (FreeCAD, STEP) |

## Verified results (in sim)

**Hydra 460 (550 kg HDPE), waves mode** (`usv_1`, manual, full throttle):

| | Calm | Wind 7.5 m/s (Hs ~1.2 m) |
|---|---|---|
| Top speed | 20.1 m/s (39 kn) | 15.9 m/s |
| Full-helm turn | ~49°/s, 8° roll | ~49°/s, 14° peak roll |
| Full-speed helm reversal | 9° peak roll | 14° peak roll, no capsize |

- **AUTO patrol (5 m/s, wind 7.5):** 90 s with 13° max tilt. The 700 kg
  cross-track figures (median 1.1 m) were not re-measured.
- **Flat mode:** floats level (0.6° tilt), 6 cm high (box-buoyancy
  artefact, same as the Sea Storm).
- **Hydrostatics** (from the filled hull envelope): draft 0.230 m, freeboard
  0.87 m, waterline length 3.97 m, GM_T 1.98 m, GM_L 9.5 m. The collision mesh
  reproduces the 0.550 m³ displacement and CoB exactly.

**Video recording speed** (RTX 3050 Ti, one 720p camera, waves):
~0.06× real time with the 128 wave grid (default); 0.02× at 256.
Recording uses sim time, so videos play at true speed and missions stay
correct, just slower in wall time. Idle cameras cost nothing.

## Estimates to replace with real data

Marked `[EST]` in the model templates. In order of impact:

1. **Hydra mass:** 550 kg is an estimate for an HDPE hull (hull and fittings
   ~320 kg, outboard 164 kg, fuel and electronics ~65 kg). Re-run
   `obj_to_gazebo.py --mass` and copy the report into the templates when known.
2. **Hydra CG height:** assumed 0.30 m above the waterline, with the CG over
   the CoB for level trim. It drives roll in turns and waves.
2. **Hydra outboard:** the user chose to keep the Sea Storm's 80 hp model
   (58.8 kW, 164 kg, 5.5 kN bollard). The real engine and propeller are
   unknown; the swivel axis (CAD x −2.80 m) and propeller hub (x −3.00,
   z −0.76 m) were placed by eye from the outboard geometry.
3. **Manoeuvring coefficients:** the Sea Storm's, scaled (sway ×0.72, yaw
   ×0.55, roll coupling for a 0.30 m CG). Calibrate from turning circles.
4. **Drag:** gz-waves `cPDrag`/`cSDrag` were calibrated for a 1 t planing
   hull and are reused unchanged.
5. **Inertia:** radii of gyration 0.62 / 1.06 / 1.10 m.

Most useful sea-trial data: top speed vs throttle, turning circle and yaw
rate at a few speeds, roll decay, and a measured CG.

## Traps found the hard way

- **Never use Gazebo's reset or pause buttons.** They break ArduPilot's
  lock-step: every boat reports "no link" / NO HEARTBEAT, and only
  `stop_fleet.sh` + relaunch recovers. Use `fleet_cli.py reset <boat>
  [--spawn]` to right or move boats.
- **Double buoyancy:** gz-waves' Hydrodynamics plugin has the same class name
  as gz-sim's. Loading both doubles buoyancy, so the waves templates must not
  include gz-sim's.
- **gz-sim Thruster (angular-velocity mode) runs away** (165 kN, then NaN),
  which is why `PowerLimitedThruster` exists. The ArduPilotPlugin only
  publishes commands when servo packets arrive, so plugin command timeouts
  default to off.
- **Rover 4.7 parameters that mattered:** `MOT_SPD_SCA_BASE` (default 1 m/s)
  scaled steering down to ~20% at 5 m/s, which made 40–50 m-wide corners;
  `.waves.parm` sets 5. Stored EEPROM overrides `.parm` files: relaunch with
  `SITL_WIPE=1` after changing them.
- **`DO_SET_MISSION_CURRENT` outside AUTO** causes a sticky SCurve internal
  error (0x20000000) that blocks arming until reboot. `fleet_cli` only sends
  it in AUTO.
- **A boat starting a mission more than ~1 km from its first waypoint**
  once drove away from it in AUTO. Cause unknown; `reset --spawn` then
  restart fixed it.
- **A forgotten `teleop.py`** keeps sending neutral RC overrides and fights
  the autopilot and scripts. Check for stray teleop processes when boats act
  sluggish.
- **The mission command skipped live boats** as "no heartbeat" because each
  boat's messages are only read when polled. Fixed: it now polls for 5 s
  before deciding.
- **gz-sim 8's GUI VideoRecorder has no service**; only its button starts it.
  Scripted recording uses the server-side `CameraVideoRecorder` on camera
  sensors instead.
- **Recording in waves is slow because of the drawn sea, not the GPU:** the
  wave surface is rebuilt on the CPU at each scene update.
- **The drawn and physics wave grids must match.** gz-waves draws a
  different random sea for each `cell_count`; a coarser drawn grid (an
  earlier speed-up) made the boats look like they were sinking into crests
  they weren't riding. `sea.cell_count` (128) now sets both.
- **Light hulls backflip off waves without propeller ventilation:** at
  550 kg the Hydra launched off a crest at full throttle and flipped, with the
  thruster still pushing in the air. `PowerLimitedThruster` now fades thrust
  over `ventilation_depth` (0.05 m) as the hub reaches the gz-waves surface.
  A wider band (0.2 m) also cut calm top speed by 35 %, because the planing
  hull lifts the hub.
- **gz-waves gives almost no roll damping;** `HullManoeuvring` `kP`/`kPabsP`
  add it (without it the 550 kg Hydra rolled 42° running straight in wind 7.5).
- **The gz-waves CMake target can't be linked** (it lists CGAL_Core/CGAL as
  libraries, but CGAL 5 is header-only), so `plugins/CMakeLists.txt` links
  `libgz-waves1` by file and builds without it if absent.
- **The drawn sea is one 256 m tile around the origin.** Boats beyond
  ~128 m appear to float over sky; `mission --offset 200` sends usv_1 and
  usv_2 there. Physics is unaffected.
- **NVIDIA after kernel updates:** the HWE kernel moved to 7.0 without its
  NVIDIA module, so Gazebo silently ran on Intel graphics. Fix:
  `sudo apt install linux-modules-nvidia-580-open-generic-hwe-24.04` and
  reboot. `scripts/env.sh` then sends Gazebo to the NVIDIA GPU (PRIME
  offload); `GZ_GPU=integrated` opts out.
- **CAD hulls can be open shells:** the Hydra's hull body is U-shaped (open
  cockpit), so its own volume (0.867 m³) is not the displacement.
  `obj_to_gazebo.py` fills the cockpit slice by slice. A single convex hull
  over hull + deck overestimated displacement by 12%, and decimating a
  convex hull failed; the marching-cubes envelope is what works.
- **Metallic materials render near-black** in Gazebo (no reflection probe),
  so nothing is exported metallic. (The earlier "metallic 0.25" rule never
  fired: the MTL spells it "Aluminum".)
- **Decimation and generated normals made the Hydra look faceted, and the
  cowling (an open shell) see-through:** Gazebo culls back faces and ignores
  glTF `doubleSided`. The converter now keeps every triangle with the CAD
  normals, wound to agree with them.
- **XML comments can't contain `--`**, so CLI flags in template header
  comments break generation.

## Open work and ideas

- **Commit and push** the uncommitted work (video cameras, GUI recorder,
  GPU offload, wave grid, Hydra 460 (HDPE, 550 kg), plugin changes, `obj_to_gazebo.py`, this file).
- **Test the full install on the Windows VM** (Ubuntu 24.04 guest).
  Expect software rendering there; use `HEADLESS=1` if it runs slowly.
- Replace the estimates above with measured data and re-tune.
- A Hydra-specific ArduPilot parameter file if its tune needs to diverge
  (it currently reuses `sea_storm.parm` + `.waves.parm`).
- Optionally tile the drawn sea, or make the top camera follow the fleet,
  for filming beyond ±128 m.
- The flat-mode Hydra keeps the Sea Storm's displacement-mode damping and
  `gz-sim-thruster-system` (constant thrust per command); only waves mode has
  the power-limited thruster and planing behaviour.

## Pointers

- Hydra source files: `~/Downloads/Hydra 460.obj` + `.mtl` (not in the
  repo). Rebuild commands are in the README, "Hydra 460 model".
- Generated numbers: `models/hydra_460/meshes/hull_report.json`.
- Mesh tools environment: `~/venv-meshtools` (install line in the README).
- Recordings: `recordings/` (git-ignored).
