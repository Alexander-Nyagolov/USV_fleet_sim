#!/usr/bin/env python3
"""Fleet command line - autopilot-level control of the simulated USVs.

Vehicles are addressed by name (usv_0) or sysid (1), or "all".
Positions are world ENU metres (x = East, y = North) from the Gazebo origin.

Examples:
  python3 control/fleet_cli.py status
  python3 control/fleet_cli.py arm all
  python3 control/fleet_cli.py mode GUIDED all
  python3 control/fleet_cli.py goto usv_0 40 30          # x_east y_north
  python3 control/fleet_cli.py speed all 2.0
  python3 control/fleet_cli.py formation line 50 50 --heading 0 --spacing 8
  python3 control/fleet_cli.py formation circle 0 0 --radius 20
  python3 control/fleet_cli.py mode HOLD all
  python3 control/fleet_cli.py rtl all
  python3 control/fleet_cli.py disarm all
  python3 control/fleet_cli.py reset usv_0               # right a capsized boat in place
  python3 control/fleet_cli.py reset all --spawn         # all boats back to their spawn poses
  python3 control/fleet_cli.py autoright                 # watchdog: right any boat that capsizes

Missions (AUTO): waypoints in world metres, typed or from a YAML file
(see missions/). Boats in the same command get the path shifted by --offset
metres per boat so they don't collide.
  python3 control/fleet_cli.py mission usv_1 0,60 60,60 60,0 0,0 --loop --start
  python3 control/fleet_cli.py mission usv_1 --file missions/patrol.yaml --start
  python3 control/fleet_cli.py mission all --file missions/survey.yaml --offset 15 --start
  python3 control/fleet_cli.py mode HOLD usv_1           # stop; "mode AUTO usv_1" resumes
QGroundControl / Mission Planner (UDP 14550) also work for planning and show the path.

Video (render cameras from fleet.yaml `cameras:`, saved as mp4 in recordings/):
  python3 control/fleet_cli.py record start top            # overhead view
  python3 control/fleet_cli.py record start usv_0/chase    # third person; usv_0/fpv = first person
  python3 control/fleet_cli.py record start usv_1          # both views of usv_1
  python3 control/fleet_cli.py record start all            # every camera
  python3 control/fleet_cli.py record stop                 # stop everything being recorded
"""
from __future__ import annotations

import argparse
import math
import sys
import json
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fleet import ROVER_MODES, Fleet, load_fleet, mavutil  # noqa: E402
import gz_world  # noqa: E402

UPRIGHT_Z = 0.05  # model-origin height when floating level (see README: Sea Storm rides ~5 cm high)


def right_boat(world: str, name: str, spawn: dict | None = None) -> None:
    """Teleport `name` upright, in place (keeping its bow direction) or to its spawn pose."""
    if spawn is not None:
        x, y, yaw = spawn["x_east"], spawn["y_north"], math.radians(spawn["yaw_deg"])
    else:
        p = gz_world.poses(world)[name]
        x, y, yaw = p.x, p.y, p.bow_yaw
    gz_world.set_pose(world, name, x, y, UPRIGHT_Z, yaw)
    print(f"  {name}: upright at ({x:.1f}, {y:.1f}), heading {(90 - math.degrees(yaw)) % 360:.0f} deg")


RECORD_DIR = Path(__file__).resolve().parent.parent / "recordings"
RECORD_STATE = RECORD_DIR / ".active.json"
BOAT_VIEWS = ("fpv", "chase")


def camera_services(doc: dict, specs: list[str]) -> dict[str, str]:
    """Camera names (top, usv_0/fpv, ...) -> CameraVideoRecorder service."""
    names = [v["name"] for v in doc["vehicles"]]
    cams: list[str] = []
    for spec in specs:
        if spec == "all":
            cams += ["top"] + [f"{n}/{view}" for n in names for view in BOAT_VIEWS]
        elif spec == "top":
            cams.append("top")
        elif spec in names:
            cams += [f"{spec}/{view}" for view in BOAT_VIEWS]
        elif "/" in spec and spec.split("/", 1)[0] in names and spec.split("/", 1)[1] in BOAT_VIEWS:
            cams.append(spec)
        else:
            raise SystemExit(f"unknown camera '{spec}': use top, all, <boat>, <boat>/fpv or <boat>/chase "
                             f"(boats: {', '.join(names)})")
    out = {}
    for c in dict.fromkeys(cams):
        if c == "top":
            out[c] = "/camera/top/record_video"
        else:
            boat, view = c.split("/")
            out[c] = f"/model/{boat}/camera/{view}/record_video"
    return out


def record(action: str, specs: list[str], out_dir: Path) -> int:
    doc = load_fleet()
    if not doc.get("cameras", False):
        print("Cameras are off in this launch (fleet.yaml cameras.enabled / CAMERAS=0). Relaunch with them on.")
        return 1
    active = json.loads(RECORD_STATE.read_text()) if RECORD_STATE.exists() else {}
    if action == "start":
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        for cam, srv in camera_services(doc, specs or ["top"]).items():
            if cam in active:
                print(f"  {cam}: already recording -> {active[cam]}")
                continue
            path = str((out_dir / f"{cam.replace('/', '_')}_{stamp}.mp4").resolve())
            try:
                ok = gz_world.record_video(srv, True, path)
            except Exception as exc:  # gz CLI missing, service timeout, ...
                ok, path = False, f"{exc}"
            if ok:
                active[cam] = path
                print(f"  {cam}: recording -> {path}")
            else:
                print(f"  {cam}: could not start ({path or 'refused'}). Is the fleet running with cameras?")
    else:
        if specs:
            cams = camera_services(doc, specs)
        else:  # everything we started; with no record of any, stop every camera anyway
            every = camera_services(doc, ["all"])
            cams = {c: srv for c, srv in every.items() if c in active} or every
        stopped = []
        for cam, srv in cams.items():
            try:
                gz_world.record_video(srv, False)
            except Exception as exc:
                print(f"  {cam}: stop failed ({exc})")
                continue
            if cam in active:
                stopped.append((cam, active.pop(cam)))
        for cam, path in stopped:  # the encoder finalizes the file just after the reply
            for _ in range(40):
                if Path(path).exists() and Path(path).stat().st_size > 0:
                    break
                time.sleep(0.25)
            p = Path(path)
            print(f"  {cam}: saved {path} ({p.stat().st_size / 1e6:.1f} MB)" if p.exists()
                  else f"  {cam}: stopped, but {path} was not written (see the gz-server tmux window)")
        if not stopped:
            print("  nothing was recording")
    RECORD_DIR.mkdir(parents=True, exist_ok=True)
    RECORD_STATE.write_text(json.dumps(active, indent=1))
    return 0


def autoright(tilt_limit: float, delay: float, disarm: bool) -> int:
    """Watch Gazebo poses; right any boat tilted past tilt_limit for `delay` seconds."""
    doc = load_fleet()
    world = doc["world"]
    vehicles = {v["name"]: v for v in doc["vehicles"]}
    links = {}
    if disarm:
        # SITL SERIAL1 (TCP 5762 + 10*i) is a spare MAVLink port, so this never
        # blocks the UDP ports that fleet_cli.py / teleop.py use.
        for n, v in vehicles.items():
            links[n] = mavutil.mavlink_connection(
                f"tcp:127.0.0.1:{v['sitl_tcp_port'] + 2}", source_system=254, source_component=191
            )
    print(f"Watching {list(vehicles)} - righting after {delay:.0f} s beyond {tilt_limit:.0f} deg. Ctrl-C to stop.")
    since: dict[str, float] = {}
    try:
        while True:
            now = time.time()
            for name, p in gz_world.poses(world).items():
                if name not in vehicles:
                    continue
                if p.tilt_deg < tilt_limit:
                    since.pop(name, None)
                    continue
                since.setdefault(name, now)
                if now - since[name] < delay:
                    continue
                print(f"{time.strftime('%H:%M:%S')} {name} capsized (tilt {p.tilt_deg:.0f} deg)")
                if name in links:
                    links[name].mav.command_long_send(
                        vehicles[name]["sysid"], 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                        0, 0, 21196, 0, 0, 0, 0, 0,
                    )
                    links[name].mav.set_mode_send(
                        vehicles[name]["sysid"], mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, ROVER_MODES["HOLD"]
                    )
                    print(f"  {name}: disarmed, HOLD (re-arm to continue)")
                right_boat(world, name)
                since.pop(name, None)
            time.sleep(0.5)
    except KeyboardInterrupt:
        return 0


def print_status(fleet: Fleet) -> None:
    fleet.poll(1.5)
    print(f"{'name':<10}{'sysid':>6}  {'link':<5}{'armed':<7}{'mode':<10}{'x_E':>8}{'y_N':>8}{'hdg':>7}{'gs m/s':>8}  last msg")
    for v in fleet.vehicles:
        s = v.state
        print(
            f"{v.name:<10}{v.sysid:>6}  {'ok' if s.alive else '--':<5}{'yes' if s.armed else 'no':<7}{s.mode:<10}"
            f"{s.x_east:>8.1f}{s.y_north:>8.1f}{s.heading_deg:>7.0f}{s.groundspeed:>8.2f}  {s.last_text}"
        )


def formation_targets(kind: str, n: int, cx: float, cy: float, heading_deg: float, spacing: float, radius: float):
    """Return n (x_east, y_north) slots. heading_deg is compass (0 = North, 90 = East)."""
    if kind == "line":  # line abreast, perpendicular to heading
        h = math.radians(heading_deg)
        # unit vector to the right of the heading, in ENU
        rx, ry = math.cos(h), -math.sin(h)
        return [(cx + (k - (n - 1) / 2) * spacing * rx, cy + (k - (n - 1) / 2) * spacing * ry) for k in range(n)]
    if kind == "column":  # in trail along the heading
        h = math.radians(heading_deg)
        fx, fy = math.sin(h), math.cos(h)
        return [(cx - k * spacing * fx, cy - k * spacing * fy) for k in range(n)]
    if kind == "circle":
        return [(cx + radius * math.cos(2 * math.pi * k / n), cy + radius * math.sin(2 * math.pi * k / n)) for k in range(n)]
    raise ValueError(kind)


def start_auto(v, timeout: float = 45.0) -> bool:
    """AUTO from the first waypoint, then arm (retrying while pre-arm checks
    settle; in waves 'Accels inconsistent' can take a while after boot)."""
    v.release_override()  # a teleop override would otherwise hold the throttle
    v.set_mode("AUTO")
    v.poll(0.5)
    v.set_current_wp(1)
    end = time.time() + timeout
    while time.time() < end:
        v.arm()
        v.poll(1.5)
        if v.state.armed:
            print(f"  {v.name}: armed, AUTO")
            return True
    print(f"  {v.name}: NOT armed after {timeout:.0f} s ({v.state.last_text}); retry: fleet_cli.py arm {v.name}")
    return False


def load_mission(point_args: list[str], path: str | None):
    """Waypoints from 'x,y' strings or a YAML file -> (points, speed, loop)."""
    speed, loop = None, False
    if path:
        import yaml
        with open(path) as f:
            doc = yaml.safe_load(f)
        pts = [tuple(map(float, p)) for p in doc["points"]]
        speed, loop = doc.get("speed"), bool(doc.get("loop", False))
    else:
        try:
            pts = [tuple(float(c) for c in a.split(",")) for a in point_args]
        except ValueError:
            raise SystemExit("waypoints must be x,y pairs, e.g. 0,60 60,60")
    if not pts or any(len(p) != 2 for p in pts):
        raise SystemExit("give at least one waypoint as x,y (or --file)")
    return pts, speed, loop


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status")
    for c in ("arm", "disarm"):
        p = sub.add_parser(c)
        p.add_argument("vehicles", nargs="+")
        p.add_argument("--force", action="store_true")
    p = sub.add_parser("mode")
    p.add_argument("mode")
    p.add_argument("vehicles", nargs="+")
    p = sub.add_parser("goto", help="GUIDED goto x_east y_north (sets GUIDED)")
    p.add_argument("vehicle")
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p = sub.add_parser("speed")
    p.add_argument("vehicles", nargs="+")
    p.add_argument("speed", type=float)
    p = sub.add_parser("rtl")
    p.add_argument("vehicles", nargs="+")
    p = sub.add_parser("formation", help="send all vehicles to formation slots (GUIDED)")
    p.add_argument("kind", choices=["line", "column", "circle"])
    p.add_argument("x", type=float)
    p.add_argument("y", type=float)
    p.add_argument("--heading", type=float, default=0.0, help="compass deg, 0 = North")
    p.add_argument("--spacing", type=float, default=8.0)
    p.add_argument("--radius", type=float, default=15.0)
    p.add_argument("--arm", action="store_true", help="also arm the vehicles")
    p = sub.add_parser("mission", help="upload an AUTO waypoint path (world x_east,y_north metres)")
    p.add_argument("vehicles", help="name, sysid, comma list (usv_0,usv_2) or all")
    p.add_argument("points", nargs="*", help="waypoints as x,y (metres East,North)")
    p.add_argument("--file", help="YAML with points: [[x, y], ...] and optional speed / loop")
    p.add_argument("--speed", type=float, help="m/s along the path (default: WP_SPEED, 5 m/s)")
    p.add_argument("--loop", action="store_true", help="repeat the path forever")
    p.add_argument("--offset", type=float, default=0.0,
                   help="with several boats: shift each boat's path this many metres East")
    p.add_argument("--start", action="store_true", help="also arm and switch to AUTO (from waypoint 1)")
    p = sub.add_parser("reset", help="right capsized boats (disarms them first)")
    p.add_argument("vehicles", nargs="+")
    p.add_argument("--spawn", action="store_true", help="move to the spawn pose instead of righting in place")
    p = sub.add_parser("record", help="record mp4 video from the render cameras (Gazebo server side)")
    p.add_argument("action", choices=["start", "stop"])
    p.add_argument("cameras", nargs="*",
                   help="top, all, <boat> (fpv+chase), <boat>/fpv, <boat>/chase; "
                        "start defaults to top, stop to everything recording")
    p.add_argument("--dir", default=str(Path(__file__).resolve().parent.parent / "recordings"),
                   help="output folder (default recordings/)")
    p = sub.add_parser("autoright", help="watchdog: right any boat that stays capsized")
    p.add_argument("--tilt", type=float, default=70.0, help="tilt (deg) that counts as capsized")
    p.add_argument("--delay", type=float, default=3.0, help="seconds beyond --tilt before righting")
    p.add_argument("--no-disarm", action="store_true", help="leave the autopilot armed")

    args = ap.parse_args()
    if args.cmd == "autoright":
        return autoright(args.tilt, args.delay, not args.no_disarm)
    if args.cmd == "record":
        return record(args.action, args.cameras, Path(args.dir))

    fleet = Fleet("api_port")
    print("Connecting...")
    fleet.connect(timeout=5.0)

    if args.cmd == "status":
        print_status(fleet)
        return 0

    if args.cmd in ("arm", "disarm"):
        for v in fleet.select(args.vehicles):
            (v.arm if args.cmd == "arm" else v.disarm)(force=args.force)
    elif args.cmd == "mode":
        for v in fleet.select(args.vehicles):
            v.set_mode(args.mode)
    elif args.cmd == "goto":
        (v,) = fleet.select(args.vehicle)
        v.set_mode("GUIDED")
        fleet.poll(0.3)
        v.goto_enu(args.x, args.y)
    elif args.cmd == "speed":
        for v in fleet.select(args.vehicles):
            v.set_speed(args.speed)
    elif args.cmd == "rtl":
        for v in fleet.select(args.vehicles):
            v.set_mode("RTL")
    elif args.cmd == "reset":
        doc = load_fleet()
        spawns = {v["name"]: v["spawn"] for v in doc["vehicles"]}
        targets = fleet.select(args.vehicles)
        for v in targets:
            v.release_override()
            v.disarm(force=True)
            v.set_mode("HOLD")  # so re-arming doesn't resume an old GUIDED/AUTO target
        fleet.poll(0.5)
        for v in targets:
            right_boat(doc["world"], v.name, spawns[v.name] if args.spawn else None)
        print("  Disarmed, HOLD. Re-arm when ready (arm <vehicle>, or A in teleop); if it")
        print("  reports 'Accels inconsistent', wait ~15 s for the IMUs to settle.")
    elif args.cmd == "mission":
        points, speed, loop = load_mission(args.points, args.file)
        speed = args.speed if args.speed is not None else speed
        loop = args.loop or loop
        names = args.vehicles if args.vehicles == "all" else args.vehicles.split(",")
        for k, v in enumerate(fleet.select(names)):
            # Messages are only read when polled; earlier boats in this loop can
            # take ~45 s to arm, so refresh before judging the link dead.
            deadline = time.time() + 5
            while not v.state.alive and time.time() < deadline:
                v.poll(0.5)
            if not v.state.alive:
                print(f"  {v.name}: no heartbeat - skipped. Is the fleet running? If MAVProxy (tmux window"
                      f" {v.name}) says 'no link', restart it: bash scripts/stop_fleet.sh && launch again")
                continue
            pts = [(x + k * args.offset, y) for x, y in points]
            v.upload_mission(pts, speed=speed, loop=loop)
            print(f"  {v.name}: {len(pts)} waypoints{' (looping)' if loop else ''}"
                  f"{f' at {speed:g} m/s' if speed else ''}: " + " ".join(f"({x:.0f},{y:.0f})" for x, y in pts))
            if args.start:
                start_auto(v)
        if not args.start:
            print("  Start with: fleet_cli.py mode AUTO <vehicle>  (and arm it)")
    elif args.cmd == "formation":
        slots = formation_targets(args.kind, len(fleet.vehicles), args.x, args.y, args.heading, args.spacing, args.radius)
        for v, (tx, ty) in zip(fleet.vehicles, slots):
            v.set_mode("GUIDED")
            if args.arm:
                v.arm()
        fleet.poll(0.5)
        for v, (tx, ty) in zip(fleet.vehicles, slots):
            v.goto_enu(tx, ty)
            print(f"  {v.name} -> ({tx:.1f}, {ty:.1f})")

    fleet.poll(1.0)
    print_status(fleet)
    return 0


if __name__ == "__main__":
    sys.exit(main())
