#!/usr/bin/env python3
"""Render per-vehicle Gazebo models, the world, and the SITL port map from config/fleet.yaml.

Outputs (all under generated/, safe to delete):
  generated/models/<name>/model.sdf, model.config   one model per vehicle
  generated/worlds/<world>.sdf                      world with all vehicles included
  generated/fleet.json                              port/sysid map for control/ scripts
  generated/fleet.env                               same, sourceable by bash launch scripts

Usage:
  python3 tools/generate_fleet.py [config/fleet.yaml] [--count N --spacing M]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover
    sys.exit("PyYAML missing: python3 -m pip install --user pyyaml")

# abspath (not resolve) keeps a symlinked, space-free project path such as
# ~/usv_sim intact - some ArduPilot tools break on paths with spaces.
ROOT = Path(os.path.abspath(__file__)).parent.parent
GEN = ROOT / "generated"

FDM_PORT_BASE = 9002
SITL_TCP_BASE = 5760
API_PORT_BASE = 14560
TELEOP_PORT_BASE = 14561
PORT_STRIDE = 10


def render(text: str, subs: dict[str, str]) -> str:
    for key, val in subs.items():
        text = text.replace(f"@{key}@", str(val))
    left = re.findall(r"@[A-Z_]+@", text)
    if left:
        raise ValueError(f"Unsubstituted placeholders: {sorted(set(left))}")
    return text


# Gazebo Harmonic's graded buoyancy slices each box with a plane that stays
# horizontal in the BOX's own frame (gz-sim 8.10 Buoyancy.cc: "TODO: Transform
# plane and slice the shape"). A tilted box therefore keeps its upright
# centre of buoyancy, so a full-beam box gives no roll righting moment and a
# hull with its CG above the waterline capsizes. Splitting each buoyancy box
# into narrow strips across the beam restores the waterplane inertia (BM is
# reduced by a factor 1 - 1/n^2) because each strip's immersion follows its
# own height. Applied to box collisions named buoy_* with no rotation.
BUOY_STRIPS = int(os.environ.get("BUOY_STRIPS", "8"))
_BUOY_RE = re.compile(
    r'(?P<indent>[ \t]*)<collision name="(?P<name>buoy_[^"]*)">\s*'
    r"<pose>(?P<pose>[^<]+)</pose>\s*"
    r"<geometry><box><size>(?P<size>[^<]+)</size></box></geometry>\s*"
    r"</collision>"
)


def split_buoyancy_boxes(sdf_text: str, strips: int = BUOY_STRIPS) -> str:
    if strips <= 1:
        return sdf_text

    def repl(m: re.Match) -> str:
        pose = [float(t) for t in m["pose"].split()]
        sx, sy, sz = (float(t) for t in m["size"].split())
        if any(abs(a) > 1e-9 for a in pose[3:]):
            return m.group(0)  # rotated box: leave as is
        ind, w = m["indent"], sy / strips
        out = []
        for k in range(strips):
            y = pose[1] - sy / 2 + w * (k + 0.5)
            out.append(
                f'{ind}<collision name="{m["name"]}_s{k}">\n'
                f"{ind}  <pose>{pose[0]:.4f} {y:.4f} {pose[2]:.4f} 0 0 0</pose>\n"
                f"{ind}  <geometry><box><size>{sx:.4f} {w:.4f} {sz:.4f}</size></box></geometry>\n"
                f"{ind}</collision>"
            )
        return "\n".join(out)

    return _BUOY_RE.sub(repl, sdf_text)


# --- Sea state (gz-waves) ----------------------------------------------------
GZ_WAVES_MODELS = Path(os.environ.get(
    "GZ_WAVES_MODELS", Path.home() / "gz_ws/src/asv_wave_sim/gz-waves-models"))
SEA_DEFAULTS = {
    "mode": "flat",          # flat | waves
    "algorithm": "fft",      # fft (wind-driven spectrum) | trochoid | sinusoid
    "wind_speed": 5.0,       # m/s at 10 m; fully developed Hs ~ 0.21 U^2 / g
    "wind_angle_deg": 135,   # direction the wind/waves travel, deg CCW from East
    "steepness": 2.0,        # fft horizontal choppiness (0 = rounded crests)
    "tile_size": 256,        # m, repeated wave tile
    "cell_count": 128,       # FFT grid (power of 2), physics AND drawn surface; 2 m cells,
                             # waves >= 4 m. 256 = finer but render cameras record ~4x slower
}


def sea_config(cfg: dict) -> dict:
    sea = {**SEA_DEFAULTS, **(cfg.get("sea") or {})}
    for key in SEA_DEFAULTS:  # env overrides: SEA=waves, SEA_WIND_SPEED=8, ...
        env = os.environ.get("SEA" if key == "mode" else f"SEA_{key.upper()}")
        if env is not None:
            sea[key] = type(SEA_DEFAULTS[key])(env) if key != "mode" else env
    if sea["mode"] not in ("flat", "waves"):
        raise ValueError(f"sea.mode must be flat or waves, not {sea['mode']!r}")
    sea["hs_fully_developed_m"] = round(0.21 * sea["wind_speed"] ** 2 / 9.81, 2)
    return sea


def write_sea_model(sea: dict, out_dir: Path) -> None:
    """generated/models/sea: the gz-waves 'waves' model with our sea state."""
    src = GZ_WAVES_MODELS / "world_models" / "waves"
    if not (src / "model.sdf").exists():
        raise FileNotFoundError(f"gz-waves models not found at {src} - run setup/install_waves.sh")
    text = (src / "model.sdf").read_text(encoding="utf-8")
    text = re.sub(r'<model name="[^"]*">', '<model name="sea">', text, count=1)
    wave = (
        f"<wave>\n          <algorithm>{sea['algorithm']}</algorithm>\n"
        f"          <tile_size>{sea['tile_size']}</tile_size>\n"
        f"          <cell_count>{sea['cell_count']}</cell_count>\n"
        f"          <wind_speed>{sea['wind_speed']}</wind_speed>\n"
        f"          <wind_angle_deg>{sea['wind_angle_deg']}</wind_angle_deg>\n"
        f"          <steepness>{sea['steepness']}</steepness>\n        </wave>"
    )
    # Physics and the drawn surface MUST share one grid: gz-waves draws a new
    # random sea for each cell count, so different counts give the boats
    # waves you can't see (they float in air, then bury in drawn crests).
    text, n = re.subn(r"<wave>.*?</wave>", lambda _m: wave, text, flags=re.S)
    if n != 2:
        raise ValueError(f"expected 2 <wave> blocks (model + visual) in {src / 'model.sdf'}, found {n}")
    out_dir.mkdir(parents=True)
    (out_dir / "model.sdf").write_text(text, encoding="utf-8", newline="\n")
    shutil.copy(src / "model.config", out_dir / "model.config")
    (out_dir / "materials").symlink_to(src / "materials", target_is_directory=True)


# --- Render cameras ------------------------------------------------------------
# Server-side camera sensors with gz-sim's CameraVideoRecorder: they render
# only while something subscribes (a recording, or an Image Display in the
# GUI), so idle cameras cost nothing. Started/stopped with
#   python3 control/fleet_cli.py record start|stop <camera>
# Poses: [x, y, z, roll, pitch, yaw], metres / degrees. Top camera in world
# ENU looking straight down with North up; boat cameras relative to base_link
# (x forward, z up; positive pitch tilts the view down).
CAMERA_DEFAULTS = {
    "enabled": True,
    "width": 1280,
    "height": 720,
    "fps": 30,
    "bitrate": 4000000,
    "top": {"pose": [0.0, 30.0, 220.0], "hfov_deg": 60.0},
    "fpv": {"pose": [0.6, 0.0, 1.6, 0.0, 12.0, 0.0], "hfov_deg": 90.0},
    "chase": {"pose": [-14.0, 0.0, 6.0, 0.0, 20.0, 0.0], "hfov_deg": 70.0},
}
SENSORS_SYSTEM = (
    '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">\n'
    "      <render_engine>ogre2</render_engine>\n"
    "    </plugin>"
)


def camera_config(cfg: dict) -> dict:
    cam = {**CAMERA_DEFAULTS}
    for key, val in (cfg.get("cameras") or {}).items():
        cam[key] = {**CAMERA_DEFAULTS[key], **val} if isinstance(CAMERA_DEFAULTS.get(key), dict) else val
    env = os.environ.get("CAMERAS")
    if env is not None:
        cam["enabled"] = env.strip().lower() not in ("0", "false", "no", "off", "")
    return cam


def camera_sensor_xml(name: str, cam: dict, view: dict, topic: str, service: str,
                      pose_rad: list[float], indent: str) -> str:
    x, y, z, r, p, yw = pose_rad
    lines = [
        f'<sensor name="{name}" type="camera">',
        f"  <pose>{x} {y} {z} {r:.6f} {p:.6f} {yw:.6f}</pose>",
        f"  <topic>{topic}</topic>",
        f"  <update_rate>{cam['fps']}</update_rate>",
        "  <always_on>true</always_on>",
        "  <camera>",
        f"    <horizontal_fov>{math.radians(view['hfov_deg']):.6f}</horizontal_fov>",
        f"    <image><width>{cam['width']}</width><height>{cam['height']}</height><format>R8G8B8</format></image>",
        "    <clip><near>0.1</near><far>3000</far></clip>",
        "  </camera>",
        '  <plugin filename="gz-sim-camera-video-recorder-system" name="gz::sim::systems::CameraVideoRecorder">',
        f"    <service>{service}</service>",
        "    <use_sim_time>true</use_sim_time>",
        f"    <fps>{cam['fps']}</fps>",
        f"    <bitrate>{cam['bitrate']}</bitrate>",
        "  </plugin>",
        "</sensor>",
    ]
    return "\n".join(indent + ln for ln in lines)


def boat_cameras_xml(name: str, cam: dict) -> str:
    out = []
    for view in ("fpv", "chase"):
        x, y, z, r, p, yw = (list(cam[view]["pose"]) + [0] * 6)[:6]
        out.append(camera_sensor_xml(
            f"camera_{view}", cam, cam[view],
            f"/model/{name}/camera/{view}/image", f"/model/{name}/camera/{view}/record_video",
            [x, y, z, math.radians(r), math.radians(p), math.radians(yw)], "      "))
    return "\n".join(out)


def add_boat_cameras(sdf_text: str, xml: str) -> str:
    """Insert sensors into the vessel's base_link (before its closing tag)."""
    m = re.search(r'<link name="base_link">', sdf_text)
    if not m:
        raise ValueError("vessel model has no base_link to mount cameras on")
    end = sdf_text.index("</link>", m.end())
    return sdf_text[:end] + "  <!-- render cameras (generate_fleet.py) -->\n" + xml + "\n    " + sdf_text[end:]


def top_camera_xml(cam: dict) -> str:
    x, y, z = cam["top"]["pose"][:3]
    # optical axis (+x) pointing down, image up (+z) towards North
    sensor = camera_sensor_xml("camera", cam, cam["top"], "/camera/top/image", "/camera/top/record_video",
                               [0, 0, 0, 0.0, math.pi / 2, math.pi / 2], "        ")
    return (
        '<model name="top_camera">\n'
        "      <static>true</static>\n"
        f"      <pose>{x} {y} {z} 0 0 0</pose>\n"
        '      <link name="link">\n'
        f"{sensor}\n"
        "      </link>\n"
        "    </model>"
    )


def load_config(path: Path, count: int | None, spacing: float) -> dict:
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    if count is not None:
        cfg["vehicles"] = [
            {"name": f"usv_{i}", "pose": [i * spacing, 0.0, 90.0]} for i in range(count)
        ]
    vehicles = cfg.get("vehicles") or []
    if not vehicles:
        raise ValueError("fleet.yaml: no vehicles defined")
    names = [v["name"] for v in vehicles]
    if len(set(names)) != len(names):
        raise ValueError(f"fleet.yaml: duplicate vehicle names in {names}")
    for n in names:
        if not n.replace("_", "").isalnum():
            raise ValueError(f"vehicle name '{n}' must be alphanumeric/underscore (used in topics)")
    return cfg


def buoys_xml(extent: int = 100, step: int = 25) -> str:
    out = []
    for x in range(-extent, extent + 1, step):
        for y in range(-extent, extent + 1, step):
            color = "1 0.2 0.2 1" if (x, y) == (0, 0) else "1 0.8 0 1"
            vname = f"buoy_{x}_{y}".replace("-", "m")
            out.append(f'        <visual name="{vname}">')
            out.append(f"          <pose>{x} {y} 0.15 0 0 0</pose>")
            out.append("          <geometry><cylinder><radius>0.25</radius><length>0.5</length></cylinder></geometry>")
            out.append(f"          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>")
            out.append("        </visual>")
    return "\n".join(out)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config", nargs="?", default=str(ROOT / "config" / "fleet.yaml"))
    ap.add_argument("--count", type=int, help="ignore the vehicles list and spawn N vehicles in a line")
    ap.add_argument("--spacing", type=float, default=10.0, help="spacing (m) used with --count")
    args = ap.parse_args()

    cfg = load_config(Path(args.config), args.count, args.spacing)
    world = cfg["world"]
    origin = world["origin"]
    default_template = cfg.get("model_template", "usv_template")
    default_params = cfg.get("params", [])
    default_frame = cfg.get("sitl_frame", "motorboat-skid")
    sea = sea_config(cfg)
    waves = sea["mode"] == "waves"
    cam = camera_config(cfg)

    if GEN.exists():
        shutil.rmtree(GEN / "models", ignore_errors=True)
        shutil.rmtree(GEN / "worlds", ignore_errors=True)
    (GEN / "models").mkdir(parents=True, exist_ok=True)
    (GEN / "worlds").mkdir(parents=True, exist_ok=True)

    includes = []
    fleet = []
    for i, v in enumerate(cfg["vehicles"]):
        name = v["name"]
        template = v.get("model_template", default_template)
        tdir = ROOT / "models" / template
        model_in = tdir / ("model.waves.sdf.in" if waves else "model.sdf.in")
        if not model_in.exists():
            raise FileNotFoundError(
                f"{model_in} not found" + (" - this vessel has no wave (gz-waves) variant" if waves else "")
            )

        subs = {"NAME": name, "FDM_PORT": FDM_PORT_BASE + PORT_STRIDE * i, "ASSETS": template}
        out_dir = GEN / "models" / name
        out_dir.mkdir(parents=True)
        sdf_text = render(model_in.read_text(encoding="utf-8"), subs)
        sdf_text = split_buoyancy_boxes(sdf_text)
        if cam["enabled"]:
            sdf_text = add_boat_cameras(sdf_text, boat_cameras_xml(name, cam))
        ET.fromstring(sdf_text.encode("utf-8"))  # well-formedness check
        (out_dir / "model.sdf").write_text(sdf_text, encoding="utf-8", newline="\n")
        cfg_in = tdir / "model.config.in"
        if cfg_in.exists():
            (out_dir / "model.config").write_text(
                render(cfg_in.read_text(encoding="utf-8"), subs), encoding="utf-8", newline="\n"
            )

        x, y, yaw_deg = (list(v.get("pose", [0, 0, 0])) + [0, 0, 0])[:3]
        z = v.get("z", 0.0)
        includes.append(
            "    <include>\n"
            f"      <uri>model://{name}</uri>\n"
            f"      <name>{name}</name>\n"
            f"      <pose>{x} {y} {z} 0 0 {math.radians(yaw_deg):.6f}</pose>\n"
            "    </include>"
        )

        params = [str((ROOT / p)) for p in v.get("params", default_params)]  # per-vehicle list replaces the default
        if waves:  # foo.parm -> also foo.waves.parm (tune for the hull-mesh model), if present
            params = [q for p in params
                      for q in (p, p[: -len(".parm")] + ".waves.parm")
                      if q == p or Path(q).exists()]
        for p in params:
            if not Path(p).exists():
                raise FileNotFoundError(f"param file {p} not found")

        fleet.append(
            {
                "name": name,
                "instance": i,
                "sysid": i + 1,
                "fdm_port": FDM_PORT_BASE + PORT_STRIDE * i,
                "sitl_tcp_port": SITL_TCP_BASE + PORT_STRIDE * i,
                "api_port": API_PORT_BASE + PORT_STRIDE * i,
                "teleop_port": TELEOP_PORT_BASE + PORT_STRIDE * i,
                "spawn": {"x_east": x, "y_north": y, "yaw_deg": yaw_deg},
                "param_files": params,
                "sitl_frame": v.get("sitl_frame", default_frame),
                "model_template": template,
            }
        )

    world_subs = {
        "WORLD_NAME": world["name"],
        "LAT": origin["lat"],
        "LON": origin["lon"],
        "ALT": origin.get("alt", 0.0),
        "VEHICLES": "\n".join(includes),
        "BUOYS": buoys_xml(),
        "SENSORS_SYSTEM": SENSORS_SYSTEM if cam["enabled"] else "",
        "CAMERAS": top_camera_xml(cam) if cam["enabled"] else "",
    }
    if waves:
        write_sea_model(sea, GEN / "models" / "sea")
        world_template = world.get("waves_template", "worlds/usv_waves.sdf.in")
    else:
        world_template = world["template"]
    world_text = render((ROOT / world_template).read_text(encoding="utf-8"), world_subs)
    ET.fromstring(world_text.encode("utf-8"))
    world_file = GEN / "worlds" / f"{world['name']}.sdf"
    world_file.write_text(world_text, encoding="utf-8", newline="\n")

    home = f"{origin['lat']},{origin['lon']},{origin.get('alt', 0.0)},0"
    fleet_doc = {
        "world": world["name"],
        "world_file": str(world_file),
        "origin": {"lat": origin["lat"], "lon": origin["lon"], "alt": origin.get("alt", 0.0)},
        "sea": sea,
        "cameras": cam["enabled"],
        "home": home,
        "gcs_port": cfg.get("gcs", {}).get("port", 14550),
        "vehicles": fleet,
    }
    (GEN / "fleet.json").write_text(json.dumps(fleet_doc, indent=2), encoding="utf-8", newline="\n")

    q = shlex.quote
    env_lines = [
        "# Generated by tools/generate_fleet.py - do not edit",
        f"WORLD_NAME={q(world['name'])}",
        f"WORLD_FILE={q(str(world_file))}",
        f"HOME_LOCATION={q(home)}",
        f"GCS_PORT={fleet_doc['gcs_port']}",
        f"NUM_VEHICLES={len(fleet)}",
        "VEHICLE_NAMES=(" + " ".join(q(v["name"]) for v in fleet) + ")",
        "VEHICLE_PARAMS=(" + " ".join(q(",".join(v["param_files"])) for v in fleet) + ")",
        "VEHICLE_FRAMES=(" + " ".join(q(v["sitl_frame"]) for v in fleet) + ")",
    ]
    (GEN / "fleet.env").write_text("\n".join(env_lines) + "\n", encoding="utf-8", newline="\n")

    print(f"Generated {len(fleet)} vehicle(s) in world '{world['name']}':")
    for v in fleet:
        print(
            f"  [{v['instance']}] {v['name']:<10} {v['model_template']}/{v['sitl_frame']}  sysid={v['sysid']:<3} json={v['fdm_port']} "
            f"sitl_tcp={v['sitl_tcp_port']} api={v['api_port']} teleop={v['teleop_port']}"
        )
    if waves:
        print(f"Sea: {sea['algorithm']} waves, wind {sea['wind_speed']} m/s toward {sea['wind_angle_deg']} deg "
              f"(fully developed Hs ~ {sea['hs_fully_developed_m']} m)")
    else:
        print("Sea: flat water")
    print(f"World: {world_file}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
