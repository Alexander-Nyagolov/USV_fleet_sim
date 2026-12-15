"""Ground-truth poses from Gazebo and teleporting models (capsize recovery).

Uses the `gz` CLI (no Python bindings needed): one `gz topic -e` call returns
every model's pose, and the world's set_pose service moves a model.
Run with scripts/env.sh sourced, or from a shell where `gz sim` works.
"""
from __future__ import annotations

import math
import re
import subprocess
from dataclasses import dataclass

_POSE_RE = re.compile(r'pose \{\s*name: "(?P<name>[^"]+)"(?P<body>.*?)\n\}', re.S)
_BLOCK_RE = re.compile(r"(position|orientation) \{([^}]*)\}")
_FIELD_RE = re.compile(r"([xyzw]): (\S+)")


@dataclass
class Pose:
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

    @property
    def tilt_deg(self) -> float:
        """Angle between the boat's up axis and world up (0 = upright, 180 = keel up)."""
        cos_tilt = 1.0 - 2.0 * (self.qx ** 2 + self.qy ** 2)
        return math.degrees(math.acos(max(-1.0, min(1.0, cos_tilt))))

    @property
    def bow_yaw(self) -> float:
        """ENU yaw (rad, 0 = East) of the bow direction, valid even when capsized."""
        bx = 1.0 - 2.0 * (self.qy ** 2 + self.qz ** 2)
        by = 2.0 * (self.qx * self.qy + self.qw * self.qz)
        return math.atan2(by, bx)


def _run(args: list[str], timeout: float = 5.0) -> str:
    res = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
    if res.returncode != 0:
        raise RuntimeError(f"{' '.join(args[:4])}... failed: {res.stderr.strip()}")
    return res.stdout


def poses(world: str) -> dict[str, Pose]:
    """Current world pose of every model, by name."""
    out = _run(["gz", "topic", "-e", "-t", f"/world/{world}/pose/info", "-n", "1"])
    result: dict[str, Pose] = {}
    for m in _POSE_RE.finditer(out):
        vals = {"position": {}, "orientation": {"w": 1.0}}
        for kind, body in _BLOCK_RE.findall(m["body"]):
            vals[kind].update({k: float(v) for k, v in _FIELD_RE.findall(body)})
        p, q = vals["position"], vals["orientation"]
        result[m["name"]] = Pose(
            p.get("x", 0.0), p.get("y", 0.0), p.get("z", 0.0),
            q.get("x", 0.0), q.get("y", 0.0), q.get("z", 0.0), q.get("w", 0.0),
        )
    return result


def set_pose(world: str, name: str, x: float, y: float, z: float, yaw: float) -> None:
    """Teleport model `name` upright to (x, y, z) with ENU yaw (rad)."""
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    req = (
        f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
        f"orientation: {{x: 0, y: 0, z: {qz:.6f}, w: {qw:.6f}}}"
    )
    out = _run([
        "gz", "service", "-s", f"/world/{world}/set_pose",
        "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000", "--req", req,
    ])
    if "true" not in out:
        raise RuntimeError(f"set_pose {name} was refused: {out.strip()}")


def record_video(service: str, start: bool, path: str = "") -> bool:
    """Start/stop a CameraVideoRecorder (gz-sim) on `service`. Returns its reply."""
    if start:
        req = f'start: true, format: "mp4", save_filename: "{path}"'
    else:
        req = "stop: true"
    out = _run([
        "gz", "service", "-s", service,
        "--reqtype", "gz.msgs.VideoRecord", "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000", "--req", req,
    ])
    return "data: true" in out
