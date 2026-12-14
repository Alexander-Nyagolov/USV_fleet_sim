#!/usr/bin/env python3
"""Build the low-poly, watertight hull mesh used by gz-waves hydrodynamics.

gz-waves computes buoyancy and pressure drag per triangle of the hull's
<collision> mesh every step, so the mesh must be CLOSED and small (a few
hundred triangles). This takes the hull exported by step_to_gazebo.py
(model frame, metres), keeps its largest closed body (the hull solid, not the
console/windscreen), decimates it, and reports how well the displaced volume
and centre of buoyancy survive.

  ~/venv-meshtools/bin/python tools/cad/make_collision_mesh.py \
      models/sea_storm/meshes/hull.stl models/sea_storm/meshes/hull_collision.stl

Needs: python3 -m venv ~/venv-meshtools && ~/venv-meshtools/bin/pip install \
       trimesh fast-simplification shapely manifold3d scipy networkx
"""
from __future__ import annotations

import argparse

import fast_simplification
import trimesh


def below_waterline(mesh: trimesh.Trimesh, z: float = 0.0) -> trimesh.Trimesh:
    return mesh.slice_plane([0, 0, z], [0, 0, -1], cap=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--faces", type=int, default=350, help="target triangle count (350 runs 3 boats at real time)")
    ap.add_argument("--no-match-volume", action="store_true",
                    help="do not rescale the decimated mesh to the source displacement")
    args = ap.parse_args()

    src = trimesh.load(args.src, force="mesh")
    bodies = [b for b in src.split(only_watertight=False) if b.is_watertight]
    if not bodies:
        raise SystemExit("no closed body in the source mesh - close the hull in CAD first")
    hull = max(bodies, key=lambda b: abs(b.volume))

    reduction = max(0.0, 1.0 - args.faces / len(hull.faces))
    v, f = fast_simplification.simplify(hull.vertices, hull.faces, target_reduction=reduction)
    low = trimesh.Trimesh(v, f)
    low.merge_vertices()
    trimesh.repair.fix_normals(low)
    if not low.is_watertight:
        raise SystemExit("decimated mesh is not watertight - try a larger --faces")

    full_wl, low_wl = below_waterline(hull), below_waterline(low)
    if not args.no_match_volume:
        # Uniform scale about the model origin (on the design waterline):
        # restores the displacement exactly; draft and BM change by ~1 %.
        k = (full_wl.volume / low_wl.volume) ** (1.0 / 3.0)
        low.apply_scale(k)
        low_wl = below_waterline(low)
        print(f"scaled by {k:.4f} to match the source displacement")
    print(f"source hull body : {len(hull.faces):5d} tris, displacement {full_wl.volume:.4f} m3, CoB {full_wl.center_mass.round(3)}")
    print(f"collision mesh   : {len(low.faces):5d} tris, displacement {low_wl.volume:.4f} m3, CoB {low_wl.center_mass.round(3)}")
    print(f"volume error     : {100 * (low_wl.volume / full_wl.volume - 1):+.2f} %")
    low.export(args.dst)
    print(f"wrote {args.dst}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
