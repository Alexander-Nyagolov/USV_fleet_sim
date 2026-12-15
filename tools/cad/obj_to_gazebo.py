#!/usr/bin/env python3
"""CAD OBJ export (+ .mtl) -> Gazebo model assets, for hulls without a STEP file.

Like step_to_gazebo.py, but works from a Wavefront OBJ whose groups (`g`) are
the CAD bodies (Autodesk/Fusion exports). It

  * converts to metres and to the Gazebo model frame:
      origin = (centre of buoyancy x at design draft, hull centreline,
                design waterline), axes x forward, y left, z up
  * finds the design waterline for the given total mass from the hull's
    OUTER envelope (open cockpits are filled in, so a hollow or U-shaped hull
    solid is handled correctly)
  * writes, in <out_dir>:
      hull.glb             every body except the outboard, coloured from the .mtl
      outboard.glb         the outboard, in the outboard link frame (steer axis)
      hull_envelope.stl    closed hull envelope (input for make_collision_mesh.py)
      hull_report.json     waterline, flat-water buoyancy boxes, CG, link masses,
                           steer axis and propeller positions for model.sdf.in

Materials: Kd from the .mtl as base colour; "Glass" names are made
translucent, "Aluminum" names metallic. All faces are double-sided, so CAD
bodies with inconsistent winding never show holes (a culled cowling).

  ~/venv-meshtools/bin/python tools/cad/obj_to_gazebo.py "Hydra 460.obj" models/hydra_460/meshes \
      --mass 700 --hull-groups Hull,Top_2 \
      --outboard-groups Body1,Body9,Body10,Body11,Body12,Body13,Body14,Body15,Body16,Body17,Body18 \
      --steer-x -2.80 --prop-xz=-3.00,-0.76

CAD coordinates (--steer-x, --prop-xz) are in metres after --scale, in the OBJ's
own axes, which must already be x = bow, z = up.

Needs ~/venv-meshtools (see make_collision_mesh.py) plus rtree.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

GLASS_ALPHA = 0.35


def load_obj_groups(path: Path):
    """{group: (vertices, triangles, material, corner_normals)}; polygons fanned to
    triangles. corner_normals is (n_tri, 3, 3) from the OBJ's vn (CAD normals),
    or None when the file has none."""
    verts: list[list[str]] = []
    norms: list[list[str]] = []
    groups: dict[str, dict] = collections.OrderedDict()
    g, mat = "default", None
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            if line.startswith("v "):
                verts.append(line.split()[1:4])
            elif line.startswith("vn "):
                norms.append(line.split()[1:4])
            elif line.startswith("g "):
                g = line[2:].strip()
            elif line.startswith("usemtl"):
                mat = line.split(None, 1)[1].strip()
            elif line.startswith("f "):
                toks = [t.split("/") for t in line.split()[1:]]
                vi = [int(t[0]) for t in toks]
                ni = [int(t[2]) if len(t) > 2 and t[2] else 0 for t in toks]
                d = groups.setdefault(g, {"faces": [], "nfaces": [], "mat": mat})
                d["mat"] = mat  # OBJ material state carries over into later groups
                for k in range(1, len(vi) - 1):
                    d["faces"].append((vi[0], vi[k], vi[k + 1]))
                    d["nfaces"].append((ni[0], ni[k], ni[k + 1]))
    V = np.asarray(verts, dtype=float)
    N = np.vstack([np.zeros((1, 3)), np.asarray(norms, dtype=float).reshape(-1, 3)])  # index 0 = none
    out = collections.OrderedDict()
    for name, d in groups.items():
        F = np.asarray(d["faces"], dtype=np.int64) - 1
        NF = np.asarray(d["nfaces"], dtype=np.int64)
        used, inv = np.unique(F, return_inverse=True)
        corner = N[NF] if norms and (NF > 0).all() else None
        out[name] = (V[used], inv.reshape(F.shape), d["mat"], corner)
    return out


def visual_mesh(V: np.ndarray, F: np.ndarray, corner: np.ndarray | None) -> trimesh.Trimesh:
    """Render mesh that looks like the CAD: every triangle wound to agree with
    the CAD normals (so back-face culling never opens a hole, e.g. in an open
    cowling shell) and the CAD vertex normals kept, so curved faces are smooth
    and edges stay sharp. Vertices are split where normals differ."""
    tri = V[F]                                               # (n, 3, 3)
    geo = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    if corner is None:
        corner = np.repeat((geo / (np.linalg.norm(geo, axis=1, keepdims=True) + 1e-12))[:, None], 3, axis=1)
    flip = np.einsum("ij,ij->i", geo, corner.sum(axis=1)) < 0
    tri[flip] = tri[flip][:, ::-1]
    corner = corner.copy()
    corner[flip] = corner[flip][:, ::-1]
    corner /= np.linalg.norm(corner, axis=2, keepdims=True) + 1e-12
    rows = np.hstack([tri.reshape(-1, 3), corner.reshape(-1, 3)])
    uniq, inv = np.unique(np.round(rows, 6), axis=0, return_inverse=True)
    m = trimesh.Trimesh(uniq[:, :3], inv.reshape(-1, 3), vertex_normals=uniq[:, 3:], process=False)
    return m


def load_mtl(path: Path) -> dict[str, list[float]]:
    colours, cur = {}, None
    if not path.exists():
        return colours
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("newmtl"):
            cur = line.split(None, 1)[1].strip()
            colours[cur] = [0.7, 0.7, 0.7]
        elif line.startswith("Kd") and cur:
            colours[cur] = [float(v) for v in line.split()[1:4]]
    return colours


HDPE_MATERIALS: set[str] = set()   # filled from --hdpe-materials


def pbr(name: str | None, kd: list[float]) -> trimesh.visual.material.PBRMaterial:
    """glTF material from an .mtl Kd colour. Nothing is metallic: Gazebo scenes
    have no reflection probe, so metallic surfaces (even the CAD's bead-blasted
    aluminium outboard) render near-black. HDPE (rotomoulded polyethylene) is a
    waxy plastic: a little smoother than the default matte."""
    low = (name or "").lower()
    alpha = GLASS_ALPHA if "glass" in low else 1.0
    if name in HDPE_MATERIALS:
        rough = 0.5
    elif "glossy" in low or "glass" in low:
        rough = 0.35
    else:
        rough = 0.6
    return trimesh.visual.material.PBRMaterial(
        name=name or "default",
        baseColorFactor=[*kd, alpha],
        metallicFactor=0.0,
        roughnessFactor=rough,
        alphaMode="BLEND" if alpha < 1 else "OPAQUE",
        # Faces are wound to agree with the CAD normals (visual_mesh), so
        # back-face culling is safe; Gazebo ignores this flag anyway.
        doubleSided=False,
    )


def _concat(parts: list[trimesh.Trimesh]):
    """Concatenate keeping each part's own vertex normals."""
    V, F, N, off = [], [], [], 0
    for p in parts:
        V.append(p.vertices); N.append(p.vertex_normals); F.append(p.faces + off); off += len(p.vertices)
    return np.vstack(V), np.vstack(F), None, np.vstack(N)


def simplify(mesh: trimesh.Trimesh, max_faces: int) -> trimesh.Trimesh:
    if len(mesh.faces) <= max_faces:
        return mesh
    v, f = fast_simplification.simplify(mesh.vertices, mesh.faces, 1.0 - max_faces / len(mesh.faces))
    return trimesh.Trimesh(v, f, process=False)


def envelope_slices(body: trimesh.Trimesh, z0: float, z1: float, dz: float):
    """Horizontal slices of the body with interior holes (cockpits) filled."""
    out = []
    for z in np.arange(z0 + dz / 2, z1, dz):
        sec = body.section([0, 0, 1], [0, 0, z])
        if sec is None:
            out.append((z, None))
            continue
        p2, T = sec.to_2D()
        outline = unary_union([Polygon(p.exterior) for p in p2.polygons_full])
        # to_2D gives a planar frame; map the outline back to world x, y
        pts = lambda ring: [tuple((T @ np.array([x, y, 0.0, 1.0]))[:2]) for x, y in ring.coords]
        geoms = outline.geoms if hasattr(outline, "geoms") else [outline]
        out.append((z, unary_union([Polygon(pts(g.exterior)) for g in geoms])))
    return out


def envelope_mesh(body: trimesh.Trimesh, lo, hi, h: float) -> trimesh.Trimesh:
    """Watertight outer envelope of `body` (cockpits filled) on an h-metre grid."""
    import shapely
    from skimage.measure import marching_cubes

    xs = np.arange(lo[0] - h, hi[0] + 2 * h, h)
    ys = np.arange(lo[1] - h, hi[1] + 2 * h, h)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    layers = []
    for z, poly in envelope_slices(body, lo[2], hi[2], h):
        layers.append(np.zeros(X.shape, bool) if poly is None else shapely.contains_xy(poly, X, Y))
    occ = np.stack(layers, axis=2)
    occ = np.pad(occ, ((0, 0), (0, 0), (1, 1)))
    verts, faces, _, _ = marching_cubes(occ.astype(np.float32), 0.5, spacing=(h, h, h))
    verts += np.array([xs[0], ys[0], lo[2] + h / 2 - h])
    m = trimesh.Trimesh(verts, faces)
    m.merge_vertices()
    trimesh.repair.fix_normals(m)
    if not m.is_watertight:
        raise SystemExit("envelope mesh is not watertight")
    return m


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("obj")
    ap.add_argument("out_dir")
    ap.add_argument("--mtl", help="material file (default: the .mtl next to the .obj)")
    ap.add_argument("--scale", type=float, default=0.01, help="OBJ units -> m (default 0.01: cm)")
    ap.add_argument("--mass", type=float, required=True, help="total loaded mass, kg")
    ap.add_argument("--water-density", type=float, default=1000.0)
    ap.add_argument("--hull-groups", required=True, help="comma list: closed bodies forming the hull envelope")
    ap.add_argument("--outboard-groups", required=True, help="comma list: bodies that steer with the outboard")
    ap.add_argument("--steer-x", type=float, required=True, help="CAD x of the outboard swivel axis, m")
    ap.add_argument("--prop-xz", required=True, help="CAD x,z of the propeller hub, m")
    ap.add_argument("--outboard-kg", type=float, default=159.0)
    ap.add_argument("--prop-kg", type=float, default=5.0)
    ap.add_argument("--cg-height", type=float, default=0.30,
                    help="total CG height above the design waterline, m [EST]")
    ap.add_argument("--stations", type=int, default=8, help="flat-water buoyancy boxes")
    ap.add_argument("--hdpe-materials", default="#595E622,#828888",
                    help="comma-separated .mtl materials made of HDPE (hull, deck): waxy plastic finish")
    ap.add_argument("--max-part-faces", type=int, default=0,
                    help="decimate visual parts above this many triangles (0 = keep the CAD mesh as is)")
    args = ap.parse_args()
    HDPE_MATERIALS.update(m.strip() for m in args.hdpe_materials.split(",") if m.strip())

    obj = Path(args.obj)
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    groups = load_obj_groups(obj)
    colours = load_mtl(Path(args.mtl) if args.mtl else obj.with_suffix(".mtl"))
    hull_names = args.hull_groups.split(",")
    ob_names = args.outboard_groups.split(",")
    for n in hull_names + ob_names:
        if n not in groups:
            raise SystemExit(f"group {n!r} not in {obj.name}; groups: {', '.join(groups)}")

    def mesh(name: str) -> trimesh.Trimesh:
        V, F, _, _ = groups[name]
        m = trimesh.Trimesh(V * args.scale, F, process=False)
        m.merge_vertices()
        return m

    # ---- hull envelope + hydrostatics (CAD frame, metres) ----
    hull_parts = []
    for n in hull_names:
        bodies = mesh(n).split(only_watertight=False)
        hull_parts.append(max(bodies, key=lambda b: len(b.faces)))  # drop stray slivers
    body = trimesh.util.concatenate(hull_parts)
    (bx0, by0, bz0), (bx1, by1, bz1) = body.bounds
    dz = 0.005
    slices = envelope_slices(body, bz0, bz1, dz)
    target = args.mass / args.water_density
    vol, zw, wl_poly = 0.0, None, None
    for z, poly in slices:
        a = poly.area if poly is not None else 0.0
        if vol + a * dz >= target:
            zw = z - dz / 2 + (target - vol) / a
            wl_poly = poly
            break
        vol += a * dz
    if zw is None:
        raise SystemExit(f"hull envelope only displaces {vol:.3f} m^3 < {target:.3f} m^3 - check --hull-groups")
    under = [(z, p) for z, p in slices if z < zw and p is not None]
    vsum = sum(p.area * dz for _, p in under)
    lcb_x = sum(p.area * dz * p.centroid.x for _, p in under) / vsum
    yc = wl_poly.centroid.y
    kb = sum(p.area * dz * z for _, p in under) / vsum
    origin = np.array([lcb_x, yc, zw])

    # waterplane inertia about the centreline / LCB -> metacentric heights
    xs = np.linspace(*wl_poly.bounds[0::2], 400)
    dx = xs[1] - xs[0]
    it = il = 0.0
    for x in xs:
        strip = wl_poly.intersection(box(x - dx / 2, by0 - 1, x + dx / 2, by1 + 1))
        if strip.is_empty:
            continue
        ylo, yhi = strip.bounds[1] - yc, strip.bounds[3] - yc
        it += (yhi ** 3 - ylo ** 3) / 3 * dx
        il += (x - lcb_x) ** 2 * strip.area
    cg_z = args.cg_height
    gm_t = it / target + (kb - zw) - cg_z
    gm_l = il / target + (kb - zw) - cg_z

    # ---- flat-water buoyancy boxes (model frame) ----
    wx0, wx1 = wl_poly.bounds[0], wl_poly.bounds[2]
    edges = np.linspace(wx0, wx1, args.stations + 1)
    freeboard = bz1 - zw
    boxes = []
    for x0, x1 in zip(edges[:-1], edges[1:]):
        clip = box(x0, by0 - 1, x1, by1 + 1)
        v = sum(p.intersection(clip).area * dz for _, p in under)
        a = wl_poly.intersection(clip).area
        if a <= 0 or v <= 0:
            continue
        length, width, draft = x1 - x0, a / (x1 - x0), v / a
        boxes.append({
            "pose_m": [round((x0 + x1) / 2 - lcb_x, 4), 0.0, round((freeboard - draft) / 2, 4)],
            "size_m": [round(length, 4), round(width, 4), round(freeboard + draft, 4)],
            "submerged_volume_m3": round(v, 4),
            "waterplane_area_m2": round(a, 4),
        })

    # ---- link frames (model frame) ----
    ob_mesh = trimesh.util.concatenate([mesh(n) for n in ob_names])
    (ox0, oy0, oz0), (ox1, oy1, oz1) = ob_mesh.bounds
    ob_y = (oy0 + oy1) / 2
    steer = np.array([args.steer_x, ob_y, zw]) - origin
    px, pz = (float(v) for v in args.prop_xz.split(","))
    prop = np.array([px, ob_y, pz]) - origin
    # outboard CG: 65 % up its height (powerhead-heavy), mid-length [EST]
    ob_cg = np.array([(ox0 + ox1) / 2, ob_y, oz0 + 0.65 * (oz1 - oz0)]) - origin
    hull_kg = args.mass - args.outboard_kg - args.prop_kg
    cg_total = np.array([0.0, 0.0, cg_z])  # level trim: total CG over the LCB
    hull_com = (cg_total * args.mass - ob_cg * args.outboard_kg - prop * args.prop_kg) / hull_kg

    # ---- visual meshes ----
    def scene_for(names: list[str], shift: np.ndarray) -> tuple[trimesh.Scene, int]:
        by_mat: dict[str, list[trimesh.Trimesh]] = collections.defaultdict(list)
        for n in names:
            V, F, mat, corner = groups[n]
            if args.max_part_faces and len(F) > args.max_part_faces:
                m = simplify(trimesh.Trimesh(V * args.scale - origin - shift, F, process=False),
                             max(args.max_part_faces, len(F) // 4))
                m = visual_mesh(m.vertices, m.faces, None)
            else:
                m = visual_mesh(V * args.scale - origin - shift, F, corner)
            by_mat[mat or "default"].append(m)
        sc, nf = trimesh.Scene(), 0
        for mat, parts in by_mat.items():
            cv, cf, _, cn = _concat(parts)
            m = trimesh.Trimesh(cv, cf, vertex_normals=cn, process=False)
            m.visual = trimesh.visual.TextureVisuals(material=pbr(mat, colours.get(mat, [0.7, 0.7, 0.7])))
            sc.add_geometry(m, node_name=mat, geom_name=mat)
            nf += len(m.faces)
        return sc, nf

    rest = [n for n in groups if n not in ob_names]
    hull_scene, hull_faces = scene_for(rest, np.zeros(3))
    ob_scene, ob_faces = scene_for(ob_names, steer)
    hull_scene.export(out / "hull.glb", include_normals=True)
    ob_scene.export(out / "outboard.glb", include_normals=True)

    # Closed envelope for the gz-waves collision mesh: the filled slices
    # stacked into an occupancy grid and turned back into a surface
    # (marching cubes), so V-bottom, chines and flare are kept and the
    # cockpit is solid. Then narrowed/widened in y by the small factor that
    # makes its displacement match the slice hydrostatics exactly.
    env = envelope_mesh(body, (bx0, by0, bz0), (bx1, by1, bz1), h=0.02)
    env.apply_translation(-origin)
    below = lambda m: m.slice_plane([0, 0, 0], [0, 0, -1], cap=True).volume
    env_raw = below(env)
    env.apply_scale([1.0, target / env_raw, 1.0])
    env.export(out / "hull_envelope.stl")

    report = {
        "inputs": {"obj": obj.name, "scale": args.scale, "mass_kg": args.mass,
                   "water_density": args.water_density, "hull_groups": hull_names,
                   "outboard_groups": ob_names, "cg_height_above_wl_m": cg_z,
                   "outboard_kg": args.outboard_kg, "prop_kg": args.prop_kg},
        "hull_bbox_cad_m": [round(v, 4) for v in (bx0, by0, bz0, bx1, by1, bz1)],
        "model_origin_cad_m": [round(v, 4) for v in origin],
        "design_waterline_cad_z_m": round(zw, 4),
        "draft_m": round(zw - bz0, 4),
        "freeboard_m": round(freeboard, 4),
        "displacement_m3": round(target, 4),
        "waterline_length_m": round(wx1 - wx0, 4),
        "waterplane_area_m2": round(wl_poly.area, 4),
        "centre_of_buoyancy_model_m": [0.0, 0.0, round(kb - zw, 4)],
        "envelope_volume_below_wl_m3": {"before_beam_scaling": round(env_raw, 4), "after": round(below(env), 4),
                                         "beam_scale": round(target / env_raw, 4)},
        "buoyancy_boxes": boxes,
        "boxes_volume_at_wl_m3": round(sum(b["submerged_volume_m3"] for b in boxes), 4),
        "steer_axis_model_m": [round(v, 4) for v in steer],
        "propeller_model_m": [round(v, 4) for v in prop],
        "cg_total_model_m": [round(v, 4) for v in cg_total],
        "GM_transverse_m": round(gm_t, 3),
        "GM_longitudinal_m": round(gm_l, 3),
        "links": {
            "base_link": {"mass": round(hull_kg, 2), "com_m": [round(v, 4) for v in hull_com]},
            "outboard": {"mass": args.outboard_kg, "com_rel_link_m": [round(v, 4) for v in ob_cg - steer]},
            "propeller": {"mass": args.prop_kg},
        },
        "visual_faces": {"hull": hull_faces, "outboard": ob_faces},
    }
    (out / "hull_report.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    print(json.dumps({k: v for k, v in report.items() if k != "buoyancy_boxes"}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
