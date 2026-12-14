# -----------------------------------------------------------------------------
# FreeCAD (headless) script: STEP hull assembly -> Gazebo model assets.
#
#   * finds the design waterline for a given total mass (hydrostatics on the
#     hull's OUTER shell, so a hollow hull is handled correctly)
#   * builds graded-buoyancy collision boxes per station that match the
#     displaced volume AND waterplane area of the real hull at that waterline
#   * exports visual meshes (binary STL, metres) in the Gazebo model frame:
#       origin = (LCB at design draft, centreline, design waterline)
#       axes   = x forward, y left, z up
#   * writes hull_report.json with every number the model.sdf.in needs
#
# Run (Windows, FreeCAD 0.19+), parameters via environment variables:
#   $env:STEP_IN  = "C:\path\hull.step"
#   $env:OUT_DIR  = "C:\...\models\<template>\meshes"
#   $env:MASS_KG  = "1000"          # total loaded mass incl. outboard
#   & "C:\Program Files\FreeCAD 0.19\bin\FreeCADCmd.exe" tools\cad\step_to_gazebo.py
#
# Optional env vars:
#   HULL_LABEL        FreeCAD label of the hull solid           (default SOLID)
#   PROPULSION_PARENT label of the outboard assembly            (default F70A_ETL1_3D_STEP-B)
#   CAD_BOW_SIGN      -1 if the bow points to CAD -X, +1 if +X  (default -1)
#   WATER_DENSITY     kg/m^3, must match the world              (default 1000)
#   STATIONS          number of buoyancy boxes                  (default 8)
#   STEER_AXIS_AFT_MM swivel axis distance aft of the outboard's forward face (default 150)
#   CG_CAD_MM         measured total CG "x,y,z" in CAD mm; enables the inertial split below
#   OUTBOARD_KG       outboard link mass excl. propeller           (default 159)
#   PROP_KG           propeller link mass                          (default 5)
#   OUTBOARD_CG_FRAC  outboard CG height as fraction of its bbox height (default 0.65)
# -----------------------------------------------------------------------------
import json
import math
import os
import traceback

import FreeCAD as App
import Import
import MeshPart
import Part

E = os.environ.get
STEP_IN = E("STEP_IN")
OUT_DIR = E("OUT_DIR")
MASS = float(E("MASS_KG", "1000"))
RHO = float(E("WATER_DENSITY", "1000"))
HULL_LABEL = E("HULL_LABEL", "SOLID")
PROP_PARENT = E("PROPULSION_PARENT", "F70A_ETL1_3D_STEP-B")
BOW_SIGN = float(E("CAD_BOW_SIGN", "-1"))
N_ST = int(E("STATIONS", "8"))
STEER_AFT = float(E("STEER_AXIS_AFT_MM", "150"))
CG_CAD = [float(v) for v in E("CG_CAD_MM").split(",")] if E("CG_CAD_MM") else None
OB_KG = float(E("OUTBOARD_KG", "159"))
PROP_KG = float(E("PROP_KG", "5"))
OB_CG_FRAC = float(E("OUTBOARD_CG_FRAC", "0.65"))
BIG = 50000.0


def global_shape(o):
    s = o.Shape.copy()
    try:
        s.Placement = o.getGlobalPlacement()
    except Exception:
        pass
    return s


def below(z, zmin):
    return Part.makeBox(BIG, BIG, z - zmin + 100, App.Vector(-BIG / 2, -BIG / 2, zmin - 100))


def solids_props(shape):
    sols = shape.Solids
    v = sum(s.Volume for s in sols)
    if v <= 0:
        return 0.0, None
    c = App.Vector(0, 0, 0)
    for s in sols:
        c += s.CenterOfMass * s.Volume
    return v, c * (1.0 / v)


def tight_bbox(shape, defl=5.0):
    pts = shape.tessellate(defl)[0]
    return ([min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)],
            [max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)])


def to_model(shape, origin):
    """CAD mm -> model frame metres (x fwd, y left, z up)."""
    s = shape.copy()
    s.translate(-origin)
    if BOW_SIGN < 0:  # bow at -X: rotate 180 deg about Z
        s.rotate(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 180)
    s.scale(0.001)
    return s


def pt_to_model(p, origin):
    d = p - origin
    if BOW_SIGN < 0:
        d = App.Vector(-d.x, -d.y, d.z)
    return [round(d.x / 1000, 4), round(d.y / 1000, 4), round(d.z / 1000, 4)]


def write_stl(shape, path, lin=0.003, ang=0.35):
    m = MeshPart.meshFromShape(Shape=shape, LinearDeflection=lin, AngularDeflection=ang)
    m.write(path)
    return m.CountFacets


def main():
    report = {"inputs": {"step": STEP_IN, "mass_kg": MASS, "water_density": RHO, "stations": N_ST}}
    doc = App.newDocument("cad")
    Import.insert(STEP_IN, doc.Name)
    objs = [o for o in doc.Objects if hasattr(o, "Shape") and not o.Shape.isNull() and o.TypeId != "App::Part"]

    hull_obj = [o for o in objs if o.Label == HULL_LABEL][0]
    hull = global_shape(hull_obj)
    outer = Part.Solid(hull.Solids[0].OuterShell)
    if outer.Volume < 0:
        outer.complement()
    prop_objs = [o for o in objs if any(p.Label == PROP_PARENT for p in o.InList)]
    other_objs = [o for o in objs if o is not hull_obj and o not in prop_objs]

    (x0, y0, z0), (x1, y1, z1) = tight_bbox(outer)
    report["hull_bbox_cad_mm"] = [x0, y0, z0, x1, y1, z1]

    # --- design waterline by bisection on displaced volume
    target = MASS / RHO * 1e9  # mm^3
    lo, hi = z0, z1
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        v, _c = solids_props(outer.common(below(mid, z0)))
        lo, hi = (mid, hi) if v < target else (lo, mid)
    wl = 0.5 * (lo + hi)
    sub = outer.common(below(wl, z0))
    vol, cob = solids_props(sub)
    report["design_waterline_cad_z_mm"] = wl
    report["draft_m"] = (wl - z0) / 1000
    report["displacement_m3"] = vol / 1e9
    origin = App.Vector(cob.x, 0.0, wl)
    report["model_origin_cad_mm"] = [origin.x, origin.y, origin.z]
    report["centre_of_buoyancy_model_m"] = pt_to_model(cob, origin)

    # --- sheer (top of buoyancy boxes): first z above WL where beam narrows >10 %
    def half_beam(z):
        sec = outer.section(Part.makePlane(BIG, BIG, App.Vector(-BIG / 2, -BIG / 2, z)))
        return max((max(abs(e.BoundBox.YMin), abs(e.BoundBox.YMax)) for e in sec.Edges), default=0.0)

    max_hb, sheer = 0.0, z1
    z = wl
    while z < z1:
        hb = half_beam(z)
        if hb > max_hb:
            max_hb = hb
        elif hb < 0.9 * max_hb:
            sheer = z
            break
        z += 25.0
    report["sheer_cad_z_mm"] = sheer
    report["freeboard_m"] = (sheer - wl) / 1000

    # --- waterplane extent and buoyancy stations
    wp = outer.section(Part.makePlane(BIG, BIG, App.Vector(-BIG / 2, -BIG / 2, wl)))
    wx0 = min(e.BoundBox.XMin for e in wp.Edges)
    wx1 = max(e.BoundBox.XMax for e in wp.Edges)
    report["waterline_length_m"] = (wx1 - wx0) / 1000
    boxes = []
    step = (wx1 - wx0) / N_ST
    for i in range(N_ST):
        a, b = wx0 + i * step, wx0 + (i + 1) * step
        # OCC booleans occasionally return empty on B-spline hulls: retry with
        # another boolean and tiny (sub-mm) perturbations of the slab bounds
        v, piece, top_z = 0.0, None, wl
        for eps in (0.0, 0.37, -0.41, 1.13):
            top_z = wl + eps
            slab = Part.makeBox(b - a + eps, BIG, top_z - z0 + 100, App.Vector(a - eps, -BIG / 2, z0 - 100))
            for op in (lambda: outer.common(slab), lambda: outer.cut(outer.cut(slab))):
                try:
                    piece = op()
                    v, c = solids_props(piece)
                except Exception:
                    v = 0.0
                if v > 0:
                    break
            if v > 0:
                break
        if v <= 0:
            print("WARNING: station %d (x %.0f..%.0f mm) has no submerged volume - skipped" % (i, a, b))
            report.setdefault("warnings", []).append("station %d skipped" % i)
            continue
        # waterplane area of this slice = its top cap face(s) at z = wl
        awp = sum(f.Area for f in piece.Faces if abs(f.BoundBox.ZMin - top_z) < 0.5 and abs(f.BoundBox.ZMax - top_z) < 0.5)
        L = b - a
        if awp <= 0:  # fallback: waterplane = horizontal slice of the slab just below wl
            thin = outer.common(Part.makeBox(L, BIG, 1.0, App.Vector(a, -BIG / 2, wl - 1.0)))
            awp = thin.Volume / 1.0
        width = max(awp / L, 1.0)
        depth = v / (L * width)
        top = sheer
        centre = App.Vector(0.5 * (a + b), 0.0, 0.5 * ((wl - depth) + top))
        boxes.append({
            "pose_m": pt_to_model(centre, origin),
            "size_m": [round(L / 1000, 4), round(width / 1000, 4), round((top - (wl - depth)) / 1000, 4)],
            "submerged_volume_m3": round(v / 1e9, 4),
            "waterplane_area_m2": round(awp / 1e6, 4),
        })
    report["buoyancy_boxes"] = boxes
    report["boxes_volume_at_wl_m3"] = round(sum(b["submerged_volume_m3"] for b in boxes), 4)

    # --- propulsion geometry
    if prop_objs:
        prop_shape = Part.makeCompound([global_shape(o) for o in prop_objs])
        (px0, py0, pz0), (px1, py1, pz1) = tight_bbox(prop_shape, 5.0)
        # forward face of the outboard = the side closest to the hull's centre
        fwd_face = px0 if BOW_SIGN < 0 else px1
        steer_x = fwd_face - BOW_SIGN * STEER_AFT
        steer_axis = App.Vector(steer_x, 0.5 * (py0 + py1), wl)
        # propeller: lowest 25 % of the leg, aft-most region
        pts = prop_shape.tessellate(5.0)[0]
        zcut = pz0 + 0.12 * (pz1 - pz0)
        low = [p for p in pts if p.z < zcut]
        aft = max(p.x for p in low) if BOW_SIGN < 0 else min(p.x for p in low)
        prop_pos = App.Vector(aft + BOW_SIGN * 60.0, 0.5 * (py0 + py1), pz0 + 0.07 * (pz1 - pz0))
        report["outboard_bbox_cad_mm"] = [px0, py0, pz0, px1, py1, pz1]
        report["steer_axis_model_m"] = pt_to_model(steer_axis, origin)
        report["propeller_model_m"] = pt_to_model(prop_pos, origin)
        report["outboard_centre_model_m"] = pt_to_model(
            App.Vector(0.5 * (px0 + px1), 0.5 * (py0 + py1), pz0 + OB_CG_FRAC * (pz1 - pz0)), origin)

        # --- split the measured total CG into hull / outboard / propeller links
        if CG_CAD:
            cg = pt_to_model(App.Vector(*CG_CAD), origin)
            ob, pp, sa = report["outboard_centre_model_m"], report["propeller_model_m"], report["steer_axis_model_m"]
            hull_kg = MASS - OB_KG - PROP_KG
            hull_cg = [(MASS * cg[k] - OB_KG * ob[k] - PROP_KG * pp[k]) / hull_kg for k in range(3)]
            report["cg_total_model_m"] = cg
            # small-angle trim: m*g*LCG = rho*g*V*GM_L, GM_L ~ BM_L = I_L / V (waterplane from boxes)
            A = sum(b["size_m"][0] * b["size_m"][1] for b in boxes)
            xf = sum(b["size_m"][0] * b["size_m"][1] * b["pose_m"][0] for b in boxes) / A
            I_L = sum(b["size_m"][1] * b["size_m"][0] ** 3 / 12 + b["size_m"][0] * b["size_m"][1] * (b["pose_m"][0] - xf) ** 2 for b in boxes)
            I_T = sum(b["size_m"][0] * b["size_m"][1] ** 3 / 12 for b in boxes)
            V = MASS / RHO
            kb_minus_kg = report["centre_of_buoyancy_model_m"][2] - cg[2]  # both measured from the waterline
            report["GM_transverse_m"] = round(I_T / V + kb_minus_kg, 3)
            report["GM_longitudinal_m"] = round(I_L / V + kb_minus_kg, 3)
            # CG aft of the CoB (x < 0) sinks the stern -> bow up (+)
            report["static_trim_deg_approx"] = round(math.degrees(-cg[0] / report["GM_longitudinal_m"]), 2)
            report["links"] = {
                "base_link": {"mass": round(hull_kg, 2), "com_m": [round(v, 4) for v in hull_cg]},
                "outboard": {"mass": OB_KG, "com_rel_link_m": [round(ob[k] - sa[k], 4) for k in range(3)]},
                "propeller": {"mass": PROP_KG},
            }

    # --- meshes (model frame, metres)
    if OUT_DIR:
        os.makedirs(OUT_DIR, exist_ok=True)
        hull_vis = Part.makeCompound([outer] + [global_shape(o) for o in other_objs])
        report["mesh_hull_facets"] = write_stl(to_model(hull_vis, origin), os.path.join(OUT_DIR, "hull.stl"))
        if prop_objs:
            # outboard mesh expressed in the steering-joint frame so it can yaw about its own origin
            ob = to_model(prop_shape, origin)
            sa = report["steer_axis_model_m"]
            ob.translate(App.Vector(-sa[0], -sa[1], -sa[2]))
            report["mesh_outboard_facets"] = write_stl(ob, os.path.join(OUT_DIR, "outboard.stl"))
        with open(os.path.join(OUT_DIR, "hull_report.json"), "w") as f:
            json.dump(report, f, indent=1)
    print(json.dumps(report, indent=1))


try:
    main()
except Exception:
    traceback.print_exc()
    raise
