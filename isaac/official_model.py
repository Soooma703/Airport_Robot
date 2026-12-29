"""Official A-method model (design Ver.3, 2026-12-16) read from the SolidCraft URDF export.

assets/official_model/urdf holds the untouched export: one STL per part, assembled in pose A04
(lift raised 43 mm, cage raised 35 mm).  This module sorts the parts into moving groups and writes them
as USD meshes, so the shapes on screen are the CAD shapes:

  robot        hitch adapter (robot_box: placeholder TriOrb box, not drawn)   frame: TriOrb centre
  frame        everything fixed to the dolly frame          frame: dolly centre (LIFT_X behind the TriOrb)
  fork_* / wheel_*   four swivel casters                    frame: kingpin / wheel centre
  rise, slide, slide_up, mid, link_*   lift mechanism       frame: dolly centre (pose A04)
  cage         reference cage cart                          frame: cage centre, wheels on the floor
All values in metres.
"""
import math
import os
import re
import struct
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
URDF_DIR = os.path.join(HERE, "..", "assets", "official_model", "urdf")
CACHE = os.path.join(HERE, "..", "assets", "official_model", "groups_v2.npz")

# --- dimensions of the design (build_model.py / parameter table) ----------------------------------------
TRIORB_SIDE = 0.494
TRIORB_Z = (0.048, 0.145)
PIN_X = -0.315                 # hitch pin, behind the TriOrb centre
LIFT_X = -0.875                # dolly centre behind the TriOrb centre (train straight)
LT = PIN_X - LIFT_X            # 0.560: hitch pin -> dolly centre
YAW_LIMIT = math.radians(25.0)  # range reviewed for interference in the CAD (not a mechanical stop)
FRAME_L, FRAME_W = 0.850, 0.548
CASTER_X, CASTER_Y, CASTER_R, CASTER_W, CASTER_TRAIL = 0.350, 0.255, 0.042, 0.030, 0.012
RAIL_TOP_LOW, RECEIVER_Z = 0.142, 0.150
STROKE = 0.043                 # tow height; the rail meets the cage after 8 mm
LIFT_SPEED = 0.010
CAGE_L, CAGE_W, CAGE_H = 1.040, 0.760, 0.886
CAGE_AXLE_X, CAGE_AXLE_Y, CAGE_WHEEL_R, CAGE_WHEEL_W = 0.455, 0.330, 0.062, 0.032
# scissor
LINK_LEN, LOWER_PIVOT, FOLDED_TOP = 0.520, 0.062, 0.120
CAD_RISE, CAD_CAGE = 0.043, 0.035     # pose of the exported STL files


def slider_dx(rise):
    """x of the sliding pins from the dolly centre"""
    h = FOLDED_TOP + rise - LOWER_PIVOT
    return 0.260 - math.sqrt(LINK_LEN ** 2 - h ** 2)


def link_angle(rise):
    return math.asin((FOLDED_TOP + rise - LOWER_PIVOT) / LINK_LEN)


def _read_stl(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    return np.frombuffer(d[84:], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n)["v"].reshape(-1, 3).astype(float)


def _weld(tri, grid):
    """Merge vertices on a grid (keeps the shape, drops the very fine tessellation of round parts)."""
    key = np.round(tri / grid).astype(np.int64)
    uniq, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    f = inv.reshape(-1, 3)
    ok = (f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])
    f = f[ok]
    _, keep = np.unique(np.sort(f, axis=1), axis=0, return_index=True)
    return tri[first], f[np.sort(keep)]


def _group(link):
    n = link
    if n.startswith("Cage_"):
        return "cage"
    if n.startswith("TriOrb_"):
        return "robot_box"             # placeholder box of the design; triorb_body.py draws the TriOrb instead
    if n.startswith(("UNAPPROVED", "Hitch_")):
        return "robot"
    m = re.match(r"(Lift_wheel_axle|Lift_wheel|Lift_caster_fork|Lift_swivel_head|Lift_swivel_kingpin|Parking_brake_envelope)_([LR][FR])", n)
    if m:
        return ("wheel_" if m.group(1) == "Lift_wheel" else "fork_") + m.group(2)
    m = re.match(r"(?:Link|Bushing)_([LR])[-_]([AB])", n)
    if m:
        return f"link_{m.group(2)}"
    if n.startswith("Center_pin") or "scissor_angle_encoder" in n:
        return "mid"
    if re.match(r"Pin_[LR][-_]upper[-_]slider", n):
        return "slide_up"
    if re.match(r"Pin_[LR][-_]lower[-_]slider|HIWIN_20x5_(flange|nut)|Nut_", n):
        return "slide"
    if re.match(r"Pin_[LR][-_]upper[-_]fixed|(Pivot_bracket|Slide_guide|Guide_stop)_[LR][-_]upper|Support_rail|Raised_deck|Mayr_|Moving_|Lock_base", n):
        return "rise"
    if re.match(r"Capture_jaw|Lock_pivot_post", n):
        return "jaw"
    return "frame"


def load_groups():
    """{group: [(rgb, points, faces), ...]} in the group's own frame."""
    if not os.path.exists(CACHE):
        root = ET.parse(os.path.join(URDF_DIR, "TriOrb_CageHidden.urdf")).getroot()
        parts = {}
        for l in root.findall("link"):
            v = l.find("visual")
            if v is None:
                continue
            name = l.get("name")
            tri = _read_stl(os.path.join(URDF_DIR, v.find("geometry/mesh").get("filename")))
            g = _group(name)
            # every STL is stored in the un-steered assembly frame (origin = TriOrb centre)
            if g == "cage":
                tri = tri - np.array([LIFT_X, 0, CAD_CAGE])
            elif g.startswith(("wheel_", "fork_")):
                c = g[-2:]
                x = LIFT_X + (CASTER_X if c[1] == "F" else -CASTER_X)
                y = CASTER_Y if c[0] == "L" else -CASTER_Y
                tri = tri - (np.array([x, y, CASTER_R]) if g.startswith("wheel") else np.array([x + CASTER_TRAIL, y, 0]))
            elif not g.startswith("robot"):
                tri = tri - np.array([LIFT_X, 0, 0])
            grid = 1e-6 if len(tri) < 3 * 1500 else (3e-3 if g == "cage" else 1.5e-3)
            p, f = _weld(tri, grid)
            rgb = tuple(round(float(c), 3) for c in v.find("material/color").get("rgba").split()[:3])
            parts.setdefault((g, rgb), []).append((p, f))
        out = {}
        for i, ((g, rgb), lst) in enumerate(parts.items()):
            base, P, F = 0, [], []
            for p, f in lst:
                P.append(p)
                F.append(f + base)
                base += len(p)
            out[f"{i}|{g}|{rgb[0]},{rgb[1]},{rgb[2]}|p"] = np.vstack(P).astype(np.float32)
            out[f"{i}|{g}|{rgb[0]},{rgb[1]},{rgb[2]}|f"] = np.vstack(F).astype(np.int32)
        np.savez_compressed(CACHE, **out)
    z = np.load(CACHE)
    res = {}
    for k in z.files:
        if k.endswith("|p"):
            _, g, rgb, _ = k.split("|")
            res.setdefault(g, []).append((tuple(float(c) for c in rgb.split(",")), z[k], z[k[:-1] + "f"]))
    return res


def write_group(stage, parent, group, groups):
    """One mesh per colour under `parent` (an Xform that is created if missing)."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

    if not stage.GetPrimAtPath(parent):
        UsdGeom.Xform.Define(stage, parent)
    for i, (rgb, p, f) in enumerate(groups[group]):
        # flat shading: every face gets its own vertices
        mesh = UsdGeom.Mesh.Define(stage, f"{parent}/cad_{i}")
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(p, np.float32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(f.reshape(-1), np.int32)))
        a, b, c = p[f[:, 0]], p[f[:, 1]], p[f[:, 2]]
        n = np.cross(b - a, c - a)
        n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(n, np.float32)))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.uniform)
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDoubleSidedAttr(True)
        mn, mx = p.min(0), p.max(0)
        mesh.CreateExtentAttr([Gf.Vec3f(*map(float, mn)), Gf.Vec3f(*map(float, mx))])
        key = "cad_%02x%02x%02x" % tuple(int(round(v * 255)) for v in rgb)
        path = f"/World/Looks/{key}"
        if not stage.GetPrimAtPath(path):
            mat = UsdShade.Material.Define(stage, path)
            sh = UsdShade.Shader.Define(stage, path + "/Shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[v ** 1.6 for v in rgb]))
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.5)
            sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.1)
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(path)))


if __name__ == "__main__":
    G = load_groups()
    for g, l in sorted(G.items()):
        lo, hi = np.min([p.min(0) for _, p, _ in l], 0), np.max([p.max(0) for _, p, _ in l], 0)
        print(f"{g:10s} colours={len(l)} faces={sum(len(f) for *_, f in l):7d} lo={np.round(lo*1000)} hi={np.round(hi*1000)}")
