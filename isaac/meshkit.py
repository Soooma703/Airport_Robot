"""Small helpers to build merged, low-prim-count USD geometry with pxr only.

Every visual part is accumulated into one UsdGeom.Mesh per material so that a
detailed warehouse (cage-cart wire mesh, conveyor rollers, ...) stays cheap to
render on an 8 GB GPU.
"""

from __future__ import annotations

import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, PhysxSchema

# ----------------------------------------------------------------------------
# Materials
# ----------------------------------------------------------------------------
PALETTE = {
    "floor": (0.42, 0.43, 0.44, 0.85, 0.0),
    "floor_light": (0.60, 0.61, 0.62, 0.8, 0.0),
    "floor_paint_green": (0.35, 0.70, 0.40, 0.7, 0.0),
    "floor_line_yellow": (0.95, 0.78, 0.10, 0.6, 0.0),
    "floor_line_white": (0.90, 0.90, 0.88, 0.6, 0.0),
    "wall": (0.80, 0.80, 0.76, 0.9, 0.0),
    "wall_panel": (0.55, 0.62, 0.60, 0.7, 0.3),
    "steel": (0.55, 0.57, 0.60, 0.4, 0.8),
    "steel_dark": (0.20, 0.21, 0.23, 0.5, 0.6),
    "beam_yellow": (0.95, 0.70, 0.05, 0.5, 0.2),
    "cage_brown": (0.36, 0.20, 0.12, 0.5, 0.6),
    "cage_white": (0.92, 0.92, 0.90, 0.6, 0.0),
    "rubber": (0.05, 0.05, 0.05, 0.9, 0.0),
    "cardboard": (0.72, 0.55, 0.36, 0.9, 0.0),
    "cardboard_dark": (0.60, 0.44, 0.28, 0.9, 0.0),
    "label_white": (0.95, 0.95, 0.95, 0.8, 0.0),
    "uld_alu": (0.70, 0.72, 0.74, 0.35, 0.9),
    "uld_curtain": (0.62, 0.64, 0.66, 0.6, 0.2),
    "dolly_white": (0.88, 0.85, 0.75, 0.6, 0.3),
    "conveyor_frame": (0.75, 0.77, 0.80, 0.4, 0.7),
    "roller": (0.82, 0.83, 0.85, 0.25, 0.95),
    "belt": (0.10, 0.10, 0.11, 0.8, 0.0),
    "xray_body": (0.85, 0.86, 0.88, 0.5, 0.2),
    "xray_blue": (0.10, 0.30, 0.65, 0.5, 0.1),
    "curtain_lead": (0.15, 0.15, 0.15, 0.9, 0.0),
    "truck_white": (0.93, 0.93, 0.93, 0.4, 0.2),
    "truck_cab": (0.15, 0.35, 0.65, 0.3, 0.4),
    "glass": (0.15, 0.20, 0.25, 0.05, 0.1),
    "triorb_body": (0.035, 0.037, 0.045, 0.38, 0.3),
    "triorb_top": (0.80, 0.82, 0.86, 0.3, 0.3),
    "triorb_ball": (0.03, 0.06, 0.32, 0.18, 0.3),
    "triorb_led": (0.30, 0.85, 1.00, 0.2, 0.0),
    "lift_orange": (0.93, 0.50, 0.15, 0.5, 0.3),
    "shutter": (0.68, 0.72, 0.72, 0.5, 0.6),
    "safety_red": (0.85, 0.12, 0.10, 0.5, 0.1),
    "safety_yellow": (0.98, 0.85, 0.05, 0.5, 0.1),
    "lamp": (1.0, 1.0, 0.95, 0.2, 0.0),
    "pallet_wood": (0.65, 0.50, 0.32, 0.9, 0.0),
    "screen": (0.05, 0.08, 0.10, 0.1, 0.0),
}

_EMISSIVE = {"triorb_led": (0.3, 0.85, 1.0), "lamp": (1.0, 1.0, 0.95)}


def get_material(stage, name: str) -> UsdShade.Material:
    path = f"/World/Looks/{name}"
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        return UsdShade.Material(prim)
    r, g, b, rough, metal = PALETTE[name]
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(r, g, b))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    if name in _EMISSIVE:
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*_EMISSIVE[name]))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


# ----------------------------------------------------------------------------
# Geometry accumulation
# ----------------------------------------------------------------------------
def rotz(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_from_to_z(axis: np.ndarray) -> np.ndarray:
    """Rotation matrix that maps +Z onto `axis`."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    z = np.array([0, 0, 1.0])
    v = np.cross(z, a)
    c = float(np.dot(z, a))
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1, -1, -1.0])
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1.0 / (1.0 + c))


class MeshAccumulator:
    """Collects triangles per material, then writes one Mesh per material."""

    def __init__(self):
        self.parts: dict[str, list] = {}

    def _add(self, mat, pts, faces):
        lst = self.parts.setdefault(mat, [[], [], []])  # points, counts, indices
        base = sum(len(p) for p in lst[0])
        lst[0].append(np.asarray(pts, float))
        for f in faces:
            lst[1].append(len(f))
            lst[2].extend(int(i) + base for i in f)

    # -- primitives ------------------------------------------------------------
    def box(self, mat, center, size, yaw=0.0, R=None):
        sx, sy, sz = (0.5 * np.asarray(size, float)).tolist()
        p = np.array([[x, y, z] for z in (-sz, sz) for y in (-sy, sy) for x in (-sx, sx)])
        Rm = R if R is not None else rotz(yaw)
        p = p @ Rm.T + np.asarray(center, float)
        faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
        self._add(mat, p, faces)

    def box_minmax(self, mat, lo, hi):
        lo, hi = np.asarray(lo, float), np.asarray(hi, float)
        self.box(mat, (lo + hi) / 2, hi - lo)

    def bar(self, mat, p0, p1, thick):
        """Square bar between two points."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        d = p1 - p0
        L = float(np.linalg.norm(d))
        if L < 1e-6:
            return
        R = rot_from_to_z(d)
        self.box(mat, (p0 + p1) / 2, (thick, thick, L), R=R)

    def cylinder(self, mat, center, radius, length, axis=(0, 0, 1), seg=16, caps=True):
        R = rot_from_to_z(np.asarray(axis, float))
        ang = np.linspace(0, 2 * math.pi, seg, endpoint=False)
        ring = np.stack([radius * np.cos(ang), radius * np.sin(ang)], 1)
        bot = np.c_[ring, np.full(seg, -length / 2)]
        top = np.c_[ring, np.full(seg, length / 2)]
        pts = np.vstack([bot, top, [[0, 0, -length / 2], [0, 0, length / 2]]]) @ R.T + np.asarray(center, float)
        faces = [(i, (i + 1) % seg, seg + (i + 1) % seg, seg + i) for i in range(seg)]
        if caps:
            cb, ct = 2 * seg, 2 * seg + 1
            faces += [(cb, (i + 1) % seg, i) for i in range(seg)]
            faces += [(ct, seg + i, seg + (i + 1) % seg) for i in range(seg)]
        self._add(mat, pts, faces)

    def sphere(self, mat, center, radius, seg=16, rings=10):
        pts = []
        for j in range(rings + 1):
            th = math.pi * j / rings
            for i in range(seg):
                ph = 2 * math.pi * i / seg
                pts.append([radius * math.sin(th) * math.cos(ph), radius * math.sin(th) * math.sin(ph), radius * math.cos(th)])
        pts = np.asarray(pts) + np.asarray(center, float)
        faces = []
        for j in range(rings):
            for i in range(seg):
                a = j * seg + i
                b = j * seg + (i + 1) % seg
                faces.append((a, a + seg, b + seg, b))
        self._add(mat, pts, faces)

    def prism(self, mat, poly_xy, z0, z1, xform=None):
        """Extrude a convex/concave simple polygon (CCW) from z0 to z1."""
        poly = np.asarray(poly_xy, float)
        n = len(poly)
        bot = np.c_[poly, np.full(n, z0)]
        top = np.c_[poly, np.full(n, z1)]
        pts = np.vstack([bot, top])
        if xform is not None:
            pts = xform(pts)
        faces = [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
        faces += [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
        self._add(mat, pts, faces)

    def merge(self, other: "MeshAccumulator", R=np.eye(3), t=(0, 0, 0)):
        t = np.asarray(t, float)
        for mat, (pl, counts, idx) in other.parts.items():
            pts = np.vstack(pl) @ np.asarray(R).T + t
            # rebuild faces
            faces, k = [], 0
            for c in counts:
                faces.append(idx[k : k + c])
                k += c
            self._add(mat, pts, faces)

    # -- output ----------------------------------------------------------------
    def write(self, stage, parent_path: str, name_prefix: str = "m"):
        UsdGeom.Xform.Define(stage, parent_path) if not stage.GetPrimAtPath(parent_path) else None
        out = []
        for mat, (pl, counts, idx) in self.parts.items():
            pts = np.vstack(pl)
            mesh = UsdGeom.Mesh.Define(stage, f"{parent_path}/{name_prefix}_{mat}")
            mesh.CreatePointsAttr([Gf.Vec3f(*map(float, p)) for p in pts])
            mesh.CreateFaceVertexCountsAttr(counts)
            mesh.CreateFaceVertexIndicesAttr(idx)
            mesh.CreateSubdivisionSchemeAttr("none")
            mn, mx = pts.min(0), pts.max(0)
            mesh.CreateExtentAttr([Gf.Vec3f(*map(float, mn)), Gf.Vec3f(*map(float, mx))])
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(get_material(stage, mat))
            out.append(mesh)
        return out


# ----------------------------------------------------------------------------
# Physics helpers
# ----------------------------------------------------------------------------
def add_box_collider(stage, path, center, size, yaw=0.0, physics_material=None, visible=False):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    xf.AddRotateZOp().Set(math.degrees(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if not visible:
        UsdGeom.Imageable(cube).CreatePurposeAttr("guide")
    if physics_material is not None:
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(
            physics_material, UsdShade.Tokens.weakerThanDescendants, "physics"
        )
    return cube


def add_sphere_collider(stage, path, center, radius, physics_material=None):
    sph = UsdGeom.Sphere.Define(stage, path)
    sph.CreateRadiusAttr(float(radius))
    UsdGeom.Xformable(sph).AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    UsdPhysics.CollisionAPI.Apply(sph.GetPrim())
    UsdGeom.Imageable(sph).CreatePurposeAttr("guide")
    if physics_material is not None:
        UsdShade.MaterialBindingAPI.Apply(sph.GetPrim()).Bind(
            physics_material, UsdShade.Tokens.weakerThanDescendants, "physics"
        )
    return sph


def make_physics_material(stage, path, static_f, dynamic_f, restitution=0.0):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    return mat


def make_rigid_body(stage, path, pos, yaw, mass=None, kinematic=False):
    xf = UsdGeom.Xform.Define(stage, path)
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    xf.AddOrientOp().Set(Gf.Quatf(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)))
    prim = xf.GetPrim()
    rb = UsdPhysics.RigidBodyAPI.Apply(prim)
    rb.CreateKinematicEnabledAttr(bool(kinematic))
    PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    if mass is not None:
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass))
    return xf
