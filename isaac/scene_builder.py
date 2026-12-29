"""Builds the warehouse stage (static environment + cage carts + TriOrb + lift dolly)."""

from __future__ import annotations

import math
import random

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics

import layout as L
import models as M
import towed_dolly as D
from meshkit import (
    MeshAccumulator,
    add_box_collider,
    add_sphere_collider,
    make_physics_material,
    make_rigid_body,
    rotz,
)


def _xform(stage, path, pos=(0, 0, 0), yaw=0.0):
    xf = UsdGeom.Xform.Define(stage, path)
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    xf.AddRotateZOp().Set(math.degrees(yaw))
    return xf


def _place(stage, path, acc: MeshAccumulator, pos=(0, 0, 0), yaw=0.0):
    _xform(stage, path, pos, yaw)
    acc.write(stage, path)


# ----------------------------------------------------------------------------
# Building shell
# ----------------------------------------------------------------------------
OUTLINE = None  # set in build_building


def _wall_with_openings(acc, colliders, a, b, h, t, openings, mat="wall"):
    """Wall from a to b (2D), openings = list of (s0, s1, open_h) along the wall."""
    a, b = np.array(a, float), np.array(b, float)
    d = b - a
    Lw = float(np.linalg.norm(d))
    if Lw < 1e-3:
        return
    u = d / Lw
    yaw = math.atan2(u[1], u[0])
    nrm = np.array([-u[1], u[0]])
    segs = []
    cur = 0.0
    for (s0, s1, oh) in sorted(openings):
        if s0 > cur:
            segs.append((cur, s0, 0.0, h))
        segs.append((s0, s1, oh, h))          # lintel above the opening
        cur = s1
    if cur < Lw:
        segs.append((cur, Lw, 0.0, h))
    for (s0, s1, z0, z1) in segs:
        if z1 - z0 < 1e-3 or s1 - s0 < 1e-3:
            continue
        c = a + u * (s0 + s1) / 2 - nrm * (t / 2)
        acc.box(mat, (c[0], c[1], (z0 + z1) / 2), (s1 - s0, t, z1 - z0), yaw=yaw)
        # lower wainscot band in a darker panel colour
        if z0 == 0.0:
            acc.box("wall_panel", (c[0] + nrm[0] * 0.005, c[1] + nrm[1] * 0.005, 1.0), (s1 - s0, t + 0.01, 2.0), yaw=yaw)
            colliders.append(((c[0], c[1], (z0 + z1) / 2), (s1 - s0, t, z1 - z0), yaw))


def build_building(stage, show_roof: bool = False):
    acc = MeshAccumulator()
    colliders = []
    H, T = L.WALL_H, L.WALL_T
    A, B, CD = L.BLOCK_A, L.BLOCK_B, L.BLOCK_CD

    # floor slabs
    for (x0, y0, x1, y1) in (A, B, CD):
        acc.box_minmax("floor", (x0, y0, -0.10), (x1, y1, 0.0))
    for z in (L.ZONE_INSPECTION, L.ZONE_ULD_ROOM, L.ZONE_STORAGE, L.ZONE_XRAY):
        acc.box_minmax("floor_light", (z[0], z[1], 0.0), (z[2], z[3], 0.002))
    for z in L.ENTRANCES:
        acc.box_minmax("floor_paint_green", (z[0], z[1], 0.0), (z[2], z[3], 0.003))
    # apron outside (concrete)
    acc.box_minmax("floor_light", (-6, -8, -0.12), (52, 66, -0.10))

    # outer walls (union outline, CCW) with openings
    ax0, ay0, ax1, ay1 = A
    bx0, by0, bx1, by1 = B
    cx0, cy0, cx1, cy1 = CD
    tr = L.TRUCKS
    walls = [
        ((ax0, ay0), (ax1, ay0), [(tr[0][0] - 0.4 - ax0, tr[0][2] + 0.4 - ax0, 4.2), (tr[1][0] - 0.4 - ax0, tr[1][2] + 0.4 - ax0, 4.2)]),
        ((ax1, ay0), (ax1, by0), []),
        ((bx0, by0), (cx0, by0), [(L.ENTRANCES[2][0] - bx0, L.ENTRANCES[2][2] - bx0, 3.5), (L.ENTRANCES[3][0] - bx0, L.ENTRANCES[3][2] - bx0, 3.5)]),
        ((cx0, by0), (cx0, cy0), [(by0 - L.ENTRANCES[5][3], by0 - L.ENTRANCES[5][1], 4.0)]),
        ((cx0, cy0), (cx1, cy0), []),
        ((cx1, cy0), (cx1, by1), [(L.ENTRANCES[4][1] + 0.3, L.ENTRANCES[4][3] - 0.3, 5.0)]),
        ((bx1, by1), (bx0, by1), []),
        ((ax1, by1), (ax1, ay1), []),
        ((ax1, ay1), (ax0, ay1), []),
        ((ax0, ay1), (ax0, ay0), []),
    ]
    for a, b, ops in walls:
        _wall_with_openings(acc, colliders, a, b, H, T, ops)
    # interior wall A|B with a door (green entrance on the plan)
    e = L.ENTRANCES[1]
    _wall_with_openings(acc, colliders, (ax1 + T / 2, by0), (ax1 + T / 2, by1), H, T * 0.6, [(e[1] - by0, e[3] - by0, 4.5)])
    # B | south hall: wall stubs with a wide opening
    _wall_with_openings(acc, colliders, (cx0, by0 + T / 2), (cx1, by0 + T / 2), H, T * 0.6, [(1.2, cx1 - cx0 - 1.2, 6.0)])
    # partition between inspection zone and ULD room (2.5 m)
    z = L.ZONE_ULD_ROOM
    _wall_with_openings(acc, colliders, (z[0], z[3]), (z[0], z[1]), 2.5, 0.12, [], mat="wall_panel")

    # floor markings: aisle lines along the storage zone + drive lane to the belt
    def line(p0, p1, mat="floor_line_yellow", w=0.10):
        p0, p1 = np.array(p0), np.array(p1)
        d = p1 - p0
        acc.box(mat, ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0.004), (float(np.linalg.norm(d)), w, 0.004), yaw=math.atan2(d[1], d[0]))

    zs = L.ZONE_STORAGE
    line((zs[0], zs[1]), (zs[2], zs[1]))
    line((zs[0], zs[3]), (zs[2], zs[3]))
    for xl in (3.0, 7.0):
        line((xl, ay0 + 1.0), (xl, 47.0 + L.INSPECTION_DY))
    line((3.0, 47.0 + L.INSPECTION_DY), (7.0, 47.0 + L.INSPECTION_DY))
    # parking boxes (white) for the pickup cart and the belt infeed drop point
    boxes = [(L.PICKUP_CART[0], L.PICKUP_CART[1], 1.0, 1.2), (L.UNLOAD_SPOT_2[0], L.UNLOAD_SPOT_2[1], 1.0, 1.2),
             (L.DROP_STATION[0], L.DROP_STATION[1], 1.2, 1.0), (L.XRAY_EXIT_CART[0], L.XRAY_EXIT_CART[1], 1.2, 1.0),
             (L.STORAGE_FREE_SLOT[0], L.STORAGE_FREE_SLOT[1], 1.0, 1.2), (L.ULD_STATION[0], L.ULD_STATION[1], 1.0, 1.2)]
    for (cx, cy, w, l) in boxes:
        for s in (-1, 1):
            line((cx - w / 2, cy + s * l / 2), (cx + w / 2, cy + s * l / 2), "floor_line_white", 0.06)
            line((cx + s * w / 2, cy - l / 2), (cx + s * w / 2, cy + l / 2), "floor_line_white", 0.06)
    # hatched keep-out in front of the shutters
    for k in range(10):
        x = tr[0][0] - 0.4 + k * 0.6
        line((x, ay0 + 0.1), (x + 0.5, ay0 + 0.9), "safety_yellow", 0.08)

    _xform(stage, "/World/Warehouse/Shell")
    acc.write(stage, "/World/Warehouse/Shell")

    # columns (H steel) on a 8 m grid along the walls
    col = M.column_visual(H)
    cacc = MeshAccumulator()
    for (x0, y0, x1, y1) in (A, B, CD):
        for x in np.arange(x0 + 0.3, x1, 8.0):
            for y in (y0 + 0.3, y1 - 0.3):
                if (x0, y0) == (A[0], A[1]) and y == y0 + 0.3 and any(t[0] - 0.6 < x < t[2] + 0.6 for t in tr):
                    continue     # no column inside a truck door
                cacc.merge(col, np.eye(3), (x, y, 0))
                colliders.append(((x, y, H / 2), (0.36, 0.36, H), 0.0))
        for y in np.arange(y0 + 8.0, y1 - 1, 8.0):
            for x in (x0 + 0.3, x1 - 0.3):
                cacc.merge(col, np.eye(3), (x, y, 0))
    _xform(stage, "/World/Warehouse/Columns")
    cacc.write(stage, "/World/Warehouse/Columns")

    # shutters over the truck doors
    for i, t in enumerate(tr):
        w = t[2] - t[0] + 0.8
        _place(stage, f"/World/Warehouse/Shutter_{i}", M.shutter_visual(w, 4.2, H), ((t[0] + t[2]) / 2, ay0 - 0.2, 0))
    e4 = L.ENTRANCES[4]
    _place(stage, "/World/Warehouse/Shutter_E", M.shutter_visual(e4[3] - e4[1] - 0.6, 5.0, H), (cx1 + 0.2, (e4[1] + e4[3]) / 2, 0), math.pi / 2)

    # roof trusses + lamps (+ optional roof panels)
    racc = MeshAccumulator()
    lamp = M.lamp_visual()
    for (x0, y0, x1, y1) in (A, B, CD):
        for y in np.arange(y0 + 4, y1, 8.0):
            racc.bar("beam_yellow", (x0, y, H - 0.3), (x1, y, H - 0.3), 0.25)
            racc.bar("steel", (x0, y, H - 1.2), (x1, y, H - 1.2), 0.12)
            for x in np.arange(x0 + 1.0, x1, 2.0):
                racc.bar("steel", (x, y, H - 1.2), (x + 1.0, y, H - 0.3), 0.06)
                racc.bar("steel", (x + 1.0, y, H - 0.3), (x + 2.0, y, H - 1.2), 0.06)
    for (x, y) in L.ceiling_light_grid():
        racc.merge(lamp, np.eye(3), (x, y, H - 1.4))
    _xform(stage, "/World/Warehouse/RoofStructure")
    racc.write(stage, "/World/Warehouse/RoofStructure")
    roof = MeshAccumulator()
    for (x0, y0, x1, y1) in (A, B, CD):
        roof.box_minmax("wall", (x0, y0, H), (x1, y1, H + 0.15))
    _xform(stage, "/World/Warehouse/Roof")
    roof.write(stage, "/World/Warehouse/Roof")
    if not show_roof:
        UsdGeom.Imageable(stage.GetPrimAtPath("/World/Warehouse/Roof")).MakeInvisible()

    # static colliders
    UsdGeom.Xform.Define(stage, "/World/Warehouse/Colliders")
    for i, (c, s, yaw) in enumerate(colliders):
        add_box_collider(stage, f"/World/Warehouse/Colliders/w{i}", c, s, yaw)


def build_equipment(stage):
    # inspection belt conveyor (vertical on the plan)
    c = L.CONVEYOR_BELT
    _place(stage, "/World/Equipment/InspectionBelt",
           M.belt_conveyor_visual(c[3] - c[1], c[2] - c[0]), ((c[0] + c[2]) / 2, (c[1] + c[3]) / 2, 0))
    add_box_collider(stage, "/World/Equipment/InspectionBelt/col", (0, 0, 0.45), (c[2] - c[0], c[3] - c[1], 0.9))
    # gravity roller conveyor feeding the belt: staff move parcels from the
    # delivered cage cart onto it; it runs along x into the side of the belt infeed
    rl, (rx0, ry) = 2.4, L.ROLLER_INFEED
    _place(stage, "/World/Equipment/RollerInfeed", M.roller_conveyor_visual(rl, 0.8), (rx0 + rl / 2, ry, 0), -math.pi / 2)
    add_box_collider(stage, "/World/Equipment/RollerInfeed/col", (0, 0, 0.4), (0.8, rl, 0.8))
    # safety posts + chain (photo) separating the walkway behind the infeed
    _place(stage, "/World/Equipment/InfeedChain", M.safety_post_chain_visual((rx0 + rl + 0.4, ry - 0.3), (rx0 + rl + 0.4, ry + 3.0)))

    # X-ray screening line
    x = L.XRAY_MACHINE
    _place(stage, "/World/Equipment/XRay", M.xray_machine_visual(x[2] - x[0], x[3] - x[1] + 0.3),
           ((x[0] + x[2]) / 2, (x[1] + x[3]) / 2, 0))
    add_box_collider(stage, "/World/Equipment/XRay/col", (0, 0, 1.0), (x[2] - x[0], x[3] - x[1] + 0.3, 2.0))
    for name, r in (("XRayIn", L.XRAY_IN), ("XRayOut", L.XRAY_OUT)):
        _place(stage, f"/World/Equipment/{name}", M.roller_conveyor_visual(r[2] - r[0], r[3] - r[1] - 0.6, height=0.75),
               ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2, 0), math.pi / 2)
        add_box_collider(stage, f"/World/Equipment/{name}/col", (0, 0, 0.4), (r[3] - r[1] - 0.6, r[2] - r[0], 0.8))

    # ULD roller deck (L-shape)
    for name, r, yaw in (("ULDDeckV", L.ULD_DECK_V, 0.0), ("ULDDeckH", L.ULD_DECK_H, math.pi / 2)):
        lx, ly = (r[2] - r[0], r[3] - r[1]) if yaw == 0 else (r[3] - r[1], r[2] - r[0])
        _place(stage, f"/World/Equipment/{name}", M.roller_conveyor_visual(ly, lx, height=0.50, pitch=0.15),
               ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2, 0), yaw)

    # ULDs on dollies
    for i, r in enumerate(L.ULDS + L.ULDS_OUTSIDE):
        lx, ly = r[2] - r[0], r[3] - r[1]
        yaw = 0.0 if lx >= ly else math.pi / 2
        a, b = (lx, ly) if lx >= ly else (ly, lx)
        _place(stage, f"/World/Equipment/ULD_{i}", M.uld_on_dolly_visual(a, b), ((r[0] + r[2]) / 2, (r[1] + r[3]) / 2, 0), yaw)
        add_box_collider(stage, f"/World/Equipment/ULD_{i}/col", (0, 0, 1.1), (a, b, 2.2))
    # tug (outside) and trucks
    t = L.TUG_OUTSIDE
    _place(stage, "/World/Equipment/Tug", M.truck_visual(t[2] - t[0], t[3] - t[1]), ((t[0] + t[2]) / 2, (t[1] + t[3]) / 2, 0), math.pi)
    for i, t in enumerate(L.TRUCKS):
        _place(stage, f"/World/Equipment/Truck_{i}", M.truck_visual(t[2] - t[0], t[3] - t[1]), ((t[0] + t[2]) / 2, (t[1] + t[3]) / 2, 0))
        add_box_collider(stage, f"/World/Equipment/Truck_{i}/col", (0, 0, 1.6), (t[2] - t[0], t[3] - t[1], 3.2))

    # pallets of cargo near the trucks, folded carts against the wall
    k = 0
    # three pallets on the apron by the trucks, three inside next to the storage rows
    for (x, y) in ((15.5, 29.5), (15.5, 31.2), (17.2, 29.5), (12.5, 48.5), (14.0, 48.5), (12.5, 49.9)):
        _place(stage, f"/World/Equipment/Pallet_{k}", M.pallet_with_boxes_visual(k), (x, y, 0), 0.05 * k)
        add_box_collider(stage, f"/World/Equipment/Pallet_{k}/col", (0, 0, 0.6), (1.1, 1.0, 1.2))
        k += 1
    folded = M.cage_cart_folded_visual()
    facc = MeshAccumulator()
    for i in range(8):
        facc.merge(folded, np.eye(3), (16.5, 47.6 + i * 0.27, 0))
    _place(stage, "/World/Equipment/FoldedCarts", facc, (0, 0, 0), 0.0)


# ----------------------------------------------------------------------------
# Cage carts (dynamic rigid bodies)
# ----------------------------------------------------------------------------
def build_carts(stage):
    """Returns list of dicts {id, path, pose, loaded}."""
    UsdGeom.Scope.Define(stage, "/World/Carts")
    caster_mat = make_physics_material(stage, "/World/PhysicsMaterials/caster", 0.02, 0.02)
    steel_mat = make_physics_material(stage, "/World/PhysicsMaterials/cart_steel", 0.9, 0.8)
    # prototypes (instanced by reference): the tall brown cage of the site photos, empty or with parcels
    UsdGeom.Xform.Define(stage, "/World/Prototypes")
    for name, seed in (("Loaded1", 1), ("Loaded2", 7), ("Empty", None)):
        p = f"/World/Prototypes/Cart{name}"
        UsdGeom.Xform.Define(stage, p)
        M.cage_cart_visual(seed is not None, seed=seed or 0).write(stage, p)
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/Prototypes")).MakeInvisible()

    carts = []
    poses = [(L.PICKUP_CART, True)] + [((x, y, yaw), (i % 3 != 0)) for i, (x, y, yaw) in enumerate(L.STORAGE_CARTS)]
    poses += [(p, False) for p in L.BELT_END_CARTS]
    poses += [(L.XRAY_EXIT_CART, True)]           # screened cargo waiting at the X-ray exit (R2)
    for i, ((x, y, yaw), loaded) in enumerate(poses):
        cid = 100 + i      # AR-marker id on the cart (used by /drive/align_pos)
        path = f"/World/Carts/Cart_{cid}"
        mass = D.PARAM["cage_mass"] + (D.PARAM["cargo_mass"] if loaded else 0.0)
        make_rigid_body(stage, path, (x, y, 0.0), yaw, mass=mass)
        vis = stage.DefinePrim(path + "/Visual", "Xform")
        proto = "/World/Prototypes/Cart" + (("Loaded1" if i % 2 else "Loaded2") if loaded else "Empty")
        vis.GetReferences().AddInternalReference(proto)
        vis.SetInstanceable(True)
        lx, ly = L.CART_L / 2, L.CART_W / 2
        zb, zf = L.CART_BASE_Z, L.CART_BASE_Z + L.CART_FLOOR_T
        add_box_collider(stage, path + "/col_floor", (0, 0, (zb + zf) / 2), (L.CART_L, L.CART_W, zf - zb), physics_material=steel_mat)
        add_box_collider(stage, path + "/col_side_l", (0, ly - 0.01, (zf + L.CART_H) / 2), (L.CART_L, 0.02, L.CART_H - zf))
        add_box_collider(stage, path + "/col_side_r", (0, -ly + 0.01, (zf + L.CART_H) / 2), (L.CART_L, 0.02, L.CART_H - zf))
        for sx in (-1, 1):
            add_box_collider(stage, f"{path}/col_end_{sx + 1}", (sx * (lx - 0.01), 0, (zf + L.CART_H) / 2), (0.02, L.CART_W, L.CART_H - zf))
        for sx in (-1, 1):
            for sy in (-1, 1):
                add_sphere_collider(stage, f"{path}/col_caster_{sx+1}{sy+1}", (sx * L.CASTER_X, sy * L.CASTER_Y, 0.016), 0.016, caster_mat)
        # centre of mass low and centred
        UsdPhysics.MassAPI(stage.GetPrimAtPath(path)).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0.40))
        carts.append({"id": cid, "path": path, "pose": (x, y, yaw), "loaded": loaded})
    return carts


# ----------------------------------------------------------------------------
# TriOrb + towed dolly (official CAD model; see towed_dolly.py for the physics)
# ----------------------------------------------------------------------------
def build_robot(stage, ns="triorb01", pose=(0, 0, 0)):
    return D.build(stage, f"/World/{ns}", pose)


def build_lights(stage):
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Sky")
    dome.CreateIntensityAttr(600.0)
    dome.CreateColorAttr(Gf.Vec3f(0.85, 0.9, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(2500.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 25, 0))
    for i, (x, y) in enumerate(L.ceiling_light_grid()):
        rl = UsdLux.RectLight.Define(stage, f"/World/Lights/Ceiling_{i}")
        rl.CreateWidthAttr(1.1)
        rl.CreateHeightAttr(0.2)
        rl.CreateIntensityAttr(9000.0)
        rl.CreateColorAttr(Gf.Vec3f(1.0, 0.97, 0.9))
        UsdGeom.Xformable(rl).AddTranslateOp().Set(Gf.Vec3d(x, y, L.WALL_H - 1.45))


def build_physics_scene(stage):
    scene = UsdPhysics.Scene.Define(stage, "/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px.CreateEnableCCDAttr(False)
    px.CreateSolverTypeAttr("TGS")
    # ground collider (top at z=0)
    gm = make_physics_material(stage, "/World/PhysicsMaterials/floor", 0.8, 0.7)
    add_box_collider(stage, "/World/Warehouse/Ground", (23, 29, -0.5), (80, 90, 1.0), physics_material=gm)


def build_cameras(stage):
    cams = {
        "Overview": ((21.0, -12.0, 38.0), (21.0, 30.0, 0.0)),
        "Storage": ((-3.0, 26.0, 6.0), (6.0, 38.0, 0.5)),
    }
    for name, (eye, target) in cams.items():
        cam = UsdGeom.Camera.Define(stage, f"/World/Cameras/{name}")
        cam.CreateFocalLengthAttr(18.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
        UsdGeom.Xformable(cam).AddTransformOp().Set(m)


def build_all(stage, show_roof=False):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    for p in ("/World/Warehouse", "/World/Equipment", "/World/Lights", "/World/Cameras", "/World/PhysicsMaterials", "/World/Looks"):
        UsdGeom.Xform.Define(stage, p) if p not in ("/World/PhysicsMaterials", "/World/Looks") else UsdGeom.Scope.Define(stage, p)
    build_physics_scene(stage)
    build_building(stage, show_roof)
    build_equipment(stage)
    carts = build_carts(stage)
    robot = build_robot(stage, "triorb01", L.TRIORB_HOME)
    build_lights(stage)
    build_cameras(stage)
    return carts, robot
