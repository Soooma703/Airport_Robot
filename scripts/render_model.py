"""Still pictures of the official A-method model as it is used in the simulation (no physics running)."""
import math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "width": 1600, "height": 900})
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.abspath(os.path.join(HERE, "..", "docs", "images", "official")); os.makedirs(OUT, exist_ok=True)
sys.path.insert(0, os.path.join(HERE, "..", "isaac"))
import isaacsim.core.experimental.utils.stage as su
from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
from pxr import Gf, UsdGeom
import scene_builder as S, towed_dolly as D, official_model as O, layout as L
su.create_new_stage(); st = su.get_current_stage()
UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/World")
S.build_all(st)
UsdGeom.Imageable(st.GetPrimAtPath("/World/triorb01")).MakeInvisible()


def place(path, x, y, z, yaw):
    xf = UsdGeom.Xformable(st.GetPrimAtPath(path)); xf.ClearXformOpOrder()
    m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw))); m.SetTranslateOnly(Gf.Vec3d(x, y, z))
    xf.MakeMatrixXform().Set(m)


def train(name, x, y, th, hitch, h, cage=None):
    p = D.build(st, f"/World/{name}", (x, y, th)); D.pose_lift(p["lift_ops"], h)
    phi = th + hitch; px, py = x + O.PIN_X * math.cos(th), y + O.PIN_X * math.sin(th)
    cx, cy = px - O.LT * math.cos(phi), py - O.LT * math.sin(phi)
    place(p["base"], x, y, 0, th); place(p["dolly"], cx, cy, 0, phi)
    for k, (sx, sy) in D.WHEELS.items():
        for part, dx, z in (("fork", O.CASTER_TRAIL, 0), ("wheel", 0, O.CASTER_R)):
            a, b = sx * O.CASTER_X + dx, sy * O.CASTER_Y
            place(f"/World/{name}/{part}_{k}", cx + a * math.cos(phi) - b * math.sin(phi), cy + a * math.sin(phi) + b * math.cos(phi), z, phi)
    if cage:
        v = st.DefinePrim(f"/World/{name}/cage", "Xform"); v.GetReferences().AddInternalReference("/World/Prototypes/Cart" + cage)
        place(f"/World/{name}/cage", cx, cy, max(0, h - 0.008), phi)
    return cx, cy


def shot(name, eye, target, f=24.0):
    cam = UsdGeom.Camera.Define(st, "/World/ShotCam"); cam.CreateFocalLengthAttr(f); cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
    xf = UsdGeom.Xformable(cam); xf.ClearXformOpOrder()
    xf.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())
    vp = get_active_viewport(); vp.camera_path = "/World/ShotCam"
    for _ in range(70): app.update()
    path = os.path.join(OUT, name + ".png")
    if os.path.exists(path): os.remove(path)
    capture_viewport_to_file(vp, path)
    for _ in range(200):
        app.update()
        if os.path.exists(path) and os.path.getsize(path): break
    print("SHOT", name, os.path.exists(path), flush=True)


H = math.radians
X, Y = 10.5, 45.3
train("low", X, Y, 0, 0, 0.0)
shot("dolly_low", (X + 0.80, Y - 2.2, 1.45), (X - 0.44, Y, 0.05), 28)
UsdGeom.Imageable(st.GetPrimAtPath("/World/low")).MakeInvisible()
train("tow", X, Y, 0, H(-18), 0.043, "Loaded1")
shot("tow_cage", (X + 2.7, Y - 3.7, 2.3), (X - 0.50, Y + 0.05, 0.80), 26)
shot("tow_cage_top", (X - 0.42, Y - 0.02, 5.0), (X - 0.42, Y, 0), 28)
app.close()
