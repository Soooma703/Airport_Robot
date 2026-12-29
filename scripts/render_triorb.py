"""Look check of the reconstructed TriOrb body, one view close to the official picture."""
import os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True, "width": 1100, "height": 740})
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = sys.argv[1]
sys.path.insert(0, os.path.join(HERE, "..", "isaac"))
import isaacsim.core.experimental.utils.stage as su
from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file
from pxr import Gf, UsdGeom, UsdLux
import triorb_body as TB
from meshkit import MeshAccumulator
su.create_new_stage(); st = su.get_current_stage(); UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/World")
m = MeshAccumulator(); m.box("floor", (0, 0, -0.01), (6, 6, 0.02)); m.write(st, "/World/F"); TB.write(st, "/World/T")
UsdLux.DomeLight.Define(st, "/World/D").CreateIntensityAttr(500)
k = UsdLux.RectLight.Define(st, "/World/K"); k.CreateIntensityAttr(6000); k.CreateWidthAttr(1.5); k.CreateHeightAttr(1.5); UsdGeom.Xformable(k).AddTranslateOp().Set(Gf.Vec3d(-0.6, 0.3, 2.2))
for name, eye, tgt, f in (("a", (1.64, 0, 1.19), (0.03, 0, 0.06), 77), ("b", (0.9, -1.0, 0.16), (0, 0, 0.07), 50), ("c", (0.01, 0, 2.2), (0, 0, 0), 77)):
    cam = UsdGeom.Camera.Define(st, "/World/Cam"); cam.CreateFocalLengthAttr(f); cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 50))
    xf = UsdGeom.Xformable(cam); xf.ClearXformOpOrder(); xf.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0, 0, 1)).GetInverse())
    vp = get_active_viewport(); vp.camera_path = "/World/Cam"
    for _ in range(50): app.update()
    p = os.path.join(OUT, f"tb_{name}.png")
    if os.path.exists(p): os.remove(p)
    capture_viewport_to_file(vp, p)
    for _ in range(200):
        app.update()
        if os.path.exists(p) and os.path.getsize(p): break
app.close()
