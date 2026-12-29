"""Physics check of the towed dolly alone (no warehouse, no ROS): C:\\isaacsim\\python.bat scripts\\test_towing.py [case ...]"""
import json, math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "isaac"))
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from pxr import UsdGeom, UsdPhysics
import official_model as O
import scene_builder, towed_dolly as D

cases = sys.argv[1:] or ["tow", "tow_loaded", "push_open"]
DT = 1 / 240


def run(case):
    stage_utils.create_new_stage()
    stage = stage_utils.get_current_stage()
    UsdGeom.SetStageUpAxis(stage, "Z"); UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World"); UsdGeom.Scope.Define(stage, "/World/PhysicsMaterials"); UsdGeom.Scope.Define(stage, "/World/Looks")
    scene_builder.build_physics_scene(stage)
    paths = D.build(stage, "/World/triorb01", (0, 0, 0), visuals=False)
    app.update()
    SimulationManager.setup_simulation(dt=DT, device="cpu")
    tr = D.TowedTrain((0, 0, 0))
    app_utils.play(); app.update()
    tr.bind(stage, paths)
    if "loaded" in case: tr._set_load(90.0)
    log, t = [], 0.0
    T = 24.0 if "tow" in case else 16.0
    for i in range(int(T / DT)):
        if "tow" in case:            # straight, 90 deg turn R=1.6 of the pin, straight, stop
            v = 0.3
            arc = 1.6 * math.pi / 2 / v
            w = v / 1.6 if 6 < t < 6 + arc else 0.0
            pv = v if t < 6 + arc + 6 else 0.0
            # pin moves along its tangent, TriOrb yaw = tangent of the pin path
            tr.set_cmd(pv, w * 0.315, w, t)
        else:
            tr.set_cmd(-0.2 if t > 1 else 0.0, 0.0, 0.0, t)
        tr.pre_step(DT, t)
        SimulationManager.step(steps=1)
        tr.read(); t += DT
        if i % 24 == 0:
            log.append((t, tr.x, tr.y, math.degrees(tr.th), *tr.dolly, math.degrees(tr.phi), math.degrees(tr.hitch_angle)))
    app_utils.stop(); app.update()
    a = np.array(log)
    print(f"\n== {case}: wheel load {tr.wheel_load:.0f} N, max hitch {math.degrees(tr.max_hitch):.1f} deg, dolly z {a[:,6].min()*1000:.1f}..{a[:,6].max()*1000:.1f} mm")
    for r in a[::10]:
        print("t=%5.1f robot=(%.2f,%.2f,%.0f) dolly=(%.2f,%.2f) phi=%.1f hitch=%.1f" % (r[0], r[1], r[2], r[3], r[4], r[5], r[7], r[8]))
    pin = a[:, 1:3] + O.PIN_X * np.c_[np.cos(np.radians(a[:, 3])), np.sin(np.radians(a[:, 3]))]
    print("   pin gap max %.2f mm" % (1000 * np.abs(np.hypot(*(pin - a[:, 4:6]).T) - O.LT).max()), flush=True)


for c in cases: run(c)
app.close()
