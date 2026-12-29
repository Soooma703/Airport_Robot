"""Drive every step of routes.STEPS with the physics dolly on an empty floor (no warehouse, no ROS).
    C:\\isaacsim\\python.bat scripts\\test_route_physics.py [first_step last_step]
Checks the follower: path error of the dolly, hitch angle, end error.  Pose and hitch angle are given to
the follower at 10 Hz and 0.1 s late, like over ROS."""
import json, math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "isaac"), os.path.join(HERE, "..", "ros2_ws/src/triorb_sim_bridge/triorb_sim_bridge")]
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.simulation_manager import SimulationManager
from pxr import UsdGeom
import routes as R, tow_planner as T, scene_builder, towed_dolly as D

a = [int(v) for v in sys.argv[1:3]] or [0, len(R.STEPS)]
HZ = int(os.environ.get("HZ", "240")); DT = 1 / HZ
plans, d, loaded = [], (R.HOME[0], R.HOME[1] - 0.875, math.pi / 2), False
for i, s in enumerate(R.STEPS):
    if s[0] in ("lift", "lower"): loaded = s[0] == "lift"
    if s[0] not in ("tow", "dock", "place"): continue
    p = T.plan_tow(d, s[1]) if s[0] == "tow" else T.plan_back(d, R.spot_pose(s[1]))
    plans.append((i, s, p, loaded, d)); d = p.train(len(p.s) - 1)[1]
plans = [q for q in plans if a[0] <= q[0] <= a[1]]
d0 = plans[0][4]
start = (d0[0] + 0.875 * math.cos(d0[2]), d0[1] + 0.875 * math.sin(d0[2]), d0[2])
stage_utils.create_new_stage(); stage = stage_utils.get_current_stage()
UsdGeom.SetStageUpAxis(stage, "Z"); UsdGeom.SetStageMetersPerUnit(stage, 1.0); UsdGeom.Xform.Define(stage, "/World")
for q in ("PhysicsMaterials", "Looks"): UsdGeom.Scope.Define(stage, "/World/" + q)
scene_builder.build_physics_scene(stage)
paths = D.build(stage, "/World/triorb01", start, visuals=False)
app.update(); SimulationManager.setup_simulation(dt=DT, device="cpu")
tr = D.TowedTrain(start); app_utils.play(); app.update(); tr.bind(stage, paths)
t = 0.0
from isaacsim.core.experimental.prims import RigidPrim
fv = RigidPrim(paths["forks"])
def forks():
    q = fv.get_world_poses()[1].numpy()
    return [round(math.degrees(D.wrap(2 * math.atan2(z[3], z[0]) - tr.phi))) for z in q]
for i, s, p, ld, dstart in plans:
    tr._set_load((90.0 if i in (5, 17, 18, 24) else 30.0) if ld else 0.0)
    f = R.make_leg(s, dstart, ld); tr.max_hitch = 0.0
    cmd, buf, t0, k, off = (0, 0, 0), [], t, 0, 0.0
    while not f.done and t - t0 < 500:
        if k % (HZ // 10) == 0:
            buf.append(((tr.x, tr.y, tr.th), tr.hitch_angle)); buf = buf[-2:]
            if os.environ.get("FORKS") and k % (HZ * 4) == 0: print("STEP   t=%.0f forks" % (t - t0), forks(), flush=True)
            cmd = f.step(*buf[0], 0.1); tr.set_cmd(*cmd, t)
        tr.pre_step(DT, t); SimulationManager.step(steps=1); tr.read(); t += DT; k += 1
    for _ in range(int(1.0 / DT)):
        tr.set_cmd(0, 0, 0, t); tr.pre_step(DT, t); SimulationManager.step(steps=1); tr.read(); t += DT
    if os.environ.get("FORKS"): print("STEP forks end", forks(), flush=True)
    e = p.train(len(p.s) - 1)[1]
    ex, ey = tr.dolly[0] - e[0], tr.dolly[1] - e[1]; c, q = math.cos(e[2]), math.sin(e[2])
    print("STEP %2d %-5s %5.1f s  path err %4.0f mm %4.1f deg  hitch max %4.1f  end: along %+5.0f across %+5.0f mm yaw %+5.2f deg" % (
        i, s[0], t - t0, 1000 * f.max_e, math.degrees(f.max_psi), math.degrees(tr.max_hitch), 1000 * (ex * c + ey * q), 1000 * (-ex * q + ey * c), math.degrees(D.wrap(tr.phi - e[2]))), " gates(e,yaw,dev) %s" % f.gates if hasattr(f, "gates") else "", flush=True)
app.close()
