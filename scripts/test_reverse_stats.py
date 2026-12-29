"""How repeatable is the push-back?  Pull 3 m forward, push 3.1 m back (that is where the gate sits), many times.
Arguments: name:value (cv creep speed, cl creep length, g gain factor while creeping, load kg, n trials, seed)."""
import math, os, random, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "isaac"), os.path.join(HERE, "..", "ros2_ws/src/triorb_sim_bridge/triorb_sim_bridge")]
import isaacsim.core.experimental.utils.app as au, isaacsim.core.experimental.utils.stage as su
from isaacsim.core.simulation_manager import SimulationManager as SM
from pxr import UsdGeom
import tow_planner as T, scene_builder, towed_dolly as D
HZ = 120; DT = 1 / HZ
for case in " ".join(sys.argv[1:]).split("NEXT"):
    o = {k: float(v) for k, v in (kv.split(":") for kv in case.split())}
    T.Follower.B_DELTA, T.Follower.B_FILT, T.Follower.B_OM, T.Follower.B_GAIN = o.get("bd", .1), o.get("bf", .2), o.get("bo", 1.1), o.get("bg", 1.0)
    creep = (o.get("cv", .05), o.get("cl", .0)); rnd = random.Random(o.get("seed", 1))
    D.PARAM["rear_lock"] = int(o.get("lock", 1))
    su.create_new_stage(); st = su.get_current_stage()
    UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/World")
    for q in ("PhysicsMaterials", "Looks"): UsdGeom.Scope.Define(st, "/World/" + q)
    scene_builder.build_physics_scene(st)
    paths = D.build(st, "/World/r", (0, 0, 0), visuals=False)
    app.update(); SM.setup_simulation(dt=DT, device="cpu"); tr = D.TowedTrain((0, 0, 0)); au.play(); app.update(); tr.bind(st, paths); tr._set_load(o.get("load", 0)); t = 0.0
    res = []; fv = __import__('isaacsim.core.experimental.prims', fromlist=['RigidPrim']).RigidPrim(paths['forks'])
    for n in range(int(o.get("n", 8))):
        y0 = rnd.uniform(-.01, .01)
        for d in (1, -1):
            if d > 0:
                p = T.Path(+1); x0 = tr.dolly[0]; m = int((3.1 + (0 if n else -0.0)) / T.DS)
                for i in range(m + 1): p.add(-0.875 + 3.1 * i / m - (T.L_EFF - T.LT), 0, 0, 0.0)
                xs = p.x[-1] + T.L_EFF - T.LT
                f = T.Follower(p, v_max=.3, creep=creep if n else (0, 0))
            else:
                f = T.Follower(T.plan_back((xs, 0, 0), (xs - 3.1, y0, 0)), v_max=o.get("v", .2), creep=creep)
            buf = []; k = 0; mx = 0
            while not f.done and k < 90 * HZ:
                if k % 12 == 0:
                    buf = (buf + [((tr.x, tr.y, tr.th), tr.hitch_angle)])[-2:]; tr.set_cmd(*f.step(*buf[0], .1), t)
                tr.pre_step(DT, t); SM.step(steps=1); tr.read(); t += DT; k += 1
                if d < 0 and "trace" in o and int(o["trace"]) == n and k % 120 == 1 and k < 2000:
                    fk = [round(math.degrees(D.wrap(2 * math.atan2(z[3], z[0]) - tr.phi))) for z in fv.get_world_poses()[1].numpy()]
                    print("STAT  t%.1f s%.2f v%.2f y%+.0f phi%+.1f hitch%+.1f delta%+.1f e%+.0f forks%s" % (k / HZ, f.p.s[f.i], f.v, 1000 * tr.dolly[1], math.degrees(tr.phi), math.degrees(tr.hitch_angle), math.degrees(f.delta), 1000 * f.e, fk), flush=True)
                if d < 0: mx = max(mx, abs(tr.dolly[1]))
            if n == 0 and d > 0: pass
        e, psi = tr.dolly[1] - y0, tr.phi
        res.append((1000 * e, math.degrees(psi), 1000 * (abs(e) + .39 * abs(math.sin(psi))), 1000 * mx))
        # next pull starts from here
        T_x = tr.dolly[0]
        for_x = T_x
        xs0 = xs
    ok = sum(r[2] <= 28 for r in res)
    print("STAT %-40s pass %d/%d  yaw %s  side swing %s" % (case.strip(), ok, len(res), [round(r[1], 1) for r in res], [round(r[3]) for r in res]), flush=True)
    au.stop(); app.update()
app.close()
