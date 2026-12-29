"""Pull 1.5 m, then push back 4 m along the line with the follower; prints crab angle and yaw at the end.
Arguments: name:value overrides of towed_dolly.PARAM, several cases separated by NEXT."""
import math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "isaac"), os.path.join(HERE, "..", "ros2_ws/src/triorb_sim_bridge/triorb_sim_bridge")]
import isaacsim.core.experimental.utils.app as au, isaacsim.core.experimental.utils.stage as su
from isaacsim.core.simulation_manager import SimulationManager as SM
from isaacsim.core.experimental.prims import RigidPrim
from pxr import UsdGeom
import tow_planner as T, scene_builder, towed_dolly as D
HZ = 120; DT = 1 / HZ; P0 = dict(D.PARAM)
for case in " ".join(sys.argv[1:]).split("NEXT"):
    D.PARAM.clear(); D.PARAM.update(P0); o = dict(kv.split(":") for kv in case.split())
    load = float(o.pop("load", 0)); vb = float(o.pop("v", 0.2)); y0 = float(o.pop("y0", 0.0)); wig = float(o.pop("wig", 0)); lock = o.pop("lock", ""); creep = (float(o.pop("cv", 0.05)), float(o.pop("cl", 0.5)))
    D.PARAM.update({k: float(v) for k, v in o.items()})
    su.create_new_stage(); st = su.get_current_stage()
    UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/World")
    for q in ("PhysicsMaterials", "Looks"): UsdGeom.Scope.Define(st, "/World/" + q)
    scene_builder.build_physics_scene(st)
    kw = {"lock_rear": True} if lock else {}
    paths = D.build(st, "/World/r", (0, 0, 0), visuals=False, **kw)
    app.update(); SM.setup_simulation(dt=DT, device="cpu"); tr = D.TowedTrain((0, 0, 0)); au.play(); app.update(); tr.bind(st, paths); tr._set_load(load)
    fv = RigidPrim(paths["forks"]); t = 0.0; out = []
    d = (-.875, 0, 0)
    legs = [T.plan_tow(d, [(0.625, 0)])]
    if wig: legs.append(wig)
    legs.append(None)
    for p in legs:
        if isinstance(p, float):           # swing the dolly about its rear casters: pin on an arc, there and back
            ph0 = tr.phi; ax, ay = tr.dolly[0] - .35 * math.cos(ph0), tr.dolly[1] - .35 * math.sin(ph0); t0 = t; w0 = 0.25
            A = math.radians(p); Tq = abs(A) / w0
            while t - t0 < 2 * Tq + .5:
                if round((t - t0) * HZ) % 12 == 0:
                    s = t - t0; w = math.copysign(w0, A) * (1 if s < Tq else -1 if s < 2 * Tq else 0)
                    ph = tr.phi; u = .91 * w; vx, vy = -u * math.sin(ph), u * math.cos(ph)
                    ww = w + 1.5 * D.wrap(ph - tr.th); vx += -.315 * ww * math.sin(tr.th); vy += .315 * ww * math.cos(tr.th)
                    c, q = math.cos(tr.th), math.sin(tr.th); tr.set_cmd(c * vx + q * vy, -q * vx + c * vy, ww, t)
                tr.pre_step(DT, t); SM.step(steps=1); tr.read(); t += DT
            continue
        if p is None: p = T.plan_back((tr.dolly[0], tr.dolly[1], 0), (-3.4, y0, 0))
        f = T.Follower(p, v_max=0.4 if p.dir > 0 else vb, creep=creep); buf = []; k = 0
        while not f.done and k < 60 * HZ:
            if k % 12 == 0:
                buf = (buf + [((tr.x, tr.y, tr.th), tr.hitch_angle)])[-2:]; tr.set_cmd(*f.step(*buf[0], .1), t)
                if p.dir < 0 and k % 480 == 0: out.append("%.0f/%.1f" % (1000 * f.e, math.degrees(tr.phi)))
            tr.pre_step(DT, t); SM.step(steps=1); tr.read(); t += DT; k += 1
    fk = [round(math.degrees(D.wrap(2 * math.atan2(z[3], z[0]) - tr.phi))) for z in fv.get_world_poses()[1].numpy()]
    print("REV %-34s max e %4.0f mm, end across %+4.0f mm yaw %+6.2f deg forks %s | e/yaw %s" % (case, 1000 * f.max_e, 1000 * (tr.dolly[1] - y0), math.degrees(tr.phi), fk, " ".join(out)), flush=True)
    au.stop(); app.update()
app.close()
