"""Re-render a recorded run of the towed, unpowered dolly as one video per transport.

    C:\\isaacsim\\python.bat isaac\\replay_tow.py --log logs\\flow_20261229_182629 --out logs\\replay_tow [--phases 1,2] [--stills]

Nothing is simulated here: robot, dolly, lift and cart poses are taken from trajectory.csv / events.csv,
so the picture shows exactly the run that the figures and metrics were computed from.  The log has no
caster angles: the front forks and the wheel spin are worked out from the recorded dolly motion (no slip).
Writes R<no>.mp4 (3D view) and R<no>.json (per-frame state for scripts/compose_videos.py).
"""
import argparse
import csv
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ap = argparse.ArgumentParser()
ap.add_argument("--log", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--phases", default="1,2,3,4,5")
ap.add_argument("--fps", type=int, default=24)
ap.add_argument("--stills", action="store_true", help="only a few PNG frames per transport, to check the cameras")
args, _ = ap.parse_known_args()
W, H = 1280, 720

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "width": W, "height": H})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

import layout as L  # noqa: E402
import official_model as O  # noqa: E402
import towed_dolly as D  # noqa: E402
import scene_builder  # noqa: E402

FAST, SLOW = 8.0, 3.0            # playback factor while driving / while aligning and lifting


def fnum(v):
    return float(v) if v != "" else float("nan")


def load():
    rows = list(csv.DictReader(open(os.path.join(args.log, "trajectory.csv"), encoding="utf-8")))
    keep, last = [], -1.0
    for r in rows:                                   # t_sim can repeat: keep strictly increasing samples
        t = fnum(r["t_sim"])
        if t > last:
            keep.append(r)
            last = t
    T = {k: np.array([fnum(r[k]) for r in keep]) for k in ("t_sim", "x", "y", "dolly_x", "dolly_y", "lift_h", "vx", "vy")}
    for k in ("yaw_deg", "dolly_yaw_deg"):
        T[k] = np.unwrap(np.radians([fnum(r[k]) for r in keep]))
    T["phase"] = np.array([int(r["phase_no"]) for r in keep])
    T["cart"] = [r["attached_cart"] for r in keep]
    T["step"] = [r["step"] for r in keep]
    ev = [e for e in csv.DictReader(open(os.path.join(args.log, "events.csv"), encoding="utf-8")) if e["t_sim"]]
    return T, ev


def set_pose(prim, x, y, z, yaw):
    ops = UsdGeom.Xformable(prim).GetOrderedXformOps()
    ops[0].Set(Gf.Vec3d(float(x), float(y), float(z)))
    ops[1].Set(type(ops[1].Get())(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))


T, EV = load()
omni.usd.get_context().new_stage()
app.update()
stage = omni.usd.get_context().get_stage()
carts, robot = scene_builder.build_all(stage, show_roof=False)
cart_by_id = {str(c["id"]): c for c in carts}
start = json.load(open(os.path.join(args.log, "carts_start.json")))
pose = {k: [v[0], v[1], v[2], v[3]] for k, v in start.items()}
for k, c in cart_by_id.items():
    set_pose(stage.GetPrimAtPath(c["path"]), *pose[k])
P = {k: stage.GetPrimAtPath(robot[k]) for k in ("base", "dolly")}
FORK = {k: stage.GetPrimAtPath(p) for k, p in zip(D.WHEELS, robot["forks"])}
WHEEL = {k: stage.GetPrimAtPath(p) for k, p in zip(D.WHEELS, robot["wheels"])}


def casters():
    """Fork yaw and wheel angle of the four casters for every sample, from the dolly motion alone."""
    ts, n = T["t_sim"], len(T["t_sim"])
    out = {}
    for k, (sx, sy) in D.WHEELS.items():
        kx, ky, th = sx * O.CASTER_X + O.CASTER_TRAIL, sy * O.CASTER_Y, T["dolly_yaw_deg"]
        px = T["dolly_x"] + kx * np.cos(th) - ky * np.sin(th)
        py = T["dolly_y"] + kx * np.sin(th) + ky * np.cos(th)
        yaw, spin = np.zeros(n), np.zeros(n)
        psi, w = th[0], 0.0
        for i in range(n):
            if i:
                dx, dy = px[i] - px[i - 1], py[i] - py[i - 1]
                m = max(1, int(math.hypot(dx, dy) / 0.001))
                for _ in range(m):
                    if sx > 0:                       # the wheel trails 12 mm behind the kingpin and cannot slide sideways
                        psi += (-math.sin(psi) * dx + math.cos(psi) * dy) / m / O.CASTER_TRAIL
                    else:                            # rear two are held straight
                        psi = th[i]
                    w += (math.cos(psi) * dx + math.sin(psi) * dy) / m / O.CASTER_R
            yaw[i], spin[i] = psi, w
        out[k] = (yaw, spin)
    return out


CAST = casters()
cam = UsdGeom.Camera.Define(stage, "/World/Cameras/Replay")
cam.CreateFocalLengthAttr(17.0)
cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
cam_op = UsdGeom.Xformable(cam).AddTransformOp()
rp = rep.create.render_product("/World/Cameras/Replay", (W, H))
rgb = rep.AnnotatorRegistry.get_annotator("rgb")
rgb.attach(rp)
rep.orchestrator.set_capture_on_play(False)

cargo = []                                             # (time, cart, loaded): swapped when the staff step ends
for e in EV:
    if e["event"] == "staff":
        d = json.loads(e["detail"])
        cargo.append((float(e["t_sim"]) + float(d["seconds"]), str(d["cart"]), bool(d["loaded"])))
for _t, cid, loaded in cargo:                          # what the cage looks like after the staff step
    q = stage.DefinePrim(cart_by_id[cid]["path"] + "/VisualAfter", "Xform")
    q.GetReferences().AddInternalReference("/World/Prototypes/Cart" + ("Loaded1" if loaded else "Empty"))
    UsdGeom.Imageable(q).CreateVisibilityAttr("invisible")
stage.GetPrimAtPath("/World/Lights/Sun").GetAttribute("inputs:intensity").Set(700.0)      # the white floor burns out in the default light
slow = []                                              # sim-time windows shown slower
t0 = {}
for e in EV:
    for api in ("align_pos", "run_lifter"):
        if e["event"] == f"api:{api}":
            t0[api] = float(e["t_sim"])
        elif e["event"].startswith(f"api:{api}:") and api in t0:
            slow.append((t0.pop(api) - 0.5, float(e["t_sim"]) + 0.8))
for i in range(1, len(T["t_sim"])):                    # backing under a cage / into a cage position
    if T["step"][i] in ("dock", "place"):
        if slow and abs(slow[-1][1] - T["t_sim"][i - 1]) < 1e-6:
            slow[-1] = (slow[-1][0], T["t_sim"][i])
        else:
            slow.append((T["t_sim"][i - 1], T["t_sim"][i]))
print("[replay] slow windows", len(slow), "cargo", cargo, flush=True)

state = {"i": 0, "att": None}


def advance(t):
    """Apply the recorded state at sim time t (t must not go backwards)."""
    ts = T["t_sim"]
    while state["i"] < len(ts) and ts[state["i"]] <= t:
        i = state["i"]
        cid = T["cart"][i]
        if cid and state["att"] is None:
            kx, ky, kphi = T["dolly_x"][i], T["dolly_y"][i], T["dolly_yaw_deg"][i]
            px, py, _z, pyaw = pose[cid]
            c, s = math.cos(kphi), math.sin(kphi)
            state["att"] = (cid, c * (px - kx) + s * (py - ky), -s * (px - kx) + c * (py - ky), pyaw - kphi)
        elif not cid and state["att"] is not None:
            place_cart(i)
            pose[state["att"][0]][2] = 0.0
            set_pose(stage.GetPrimAtPath(cart_by_id[state["att"][0]]["path"]), *pose[state["att"][0]])
            state["att"] = None
        state["i"] += 1
    while cargo and cargo[0][0] <= t:
        _t, cid, loaded = cargo.pop(0)
        old, new = (UsdGeom.Imageable(stage.GetPrimAtPath(cart_by_id[cid]["path"] + q)) for q in ("/Visual", "/VisualAfter"))
        old.MakeInvisible()
        new.GetVisibilityAttr().Set("inherited")
    v = {k: float(np.interp(t, ts, T[k])) for k in ("x", "y", "yaw_deg", "dolly_x", "dolly_y", "dolly_yaw_deg", "lift_h", "vx", "vy")}
    set_pose(P["base"], v["x"], v["y"], 0.0, v["yaw_deg"])
    set_pose(P["dolly"], v["dolly_x"], v["dolly_y"], 0.0, v["dolly_yaw_deg"])
    D.pose_lift(robot["lift_ops"], v["lift_h"])
    c, s = math.cos(v["dolly_yaw_deg"]), math.sin(v["dolly_yaw_deg"])
    for k, (sx, sy) in D.WHEELS.items():
        yaw, spin = (float(np.interp(t, ts, a)) for a in CAST[k])
        lx, ly = sx * O.CASTER_X + O.CASTER_TRAIL, sy * O.CASTER_Y
        kx, ky = v["dolly_x"] + c * lx - s * ly, v["dolly_y"] + s * lx + c * ly
        set_pose(FORK[k], kx, ky, 0.0, yaw)
        wx, wy = kx - O.CASTER_TRAIL * math.cos(yaw), ky - O.CASTER_TRAIL * math.sin(yaw)
        ops = UsdGeom.Xformable(WHEEL[k]).GetOrderedXformOps()
        ops[0].Set(Gf.Vec3d(wx, wy, O.CASTER_R))
        a, b = yaw / 2, spin / 2                    # yaw about z, then spin about the axle (y)
        ops[1].Set(type(ops[1].Get())(math.cos(a) * math.cos(b), -math.sin(a) * math.sin(b), math.cos(a) * math.sin(b), math.sin(a) * math.cos(b)))
    if state["att"] is not None:
        place_cart(None, v)
    return v


def place_cart(i, v=None):
    cid, lon, lat, dyaw = state["att"]
    kx, ky, kphi, h = ((T["dolly_x"][i], T["dolly_y"][i], T["dolly_yaw_deg"][i], T["lift_h"][i]) if v is None
                       else (v["dolly_x"], v["dolly_y"], v["dolly_yaw_deg"], v["lift_h"]))
    c, s = math.cos(kphi), math.sin(kphi)
    pose[cid] = [kx + c * lon - s * lat, ky + s * lon + c * lat, max(0.0, h - 0.008), kphi + dyaw]
    set_pose(stage.GetPrimAtPath(cart_by_id[cid]["path"]), *pose[cid])


DIST, HEIGHT_CAM = 3.7, 3.7


def boxes():
    """Axis-aligned boxes of everything fixed that could hide the train."""
    from pxr import Usd, UsdPhysics
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"], False, True)
    out = []
    for q in stage.Traverse():
        n = str(q.GetPath())
        if not q.HasAPI(UsdPhysics.CollisionAPI) or n.startswith(("/World/triorb01", "/World/Carts")) or "round" in n.lower() or "roof" in n.lower():
            continue
        b = bc.ComputeWorldBound(q).ComputeAlignedRange()
        lo, hi = np.array(b.GetMin()), np.array(b.GetMax())
        if (hi - lo)[2] > 0.3:
            out.append((lo, hi))
    return np.array([b[0] for b in out]), np.array([b[1] for b in out])


def hits(p, q, lo, hi):
    """Number of boxes that the segment p-q passes through."""
    d = np.where(np.abs(q - p) < 1e-9, 1e-9, q - p)
    a, b = (lo - p) / d, (hi - p) / d
    return int(np.sum(np.maximum(np.minimum(a, b).max(1), 0) < np.minimum(np.maximum(a, b).min(1), 1)))


def plan_camera(ts_out):
    """Camera direction over time: sees the TriOrb ahead of the cage, nothing in between, no jumps."""
    lo, hi = boxes()
    cl = np.array([[p[0] - 0.55, p[1] - 0.55, 0.0] for p in pose.values()])
    ch = np.array([[p[0] + 0.55, p[1] + 0.55, 1.7] for p in pose.values()])
    grid = np.arange(ts_out[0], ts_out[-1] + 4.0, 2.0)
    az = np.radians(np.arange(0, 360, 15))
    f = lambda k, t: np.interp(t, T["t_sim"], T[k])  # noqa: E731
    cost = np.zeros((len(grid), len(az)))
    for i, t in enumerate(grid):
        x, y, dx, dy, phi = (float(f(k, t)) for k in ("x", "y", "dolly_x", "dolly_y", "dolly_yaw_deg"))
        c = np.array([(x + dx) / 2, (y + dy) / 2, 0.0])
        for j, a in enumerate(az):
            e = c + (DIST * math.cos(a), DIST * math.sin(a), HEIGHT_CAM)
            w = abs((a - phi + math.pi) % (2 * math.pi) - math.pi)
            cost[i, j] = 1.5 * ((math.degrees(w) - 55) / 40) ** 2
            cost[i, j] += 25 * np.any(np.all((e > lo - 0.25) & (e < hi + 0.25), axis=1))
            for g in ((x, y, 0.1), (dx, dy, 0.5)):
                g = np.array(g)
                cost[i, j] += 12 * min(2, hits(e, g, lo, hi))
            cost[i, j] += 2 * min(2, hits(e, np.array([x, y, 0.1]), cl, ch) - 0)
    n = len(az)
    turn = np.abs((np.arange(n)[:, None] - np.arange(n)[None] + n // 2) % n - n // 2)
    move = 0.8 * turn ** 2
    best, back = cost[0].copy(), []
    for i in range(1, len(grid)):
        tot = best[:, None] + move
        back.append(tot.argmin(0))
        best = tot.min(0) + cost[i]
    k = [int(best.argmin())]
    for b in reversed(back):
        k.append(int(b[k[-1]]))
    ang = np.unwrap(az[k[::-1]])
    w = np.hanning(9)[1:-1]
    ang = np.convolve(np.r_[[ang[0]] * 3, ang, [ang[-1]] * 3], w / w.sum(), "valid")
    print("[replay] camera cost", round(float(best.min()) / len(grid), 2), flush=True)
    return lambda t: float(np.interp(t, grid, ang))


def look(v, az):
    tx, ty = (v["x"] + v["dolly_x"]) / 2, (v["y"] + v["dolly_y"]) / 2
    e = Gf.Vec3d(tx + DIST * math.cos(az), ty + DIST * math.sin(az), HEIGHT_CAM)
    cam_op.Set(Gf.Matrix4d().SetLookAt(e, Gf.Vec3d(tx, ty, 0.55), Gf.Vec3d(0, 0, 1)).GetInverse())


def grab():
    a = np.asarray(rgb.get_data())
    return a[:, :, :3].copy() if a.ndim == 3 and a.shape[0] == H else None


os.makedirs(args.out, exist_ok=True)
warm = True
jobs = [(f"R{p}", int(p)) for p in args.phases.split(",")]
for name, no in jobs:
    idx = np.where(T["phase"] == no)[0]
    a, b = T["t_sim"][idx[0]], T["t_sim"][idx[-1]]
    moving = [i for i in idx if math.hypot(T["vx"][i], T["vy"][i]) > 0.01]
    lift = [i for i in idx if T["lift_h"][i] > 0]
    b = min(b, T["t_sim"][max(moving[-1], lift[-1])] + 2.0)          # cut the idle tail after the mission
    times, t = [], a
    while t < b:
        f = SLOW if any(p <= t <= q for p, q in slow) else FAST
        times.append((t, f))
        t += f / args.fps
    if args.stills:
        times = [times[int(k * (len(times) - 1))] for k in (0.05, 0.3, 0.5, 0.7, 0.97)]
    v = advance(times[0][0])
    az = plan_camera([a, b])
    look(v, az(times[0][0]))
    for _ in range(90 if warm else 40):                               # streaming textures / denoiser
        app.update()
    warm = False
    ff = None
    if not args.stills:
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(args.fps),
                               "-i", "-", "-c:v", "libx264", "-crf", "16", "-pix_fmt", "yuv420p", os.path.join(args.out, f"{name}.mp4")],
                              stdin=subprocess.PIPE)
    meta = []
    for n, (t, f) in enumerate(times):
        v = advance(t)
        look(v, az(t))
        rep.orchestrator.step(rt_subframes=12 if args.stills else 3, delta_time=0.0)
        img = grab()
        if img is None:
            raise SystemExit("[replay] no image from the renderer")
        if args.stills:
            from PIL import Image
            Image.fromarray(img).save(os.path.join(args.out, f"still_{name}_{n}.png"))
        else:
            ff.stdin.write(img.tobytes())
        meta.append(dict(t=t, f=f, x=v["x"], y=v["y"], yaw=v["yaw_deg"], dx=v["dolly_x"], dy=v["dolly_y"], dyaw=v["dolly_yaw_deg"],
                         lift=v["lift_h"], cart=(state["att"][0] if state["att"] else ""), cart_pose=(pose[state["att"][0]] if state["att"] else None)))
        if n % 100 == 0:
            print(f"[replay] {name}: frame {n}/{len(times)}", flush=True)
    if ff:
        ff.stdin.close()
        ff.wait()
        json.dump(dict(fps=args.fps, t0=a, frames=meta, carts={k: p for k, p in pose.items()}), open(os.path.join(args.out, f"{name}.json"), "w"))
print("[replay] done", flush=True)
app.close()
