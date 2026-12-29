"""Sweep the TriOrb + dolly (+ carried cart) footprint along routes.STEPS and report any
overlap with warehouse colliders or parked cage carts.  Kinematic bodies pass through static
geometry silently in the simulator, so this check is what proves the route is collision free.

Run with Isaac Sim's Python (needs pxr) after the USD has been exported once:
    C:\\isaacsim\\python.bat scripts\\check_routes.py
"""

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "triorb_sim_bridge", "triorb_sim_bridge"))
import routes as R  # noqa: E402
import tow_planner as T  # noqa: E402

try:
    from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402
except ImportError:      # Isaac Sim's python.bat: pxr becomes importable once Kit is up
    from isaacsim import SimulationApp  # noqa: E402

    _app = SimulationApp({"headless": True})
    from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

MARGIN = 0.05
CART = (1.000, 0.800)
DOLLY = (0.850, 0.548)
ROBOT = (0.494, 0.494)


def obb(cx, cy, yaw, lx, ly):
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = lx / 2, ly / 2
    return np.array([[cx + c * a - s * b, cy + s * a + c * b] for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))])


def overlap(p, q, margin=0.0):
    for poly in (p, q):
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            n = np.array([-e[1], e[0]]) / (np.linalg.norm(e) + 1e-12)
            a, b = p @ n, q @ n
            if a.max() + margin <= b.min() or b.max() + margin <= a.min():
                return False
    return True


def gap(p, q):
    """distance between two convex quads (0 = touching or overlapping)"""
    if overlap(p, q):
        return 0.0
    best = 9e9
    for a, b in ((p, q), (q, p)):
        for v in a:
            for i in range(4):
                e = b[(i + 1) % 4] - b[i]
                t = min(1.0, max(0.0, float((v - b[i]) @ e) / float(e @ e + 1e-12)))
                best = min(best, float(np.hypot(*(v - b[i] - t * e))))
    return best


def static_obstacles(usd):
    st = Usd.Stage.Open(usd)
    cache = UsdGeom.XformCache()
    obs = []
    for prim in st.Traverse():
        path = str(prim.GetPath())
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or not prim.IsA(UsdGeom.Cube):
            continue
        if path.startswith("/World/triorb01") or path.startswith("/World/Carts") or path.endswith("/Ground"):
            continue
        m = cache.GetLocalToWorldTransform(prim)
        size = UsdGeom.Cube(prim).GetSizeAttr().Get() or 2.0
        corners = []
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    p = m.Transform((sx * size / 2, sy * size / 2, sz * size / 2))
                    corners.append((p[0], p[1], p[2]))
        c = np.array(corners)
        if c[:, 2].max() < 0.03 or c[:, 2].min() > 1.9:      # floor paint / above the carts
            continue
        # 2D OBB: take the four corners of the bottom face
        bot = c[c[:, 2] <= c[:, 2].min() + 1e-6][:, :2]
        if len(bot) != 4:
            continue
        ctr = bot.mean(axis=0)
        ang = np.arctan2(bot[:, 1] - ctr[1], bot[:, 0] - ctr[0])
        obs.append((path, bot[np.argsort(ang)]))
    carts = {}
    for prim in st.Traverse():
        p = str(prim.GetPath())
        if p.startswith("/World/Carts/Cart_") and p.count("/") == 3:
            m = cache.GetLocalToWorldTransform(prim)
            t = m.ExtractTranslation()
            r = m.ExtractRotationMatrix()
            carts[p.split("_")[-1]] = [t[0], t[1], math.atan2(r[0][1], r[0][0])]
    return obs, carts


def main():
    usd = os.path.join(ROOT, "usd", "airport_cargo_warehouse.usd")
    obs, carts = static_obstacles(usd)
    print(f"{len(obs)} static colliders, {len(carts)} carts")
    th = math.radians(R.HOME[2])
    d = T.LT - T.PIN_X          # TriOrb centre -> dolly centre
    dolly = (R.HOME[0] - d * math.cos(th), R.HOME[1] - d * math.sin(th), th)
    carried = under = None      # cart on the rails / cart on the floor above the dolly
    problems, close = 0, []

    def nearest(spot):
        sx, sy, _ = R.SPOTS[spot]
        return min(carts, key=lambda k: math.hypot(carts[k][0] - sx, carts[k][1] - sy))

    for i, st in enumerate(R.STEPS):
        kind = st[0]
        if kind in ("tow", "dock", "place"):
            target = None
            if kind == "dock":
                under = nearest(st[1])
            leg = R.make_leg(st, dolly, carried is not None)
            path = leg.p if hasattr(leg, "p") else leg.f.p
            best, hits = (9.9, "", None), {}
            for j in range(0, len(path.s), 2):
                rob, dol = path.train(j)
                parts = [obb(*rob, *ROBOT), obb(*dol, *DOLLY)] + ([obb(*dol, *CART)] if carried is not None else [])
                for name, poly in obs + [(f"cart {k}", obb(*c, *CART)) for k, c in carts.items() if k not in (carried, under)]:
                    if min(np.hypot(*(poly.mean(axis=0) - q.mean(axis=0))) for q in parts) > 1.2 + np.ptp(poly, axis=0).max():
                        continue
                    g = min(gap(q, poly) for q in parts)
                    if g < best[0]:
                        best = (g, name, dol)
                    if g < MARGIN:
                        hits[name] = min(g, hits.get(name, 9))
            if hits:
                problems += 1
                print(f"  !! step {i} {st}: {hits}")
            print(f"  step {i:2d} {kind:5s} {'loaded' if carried else 'empty '} {path.length:5.1f} m  closest {1000 * best[0]:.0f} mm to {best[1]} "
                  f"at dolly ({best[2][0]:.2f}, {best[2][1]:.2f})" if best[2] else f"  step {i:2d} {kind:5s} {path.length:5.1f} m  nothing within 1 m")
            dolly = path.train(len(path.s) - 1)[1]
            if carried is not None:
                carts[carried] = list(dolly)
            elif kind == "tow":
                under = None
        elif kind == "lift":
            carried = min(carts, key=lambda k: math.hypot(carts[k][0] - dolly[0], carts[k][1] - dolly[1]))
            under = None
        elif kind == "lower":
            sx, sy, _ = R.SPOTS[st[1]]
            if math.hypot(dolly[0] - sx, dolly[1] - sy) > 0.02:
                print(f"  !! step {i}: cart lowered at ({dolly[0]:.2f},{dolly[1]:.2f}) instead of ({sx},{sy})")
                problems += 1
            under, carried = carried, None
    print("route check:", "OK" if problems == 0 else f"{problems} problem(s)", f"(margin {1000 * MARGIN:.0f} mm)")
    return problems


if __name__ == "__main__":
    rc = 1 if main() else 0
    sys.stdout.flush()
    os._exit(rc)
