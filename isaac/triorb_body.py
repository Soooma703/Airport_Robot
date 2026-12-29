"""TriOrb BASE body for the simulation: a RECONSTRUCTION, not TriOrb's CAD.

TriOrb publishes no 3D model (GitHub TriOrb-Inc and triorb.co.jp checked 2026-12-29).  Overall sizes are the
published ones for the standard model: 494 mm wide, 148 mm high, 28 mm ground clearance, balls 100 mm.
The outline between them was measured on the official product picture (camera pose solved from 16 points,
residual 5 px of 890; the width came out as 493 mm), so shapes are good to about 1 cm.
Not known from public data: exact length (447 mm here), where the drive centre sits, what is under the shell.

Frame: drive centre = centroid of the three balls, on the floor, +x = the ball that leads.  Metres.
"""
import math

import numpy as np

HEIGHT, CLEARANCE, BALL_D = 0.148, 0.028, 0.100
BALL_R0 = 0.1964               # ball centres from the robot centre
LOBE_R = 0.0776                # rounded corner around each ball
FLAT_D, FLAT_HW = 0.1635, 0.0665   # flat side: distance from the centre, half width
RIM_Z, HUB_Z = 0.109, 0.145
DOME_R, DISC_R = 0.055, 0.0714
INSET = 0.029                  # the sides lean in towards the floor
N = 360


def _radius():
    """Outline radius at N equal angles (three-fold symmetric, mirror symmetric)."""
    a = np.degrees(np.linspace(0, 2 * math.pi, N, endpoint=False))
    a = np.abs((a + 60) % 120 - 60)                      # 0 = ball direction, 60 = flat side
    tang = math.degrees(math.asin(LOBE_R / BALL_R0))
    corner = 60 - math.degrees(math.atan2(FLAT_HW, FLAT_D))
    s = np.sin(np.radians(np.minimum(a, tang)))
    lobe = BALL_R0 * np.sqrt(1 - s ** 2) + np.sqrt(np.maximum(LOBE_R ** 2 - (BALL_R0 * s) ** 2, 0))
    flat = FLAT_D / np.cos(np.radians(60 - np.maximum(a, corner)))
    w = np.clip((a - tang) / (corner - tang), 0, 1)
    r = np.where(a <= tang, lobe, np.where(a >= corner, flat, (1 - w) * lobe[a <= tang].min() + w * FLAT_D / math.cos(math.radians(60 - corner))))
    k = np.exp(-0.5 * (np.arange(-9, 10) / 2.5) ** 2)
    k /= k.sum()
    return np.convolve(np.r_[r[-9:], r, r[:9]], k, "valid")


R_OUT = _radius()


def outline(step=1):
    """Plan outline (CCW, n x 2), robot frame."""
    a = np.linspace(0, 2 * math.pi, N, endpoint=False)
    return np.c_[R_OUT * np.cos(a), R_OUT * np.sin(a)][::step]


def outline_at(x, y, th, step=6):
    c, s = math.cos(th), math.sin(th)
    return outline(step) @ np.array([[c, s], [-s, c]]) + (x, y)


def _smooth(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


def top_z(x, y):
    """Upper surface: flat centre, falling to the lower rim around each ball."""
    drop = np.zeros_like(np.asarray(x, float))
    for k in range(3):
        c, s = math.cos(k * 2 * math.pi / 3), math.sin(k * 2 * math.pi / 3)
        u, v = c * x + s * y, -s * x + c * y
        edge = 0.082 + 0.057 * np.minimum(np.abs(v) / 0.108, 1.0) ** 2
        drop = np.maximum(drop, _smooth((u - edge) / 0.050))
    return HUB_Z - (HUB_Z - RIM_Z) * drop


def _loft(rings):
    """Quads between equal rings; the first and last ring are closed with a fan."""
    m, n = len(rings), len(rings[0])
    p = np.vstack(rings + [rings[0].mean(0)[None], rings[-1].mean(0)[None]])
    i = np.arange(n)
    j = (i + 1) % n
    f = [np.c_[q * n + i, q * n + j, (q + 1) * n + j, (q + 1) * n + i] for q in range(m - 1)]
    tri = [t for q in f for t in (q[:, [0, 1, 2]], q[:, [0, 2, 3]])]
    tri += [np.c_[np.full(n, m * n), j, i], np.c_[np.full(n, m * n + 1), (m - 1) * n + i, (m - 1) * n + j]]
    return p, np.vstack(tri)


def _side(ang, frac, lift=0.0012):
    """Point on the leaning side; frac 0 = floor edge, 1 = rim."""
    r = np.interp(ang % (2 * math.pi), np.linspace(0, 2 * math.pi, N + 1), np.r_[R_OUT, R_OUT[0]])
    z1 = float(top_z(r * math.cos(ang), r * math.sin(ang))) - 0.010
    q = r - INSET * (1 - frac) + lift
    return [q * math.cos(ang), q * math.sin(ang), CLEARANCE + frac * (z1 - CLEARANCE)]


def meshes():
    """[(material, points, triangles)]"""
    a = np.linspace(0, 2 * math.pi, N, endpoint=False)
    e = np.c_[np.cos(a), np.sin(a)]
    zt = top_z(R_OUT * e[:, 0], R_OUT * e[:, 1])
    rings = [np.c_[(R_OUT - INSET - 0.006)[:, None] * e, np.full(N, CLEARANCE)]]
    for f in np.linspace(0, 1, 7):
        rings.append(np.c_[(R_OUT - INSET * (1 - f))[:, None] * e, CLEARANCE + 0.004 * (f == 0) + f * (zt - 0.010 - CLEARANCE)])
    for b in np.linspace(0, math.pi / 2, 6)[1:]:                        # rounded lip
        rings.append(np.c_[(R_OUT - 0.008 * (1 - math.cos(b)))[:, None] * e, zt - 0.010 * (1 - math.sin(b))])
    for q in np.linspace(1, 0.01, 70)[1:]:
        xy = q * (R_OUT - 0.008)[:, None] * e
        rings.append(np.c_[xy, top_z(xy[:, 0], xy[:, 1])])
    out = [("triorb_body",) + _loft(rings)]

    def patch(mat, poly):                                               # small flat piece, wound to face outwards
        p = np.asarray(poly, float)
        n = np.cross(p[1] - p[0], p[2] - p[0])
        if np.dot(n, p.mean(0) - [0, 0, 0.05]) < 0:
            p = p[::-1]
        out.append((mat, p, np.array([[0, i, i + 1] for i in range(1, len(p) - 1)])))

    def strip(mat, xy, half):                                           # thin line on the top surface
        xy = np.asarray(xy, float)
        d = np.gradient(xy, axis=0)
        n = np.c_[-d[:, 1], d[:, 0]] / np.linalg.norm(d, axis=1)[:, None] * half
        for i in range(len(xy) - 1):
            q = np.array([xy[i] + n[i], xy[i] - n[i], xy[i + 1] - n[i + 1], xy[i + 1] + n[i + 1]])
            patch(mat, np.c_[q, top_z(q[:, 0], q[:, 1]) + 0.0006])

    t = np.linspace(0, 2 * math.pi, 73)
    strip("rubber", DISC_R * np.c_[np.cos(t), np.sin(t)], 0.0008)
    for k in range(3):
        th = k * 2 * math.pi / 3
        rot = np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]])
        on = lambda uv: np.asarray(uv, float) @ rot  # noqa: E731
        c = on([[BALL_R0, 0]])[0]
        # ball: 100 mm on the floor, its cover shows above the shell up to the full height
        for r, zc in ((BALL_D / 2, BALL_D / 2), (DOME_R, HEIGHT - DOME_R)):
            out.append(("triorb_ball",) + _loft([np.c_[c + r * math.sin(b) * np.c_[np.cos(t[:-1]), np.sin(t[:-1])], np.full(72, zc - r * math.cos(b))]
                                                 for b in np.linspace(0.02, math.pi - 0.02, 30)]))
        strip("rubber", c + 0.0600 * np.c_[np.cos(t), np.sin(t)], 0.0010)
        uv = np.array([[0.094, -0.0038], [0.132, -0.0075], [0.132, 0.0075], [0.094, 0.0038]])     # light in front of the ball
        for i in range(8):
            f0, f1 = i / 8, (i + 1) / 8
            q = np.array([uv[0] + f0 * (uv[1] - uv[0]), uv[0] + f1 * (uv[1] - uv[0]), uv[3] + f1 * (uv[2] - uv[3]), uv[3] + f0 * (uv[2] - uv[3])])
            q = on(q)
            patch("triorb_led", np.c_[q, top_z(q[:, 0], q[:, 1]) + 0.0012])
        g = 0.030
        patch("triorb_led", [_side(th - g, 0.90), _side(th + g, 0.90), _side(th + g * 0.45, 0.15), _side(th - g * 0.45, 0.15)])
        fl = th + math.pi / 3
        g = 0.034
        patch("triorb_led", [_side(fl - g, 0.42), _side(fl + g, 0.42), _side(fl + g * 0.5, 0.03), _side(fl - g * 0.5, 0.03)])
        for i in range(1, 8):                                          # cooling slots beside the light
            for sg in (-1, 1):
                b0 = fl + sg * (0.055 + 0.030 * i)
                patch("rubber", [_side(b0, 0.08), _side(b0 + sg * 0.007, 0.08), _side(b0 + sg * 0.007 - sg * 0.02, 0.50 - 0.03 * i), _side(b0 - sg * 0.02, 0.50 - 0.03 * i)])
        rf = np.array([[math.cos(fl), math.sin(fl)], [-math.sin(fl), math.cos(fl)]])
        rect = np.array([[0.139, -0.058], [0.147, -0.062], [0.147, 0.062], [0.139, 0.058], [0.139, -0.058]])
        for i in range(4):
            strip("rubber", np.linspace(rect[i], rect[i + 1], 3) @ rf, 0.0006)
    return out


def write(stage, parent):
    """Visual meshes with smooth normals under `parent`."""
    from meshkit import get_material
    from pxr import Gf, UsdGeom, UsdShade, Vt

    if not stage.GetPrimAtPath(parent):
        UsdGeom.Xform.Define(stage, parent)
    by = {}
    for mat, p, f in meshes():
        by.setdefault(mat, []).append((p, f))
    for mat, lst in by.items():
        P, F, base = [], [], 0
        for p, f in lst:
            P.append(p)
            F.append(f + base)
            base += len(p)
        p, f = np.vstack(P).astype(np.float32), np.vstack(F).astype(np.int32)
        fn = np.cross(p[f[:, 1]] - p[f[:, 0]], p[f[:, 2]] - p[f[:, 0]])
        n = np.zeros_like(p)
        for i in range(3):
            np.add.at(n, f[:, i], fn)
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        m = UsdGeom.Mesh.Define(stage, f"{parent}/{mat}")
        m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(p))
        m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(f.reshape(-1))))
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n))
        m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        m.CreateSubdivisionSchemeAttr("none")
        m.CreateDoubleSidedAttr(True)
        m.CreateExtentAttr([Gf.Vec3f(*map(float, p.min(0))), Gf.Vec3f(*map(float, p.max(0)))])
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(get_material(stage, mat))


def collider(stage, path):
    """Convex hull of the outline."""
    from pxr import Gf, UsdGeom, UsdPhysics, Vt

    o = outline(6)
    p = np.vstack([np.c_[o, np.full(len(o), z)] for z in (CLEARANCE, HUB_Z)]).astype(np.float32)
    n = len(o)
    f = [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(p))
    m.CreateFaceVertexCountsAttr([4] * n)
    m.CreateFaceVertexIndicesAttr([int(i) for q in f for i in q])
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("convexHull")


if __name__ == "__main__":
    o = outline()
    print("x %.1f..%.1f mm  y %.1f..%.1f mm" % tuple(1000 * v for v in (o[:, 0].min(), o[:, 0].max(), o[:, 1].min(), o[:, 1].max())))
    print({m: (len(p), p.min(0).round(3).tolist(), p.max(0).round(3).tolist()) for m, p, f in meshes() if m == "triorb_body"})
