#!/usr/bin/env python3
"""Trajectory figures and measured values for one recorded full-flow run.

NOTE: analyse() and the figures below belong to the runs of the earlier model (hitch lock, 21 Dec).
Runs with the towed dolly are plotted by scripts/tow_figs.py, which uses the loading and plan drawing here.

    python3 scripts/plot_flow.py logs/flow_YYYYmmdd_HHMMSS [--out docs/images/flow_check]

Reads the flight recorder of a_method_mission (trajectory.csv, events.csv, carts_*.json,
run_info.json) and usd/plan_colliders.json (scripts/dump_plan.py).  Writes PNG figures,
metrics.json and series.json for scripts/build_flow_deck.py.
Needs numpy + matplotlib (WSL: python3-matplotlib).  Pure Python otherwise.
"""
import argparse
import csv
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Circle, Patch, Polygon, Rectangle  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "isaac"))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "triorb_sim_bridge", "triorb_sim_bridge"))
import layout as L  # noqa: E402
import routes as R  # noqa: E402

LANG = "en"
JA = {
    "R1 Feed transport": "R1 投入搬送", "R4 Empty-cart return": "R4 空台車返却", "R2 Post-inspection transport": "R2 検査後搬送",
    "R3 ULD supply": "R3 ULD供給",
    "unloading area": "荷下ろし場", "belt-conveyor infeed": "ベルトコンベア投入口", "X-ray exit": "X線出口",
    "storage (free slot)": "保管場（空き枠）", "storage (flight cart)": "保管場（便別台車）", "ULD build-up station": "ULD組み付け場",
    "Inspection / belt conveyor": "検査場／ベルトコンベア", "Cage-cart storage": "カゴ車保管場", "X-ray screening": "X線検査", "ULD room": "ULD室",
    "truck": "トラック", "West hall": "西棟", "X-ray hall": "X線棟", "South hall (ULD build-up)": "南棟（ULD組み付け）",
    "wall ": "壁 ", "cart {cid}": "台車{cid}", "InspectionBelt": "検査ベルト", "RollerInfeed": "ローラー投入口", "XrayTunnel": "X線トンネル",
    "ULD build-up\nstation": "ULD組み付け場", "parking": "待機位置",
    "pick-up (cart centre)": "持ち上げ位置（台車中心）", "drop-off (cart centre)": "降ろし位置（台車中心）",
    "pick-up: cart {c} at {s}": "持ち上げ: 台車{c}（{s}）", "\nalign error {a} / {b} mm, {d}\u00b0": "\n位置合わせ誤差 {a} / {b} mm, {d}\u00b0",
    "drop-off: {s}\nplacement error {e} mm": "降ろし: {s}\n置き位置誤差 {e} mm", "smallest gap to {o}: {g} cm": "{o}との最小間隔: {g} cm",
    "turn in place{n}\n\u2300{d} m": "その場旋回{n}\n直径 {d} m", " x{n}": " \u00d7{n}",
    "TriOrb centre (measured)": "TriOrb中心（測定）", "lift-dolly centre": "リフト台車の中心", "planned route (routes.py)": "計画経路（routes.py）",
    "swept footprint (cart / dolly)": "掃引範囲（カゴ車／台車）", "pick-up": "持ち上げ", "drop-off": "降ろし", "target position": "目標位置",
    "smallest gap to an obstacle": "障害物との最小間隔",
    "sim/hitch (sim only)": "sim/hitch（シム専用）", "staff (simulated)": "作業員（模擬）", "time from mission start [s]": "ミッション開始からの時間 [s]",
    "Under-cart design": "台車下潜り込み案", "Front-fork design": "前フォーク案",
    "A-method train, measured in simulation": "A方式（シミュレーション測定値）",
    "{d} m  (+0.10 m margin: {x} m)": "{d} m（余裕0.10 m込み {x} m）",
    "turn about the TriOrb centre, {a}\u00b0 with cart {c}": "TriOrb中心まわりに{a}\u00b0旋回（台車{c}を牽引）",
    "Under-cart design: 1.49 m": "台車下潜り込み案: 1.49 m", "Front-fork design: 2.22 m": "前フォーク案: 2.22 m",
    "A-method train, measured (R1): {r} m from the TriOrb's rear to the far edge of the cart": "A方式 測定値（R1）: TriOrb後端から台車の奥端まで {r} m",
    "start": "開始", "stop": "停止",
}


def _(s):
    return JA.get(s, s) if LANG == "ja" else s


def set_lang(lang):
    global LANG, PHASE_NAMES, SPOT_NAMES
    LANG = lang
    PHASE_NAMES = {k: _(v) for k, v in PHASE_NAMES.items()}
    SPOT_NAMES = {k: _(v) for k, v in SPOT_NAMES.items()}
    if lang == "ja":
        from matplotlib import font_manager
        for f in ("/mnt/c/Windows/Fonts/BIZ-UDGothicR.ttc", "C:/Windows/Fonts/BIZ-UDGothicR.ttc"):
            if os.path.exists(f):
                font_manager.fontManager.addfont(f)
                matplotlib.rcParams["font.family"] = font_manager.FontProperties(fname=f).get_name()
                break
        matplotlib.rcParams["axes.unicode_minus"] = False

# ---- geometry (same values as the simulator models) --------------------------------------
TRIORB_SIDE = 0.494
TRIORB_R = TRIORB_SIDE / math.sqrt(3)       # circumradius of the triangular body (0.285 m)
DOLLY = (0.850, 0.548)
CART = (L.CART_L, L.CART_W)                 # 1.000 x 0.800 m
DOCK = 0.875                                # TriOrb centre -> dolly / cart centre

# ---- colours: dataviz reference palette, slots 1..5 (validated adjacent order, light) ------
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"]
INK, INK2, GRID, BASE = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
WALL, EQUIP, CARTF, CARTE = "#c9c9c9", "#dedede", "#f6f6f6", "#a8a8a8"
PLAN_LINE = "#333333"
CLEAR_C = "#9b315f"
PHASE_NAMES = {1: "R1 Feed transport", 2: "R4 Empty-cart return", 3: "R2 Post-inspection transport",
               4: "R3 ULD supply", 5: "R4 Empty-cart return"}
PHASE_SHORT = {1: "R1", 2: "R4", 3: "R2", 4: "R3", 5: "R4"}
SPOT_NAMES = {"unload_1": "unloading area", "unload_2": "unloading area", "infeed": "belt-conveyor infeed",
              "xray_exit": "X-ray exit", "storage": "storage (free slot)", "storage_k7": "storage (flight cart)",
              "uld": "ULD build-up station"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rect(cx, cy, yaw, lx, ly):
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = lx / 2, ly / 2
    return np.array([[cx + c * a - s * b, cy + s * a + c * b] for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))])


def seg_point_dist(P, A, B):
    """Distances from points P (n,2) to segments A->B (m,2): (n,m)."""
    AB = B - A
    AP = P[:, None, :] - A[None, :, :]
    ab2 = np.maximum((AB ** 2).sum(-1), 1e-12)
    t = np.clip((AP * AB[None]).sum(-1) / ab2[None], 0.0, 1.0)
    C = A[None] + t[..., None] * AB[None]
    D = P[:, None, :] - C
    return np.hypot(D[..., 0], D[..., 1])


class Obstacles:
    """Static colliders + cage carts (minus the cart the train is handling) as edge lists."""

    def __init__(self, plan, carts, exclude=()):
        polys, names = [], []
        for c in plan["colliders"]:
            polys.append(np.array(c["poly"], dtype=float))
            parts = [q for q in c["path"].split("/") if q not in ("col", "Colliders")]
            names.append((_("wall ") if "/Warehouse/" in c["path"] else "") + _(parts[-1]))
        for cid, v in carts.items():
            if cid in exclude:
                continue
            polys.append(rect(v[0], v[1], v[3], *CART))
            names.append(_("cart {cid}").format(cid=cid))
        self.names = names
        self.V = np.concatenate(polys)                     # (4N, 2)
        self.A = self.V
        self.B = np.concatenate([np.roll(p, -1, axis=0) for p in polys])
        self.N = len(polys)

    def clearance(self, train_polys, robot_xy):
        """Min distance from the train (polys + TriOrb disc) to each obstacle: (N,)."""
        TV = np.concatenate(train_polys)
        TA, TB = TV, np.concatenate([np.roll(p, -1, axis=0) for p in train_polys])
        d1 = seg_point_dist(TV, self.A, self.B).reshape(len(TV), self.N, 4).min(axis=(0, 2))
        d2 = seg_point_dist(self.V, TA, TB).min(axis=1).reshape(self.N, 4).min(axis=1)
        if robot_xy is None:                       # the TriOrb outline is already one of the polygons
            return np.minimum(d1, d2)
        d3 = seg_point_dist(np.array([robot_xy]), self.A, self.B).reshape(self.N, 4).min(axis=1) - TRIORB_R
        return np.minimum(np.minimum(d1, d2), d3)


# ---- loading ----------------------------------------------------------------------------
def load_rows(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))

    def col(name):
        return np.array([float(r[name]) if r[name] not in ("", "None") else np.nan for r in rows])

    T = {k: col(c) for k, c in (("t", "t_sim"), ("x", "x"), ("y", "y"), ("yaw", "yaw_deg"), ("vx", "vx"), ("vy", "vy"),
                                ("vw", "vw"), ("dx", "dolly_x"), ("dy", "dolly_y"), ("dyaw", "dolly_yaw_deg"),
                                ("hang", "hitch_angle_deg"), ("lift_h", "lift_h"),
                                ("scan", "scan_min"), ("phase", "phase_no"), ("step_i", "step_i"))}
    T["step"] = np.array([r["step"] for r in rows])
    T["attached"] = np.array([r["attached_cart"] if r["attached_cart"] not in ("", "None") else "" for r in rows])
    T["lift_state"] = np.array([r["lift_state"] for r in rows])
    T["v"] = np.hypot(T["vx"], T["vy"])
    return T


def load_events(path):
    evs = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            d = r["detail"]
            if d[:1] in ("{", "["):
                try:
                    d = json.loads(d)
                except ValueError:
                    pass
            evs.append(dict(t=float(r["t_sim"]) if r["t_sim"] else np.nan, wall=float(r["t"]), phase=int(r["phase_no"]),
                            step=int(r["step_i"]), ev=r["event"], d=d))
    return evs


# ---- planned route (replay of routes.STEPS, as scripts/check_routes.py does) ---------------
def replay_plan(carts0):
    carts = {k: list(v[:4]) for k, v in carts0.items()}
    x, y, th = R.HOME[0], R.HOME[1], math.radians(R.HOME[2])
    carried, phase = None, 0
    legs, pts = {}, defaultdict(list)

    def nearest(spot):
        sx, sy = R.SPOTS[spot]
        return min(carts, key=lambda k: math.hypot(carts[k][0] - sx, carts[k][1] - sy))

    pts[0].append((x, y))
    for i, st in enumerate(R.STEPS):
        kind = st[0]
        if kind == "say" and st[1].startswith("["):
            phase += 1
            pts[phase].append((x, y))
        if kind in ("tow", "move"):
            legs[i] = dict(kind=kind, p0=(x, y), p1=(st[1], st[2]), th=th, carried=carried)
            x, y = st[1], st[2]
            pts[phase].append((x, y))
            if carried:
                carts[carried][0], carts[carried][1] = x + math.cos(th) * DOCK, y + math.sin(th) * DOCK
        elif kind == "spin":
            legs[i] = dict(kind=kind, p0=(x, y), p1=(x, y), th_from=th, th_to=math.radians(st[1]), carried=carried)
            th = math.radians(st[1])
            if carried:
                carts[carried][3] = th
        elif kind == "dock":
            k = nearest(st[1])
            cx, cy = carts[k][:2]
            tx, ty = cx - math.cos(th) * DOCK, cy - math.sin(th) * DOCK
            legs[i] = dict(kind=kind, p0=(x, y), p1=(tx, ty), th=th, carried=None, cart=k)
            x, y = tx, ty
            pts[phase].append((x, y))
        elif kind == "lift":
            dxx, dyy = x + math.cos(th) * DOCK, y + math.sin(th) * DOCK
            carried = min(carts, key=lambda k: math.hypot(carts[k][0] - dxx, carts[k][1] - dyy))
        elif kind == "lower":
            carried = None
    return legs, pts


# ---- plan drawing -----------------------------------------------------------------------
def draw_plan(ax, plan, carts, highlight=None, labels=True, label_size=7, clip=None):
    for name, (x0, y0, x1, y1), fc in ((_("Inspection / belt conveyor"), L.ZONE_INSPECTION, "#e9f0f7"),
                                        (_("Cage-cart storage"), L.ZONE_STORAGE, "#f0efe9"),
                                        (_("X-ray screening"), L.ZONE_XRAY, "#e9f0f7"),
                                        (_("ULD room"), L.ZONE_ULD_ROOM, "#f1ece6")):
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=fc, ec="none", zorder=0.5))
        if labels:
            ax.text(x0 + 0.25, y1 - 0.25, name, ha="left", va="top", fontsize=label_size, color=INK2, zorder=1.6)
    for (x0, y0, x1, y1) in L.ENTRANCES:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#dcefe0", ec="none", zorder=0.6))
    for (x0, y0, x1, y1) in L.TRUCKS:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#eef2f5", ec="#9aa8b3", lw=0.6, zorder=0.7))
        if labels:
            ax.text((x0 + x1) / 2, (y0 + y1) / 2, _("truck"), ha="center", va="center", fontsize=label_size - 1, color=INK2)
    for (x0, y0, x1, y1) in L.ULDS:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#eceff1", ec="#9aa8b3", lw=0.6, zorder=0.7))
    for c in plan["colliders"]:
        fc = WALL if "/Warehouse/" in c["path"] else EQUIP
        ax.add_patch(Polygon(np.array(c["poly"]), closed=True, fc=fc, ec="none", zorder=1))
    for cid, (cx, cy, cz, cyaw) in carts.items():
        hl = highlight.get(cid) if highlight else None
        ax.add_patch(Polygon(rect(cx, cy, cyaw, *CART), closed=True, fc=hl or CARTF, ec=CARTE if not hl else INK,
                             lw=0.5 if not hl else 0.8, alpha=1.0 if not hl else 0.55, zorder=1.2 if not hl else 1.3))
    if labels:
        for name, (x0, y0, x1, y1) in ((_("West hall"), L.BLOCK_A), (_("X-ray hall"), L.BLOCK_B), (_("South hall (ULD build-up)"), L.BLOCK_CD)):
            if clip and y0 < clip[2]:
                x0, y0, name = max(x0, clip[0]), clip[2], name.split(" (")[0].split("（")[0]
            ax.text(x0 + 0.5, y0 + 0.35, name, ha="left", va="bottom", fontsize=label_size, color=INK2, zorder=1.6)


def draw_train(ax, x, y, yaw, dx, dy, dyaw, loaded, color, alpha=0.25, lw=0.8, z=3):
    ax.add_patch(Circle((x, y), TRIORB_R, fc=color, ec=color, alpha=alpha, lw=lw, zorder=z))
    ax.add_patch(Polygon(rect(dx, dy, dyaw, *DOLLY), closed=True, fc=color, ec=color, alpha=alpha * 0.6, lw=lw, zorder=z))
    if loaded:
        ax.add_patch(Polygon(rect(dx, dy, dyaw, *CART), closed=True, fc="none", ec=color, lw=lw, zorder=z + 0.1))


def arrows_along(ax, xs, ys, color, every=4.0):
    d = np.hypot(np.diff(xs), np.diff(ys))
    s = np.concatenate([[0], np.cumsum(d)])
    if s[-1] < 1.0:
        return
    for target in np.arange(every / 2, s[-1] - 0.3, every):
        i = int(np.searchsorted(s, target))
        j = min(len(xs) - 1, i + 3)
        if math.hypot(xs[j] - xs[i], ys[j] - ys[i]) < 0.05:
            continue
        ax.annotate("", xy=(xs[j], ys[j]), xytext=(xs[i], ys[i]),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=1.2, mutation_scale=11, shrinkA=0, shrinkB=0), zorder=4)


def scale_bar(ax, x0, y0, length=5.0):
    ax.plot([x0, x0 + length], [y0, y0], color=INK, lw=1.6, solid_capstyle="butt", zorder=6)
    ax.text(x0 + length / 2, y0 + 0.15, f"{length:.0f} m", ha="center", va="bottom", fontsize=7, color=INK, zorder=6)


class Placer:
    """Keeps track of occupied rectangles (data units) so labels avoid each other and the paths."""

    def __init__(self, x0, x1, y0, y1, fig_w_in, xs, ys):
        self.x0, self.x1, self.y0, self.y1 = x0, x1, y0, y1
        self.m_per_in = (x1 - x0) / fig_w_in
        self.boxes = []
        self.xs, self.ys = xs, ys

    def size(self, text, pt):
        lines = text.split("\n")
        w = (max(sum(1.0 if ord(ch) > 0x2E80 else 0.55 for ch in ln) for ln in lines) * pt / 72 + 0.14) * self.m_per_in
        h = (len(lines) * pt * 1.35 / 72 + 0.12) * self.m_per_in
        return w, h

    def score(self, box):
        bx0, by0, bx1, by1 = box
        s = 0.0
        if bx0 < self.x0 or bx1 > self.x1 or by0 < self.y0 or by1 > self.y1:
            s += 1000.0
        for (ox0, oy0, ox1, oy1) in self.boxes:
            s += 100.0 * max(0.0, min(bx1, ox1) - max(bx0, ox0)) * max(0.0, min(by1, oy1) - max(by0, oy0))
        s += 0.05 * float(np.sum((self.xs >= bx0) & (self.xs <= bx1) & (self.ys >= by0) & (self.ys <= by1)))
        return s

    def add(self, box):
        self.boxes.append(box)

    def pick(self, cands):
        """cands: list of (box, payload, bias) -> payload of the best box (registered)."""
        best = min(cands, key=lambda c: self.score(c[0]) + c[2])
        self.add(best[0])
        return best[1]

    def callout(self, ax, xy, text, size=7, color=INK):
        w, h = self.size(text, size)
        off = 16 / 72 * self.m_per_in
        xc, yc = (self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2
        px, py = (1 if xy[0] < xc else -1), (1 if xy[1] < yc else -1)
        cands = []
        for sx in (1, -1):
            for sy in (1, -1):
                ax_, ay_ = xy[0] + sx * off, xy[1] + sy * off
                box = (ax_ if sx > 0 else ax_ - w, ay_ if sy > 0 else ay_ - h, ax_ + w if sx > 0 else ax_, ay_ + h if sy > 0 else ay_)
                cands.append((box, (sx, sy), -2.0 if (sx, sy) == (px, py) else 0.0))
        sx, sy = self.pick(cands)
        ax.annotate(text, xy=xy, xytext=(sx * 16, sy * 16), textcoords="offset points", fontsize=size, color=color,
                    ha="left" if sx > 0 else "right", va="bottom" if sy > 0 else "top",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=GRID), arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7), zorder=7)

    def label_around(self, ax, cx, cy, r, text, size=6.5, color=INK2):
        w, h = self.size(text, size)
        g = 0.15
        cands = [((cx - w / 2, cy + r + g, cx + w / 2, cy + r + g + h), ("center", "bottom", cx, cy + r + g), 0.0),
                 ((cx - w / 2, cy - r - g - h, cx + w / 2, cy - r - g), ("center", "top", cx, cy - r - g), 0.0),
                 ((cx + r + g, cy - h / 2, cx + r + g + w, cy + h / 2), ("left", "center", cx + r + g, cy), 0.5),
                 ((cx - r - g - w, cy - h / 2, cx - r - g, cy + h / 2), ("right", "center", cx - r - g, cy), 0.5)]
        ha, va, tx, ty = self.pick(cands)
        ax.text(tx, ty, text, ha=ha, va=va, fontsize=size, color=color, zorder=6,
                bbox=dict(boxstyle="square,pad=0.15", fc="white", ec="none", alpha=0.8))

    def corner_box(self, w_in, h_in, corner, pad_in=0.08):
        w, h, p = w_in * self.m_per_in, h_in * self.m_per_in, pad_in * self.m_per_in
        if corner == "upper right":
            return (self.x1 - p - w, self.y1 - p - h, self.x1 - p, self.y1 - p)
        if corner == "upper left":
            return (self.x0 + p, self.y1 - p - h, self.x0 + p + w, self.y1 - p)
        if corner == "lower right":
            return (self.x1 - p - w, self.y0 + p, self.x1 - p, self.y0 + p + h)
        return (self.x0 + p, self.y0 + p, self.x0 + p + w, self.y0 + p + h)


# ---- analysis ---------------------------------------------------------------------------
def analyse(T, evs, carts0, carts_end, info, plan):
    t0 = next(e["t"] for e in evs if e["ev"] == "mission:start")
    t_end = next((e["t"] for e in evs if e["ev"] == "mission:end"), T["t"][-1])
    ph_start = {}
    for e in evs:
        if e["phase"] >= 1 and e["phase"] not in ph_start and not np.isnan(e["t"]):
            ph_start[e["phase"]] = e["t"]
    phases = sorted(ph_start)
    bounds = {k: (ph_start[k], ph_start.get(k + 1, t_end)) for k in phases}
    carts_at = {}
    cur = {k: list(v[:4]) for k, v in carts0.items()}
    for k in phases:
        carts_at[k] = {c: list(v) for c, v in cur.items()}
        for e in evs:
            if e["phase"] == k and e["ev"] == "drop":
                cur[str(e["d"]["cart"])] = list(e["d"]["cart_pose"])
    legs, plan_pts = replay_plan(carts0)
    out = dict(t0=t0, t_end=t_end, total_s=t_end - t0, phases=[], run_info=info)
    done_name = {"api:set_pos": "api:set_pos:done", "api:set_path": "api:set_path:done",
                 "api:align_pos": "api:align_pos:done", "api:run_lifter": "api:run_lifter:done"}
    prev_drop_spot = None
    for k in phases:
        ta, tb = bounds[k]
        m = (T["t"] >= ta) & (T["t"] < tb)
        idx = np.where(m)[0]
        xs, ys = T["x"][m], T["y"][m]
        dist = float(np.sum(np.hypot(np.diff(xs), np.diff(ys))))
        loaded = T["attached"][m] != ""
        pe = [e for e in evs if e["phase"] == k]
        api = []
        for j, e in enumerate(pe):
            if e["ev"] in done_name or e["ev"] in ("api:wakeup", "sim:hitch", "staff", "api:run_vel:swing"):
                t_done = None
                dn = done_name.get(e["ev"], e["ev"] + ":done")
                for e2 in pe[j + 1:]:
                    if e2["ev"] == dn:
                        t_done = e2["t"]
                        break
                if e["ev"] == "staff":
                    t_done = e["t"] + float(e["d"]["seconds"])
                api.append(dict(t=e["t"] - t0, t_done=(t_done - t0) if t_done else None, name=e["ev"], d=e["d"]))
        pick = next((e["d"] for e in pe if e["ev"] == "pick"), None)
        drop = next((e["d"] for e in pe if e["ev"] == "drop"), None)
        t_pick = next((e["t"] for e in pe if e["ev"] == "pick"), None)
        t_drop = next((e["t"] for e in pe if e["ev"] == "drop"), None)
        dock_ev = next((e for e in pe if e["ev"] == "step:dock"), None)
        pick_spot = dock_ev["d"][0] if dock_ev else prev_drop_spot
        # designed cycle (report 18/11 p.9): go to cart -> align under it -> lift -> travel -> lower
        names = [a["name"] + (":" + a["d"] if a["name"] == "api:run_lifter" else "") for a in api]
        i_al = names.index("api:align_pos") if "api:align_pos" in names else -1
        i_up = names.index("api:run_lifter:up") if "api:run_lifter:up" in names else -1
        i_dn = names.index("api:run_lifter:down") if "api:run_lifter:down" in names else -1
        docked_at_start = i_up == 0 or (i_al < 0 and i_up >= 0 and not any(n in ("api:set_pos", "api:set_path") for n in names[:i_up]))
        goto = any(n in ("api:set_pos", "api:set_path") for n in names[:i_al]) if i_al >= 0 else False
        travel = any(n in ("api:set_pos", "api:set_path") for n in names[i_up + 1:i_dn]) if i_up >= 0 and i_dn > i_up else False
        travel_path = any(n == "api:set_path" for n in names[i_up + 1:i_dn]) if i_up >= 0 and i_dn > i_up else False
        if docked_at_start:
            cycle_ok = i_up >= 0 and i_dn > i_up and travel
        else:
            cycle_ok = i_al >= 0 and i_up > i_al and i_dn > i_up and goto and travel
        # line-up room: robot pose when align_pos was issued vs the target cart
        lineup = None
        e_al = next((e for e in pe if e["ev"] == "api:align_pos"), None)
        if e_al is not None:
            i0 = int(np.argmin(np.abs(T["t"] - e_al["t"])))
            cid = str(e_al["d"]["cart"])
            cx, cy = carts_at[k][cid][:2]
            dcc = math.hypot(cx - T["x"][i0], cy - T["y"][i0])
            lineup = dict(robot=[float(T["x"][i0]), float(T["y"][i0]), float(T["yaw"][i0])], cart=cid, cart_xy=[cx, cy],
                          centre_dist=dcc, room=dcc + CART[0] / 2 + TRIORB_R, t=e_al["t"] - t0,
                          t_done=next((e["t"] - t0 for e in pe if e["ev"] == "api:align_pos:done"), None))
        # clearance of the whole train to walls, equipment and the other carts
        obs = Obstacles(plan, carts_at[k], exclude={str(pick["cart"])} if pick else set())
        clear = np.full(len(idx), np.nan)
        for j, i in enumerate(idx):
            if np.isnan(T["dx"][i]):
                continue
            polys = [rect(T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]), *DOLLY)]
            if T["attached"][i]:
                polys.append(rect(T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]), *CART))
            clear[j] = obs.clearance(polys, (T["x"][i], T["y"][i])).min()
        j_min = int(np.nanargmin(clear))
        i_min = idx[j_min]
        polys = [rect(T["dx"][i_min], T["dy"][i_min], math.radians(T["dyaw"][i_min]), *DOLLY)]
        if T["attached"][i_min]:
            polys.append(rect(T["dx"][i_min], T["dy"][i_min], math.radians(T["dyaw"][i_min]), *CART))
        obs_min = obs.names[int(np.argmin(obs.clearance(polys, (T["x"][i_min], T["y"][i_min]))))]
        # spins (turn in place): swept radius about the TriOrb centre and clearance while turning
        spins = []
        for si in sorted(set(T["step_i"][m][T["step"][m] == "spin"].astype(int))):
            mm = m & (T["step_i"] == si) & (T["step"] == "spin")
            cx, cy = float(np.nanmean(T["x"][mm])), float(np.nanmean(T["y"][mm]))
            rad = TRIORB_R
            for i in np.where(mm)[0]:
                if np.isnan(T["dx"][i]):
                    continue
                pts = [rect(T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]), *DOLLY)]
                if T["attached"][i]:
                    pts.append(rect(T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]), *CART))
                for p in pts:
                    rad = max(rad, float(np.max(np.hypot(p[:, 0] - cx, p[:, 1] - cy))))
            jj = np.isin(idx, np.where(mm)[0])
            spins.append(dict(step_i=int(si), x=cx, y=cy, radius=rad, loaded=bool(T["attached"][mm][0]),
                              yaw_from=float(T["yaw"][mm][0]), yaw_to=float(T["yaw"][mm][-1]),
                              clearance=float(np.nanmin(clear[jj])) if np.any(~np.isnan(clear[jj])) else None,
                              t=float(T["t"][mm][0] - t0), dur=float(T["t"][mm][-1] - T["t"][mm][0])))
        # cross-track error on straight legs (tow / move) vs the planned leg
        xt_loaded, xt_empty = 0.0, 0.0
        for si, leg in legs.items():
            if leg["kind"] not in ("tow", "move"):
                continue
            mm = m & (T["step_i"] == si)
            if not np.any(mm):
                continue
            (x0, y0), (x1, y1) = leg["p0"], leg["p1"]
            ll = math.hypot(x1 - x0, y1 - y0)
            if ll < 0.3:
                continue
            ux, uy = (x1 - x0) / ll, (y1 - y0) / ll
            lat = np.abs(-(T["x"][mm] - x0) * uy + (T["y"][mm] - y0) * ux)
            along = (T["x"][mm] - x0) * ux + (T["y"][mm] - y0) * uy
            lat = lat[(along > 0.2) & (along < ll - 0.2)]
            if lat.size:
                if leg["carried"]:
                    xt_loaded = max(xt_loaded, float(lat.max()))
                else:
                    xt_empty = max(xt_empty, float(lat.max()))
        # timing breakdown
        t_al = e_al["t"] if e_al else None
        t_al_done = next((e["t"] for e in pe if e["ev"] == "api:align_pos:done"), None)
        t_up = next((e["t"] for e in pe if e["ev"] == "api:run_lifter" and e["d"] == "up"), None)
        t_up_done = next((e["t"] for e in pe if e["ev"] == "api:run_lifter:done" and e["d"] == "up"), None)
        t_dn = next((e["t"] for e in pe if e["ev"] == "api:run_lifter" and e["d"] == "down"), None)
        t_dn_done = next((e["t"] for e in pe if e["ev"] == "api:run_lifter:done" and e["d"] == "down"), None)
        staff_s = next((float(e["d"]["seconds"]) for e in pe if e["ev"] == "staff"), 0.0)
        timing = None
        if all(v is not None for v in (t_up, t_up_done, t_dn, t_dn_done)):
            after = tb - t_dn_done
            timing = dict(go_to=(t_al - ta) if t_al else 0.0, align=(t_al_done - t_al) if t_al and t_al_done else 0.0,
                          lift=t_up_done - t_up, travel=t_dn - t_up_done, lower=t_dn_done - t_dn,
                          pull_out_return=after - staff_s, staff=staff_s)
        out["phases"].append(dict(
            no=k, label=PHASE_SHORT[k], name=PHASE_NAMES[k], t_start=ta - t0, t_end=tb - t0, duration=tb - ta, dist=dist,
            vmax=float(np.nanmax(T["v"][m])) if idx.size else None,
            vmax_loaded=float(np.nanmax(T["v"][m][loaded])) if np.any(loaded) else None,
            vmax_empty=float(np.nanmax(T["v"][m][~loaded])) if np.any(~loaded) else None,
            dist_loaded=float(np.sum(np.hypot(np.diff(xs), np.diff(ys))[loaded[1:]])) if np.any(loaded) else 0.0,
            pick=pick, drop=drop, pick_spot=pick_spot, t_pick=(t_pick - t0) if t_pick else None, t_drop=(t_drop - t0) if t_drop else None,
            api=api, cycle_ok=bool(cycle_ok),
            cycle_detail=dict(goto=goto, align=i_al >= 0, lift=i_up >= 0 and (i_up > i_al or docked_at_start), travel=travel,
                              travel_set_path=travel_path, lower=i_dn > i_up, docked_at_start=bool(docked_at_start)),
            lineup=lineup, spins=spins, cross_track_loaded=xt_loaded, cross_track_empty=xt_empty,
            clearance_min=float(clear[j_min]), clearance_xy=[float(T["x"][i_min]), float(T["y"][i_min])], clearance_obstacle=obs_min,
            clearance_moving=float(np.nanmin(clear[np.isin(T["step"][m], ["tow", "move", "spin"])])) if np.any(np.isin(T["step"][m], ["tow", "move", "spin"])) else None,
            timing=timing, n_hitch=sum(1 for a in api if a["name"] == "sim:hitch"),
            n_swing=sum(1 for a in api if a["name"] == "api:run_vel:swing"),
            lift_h=pick.get("lift_h") if pick else None))
        out["phases"][-1]["_clear"] = clear
        if drop:
            prev_drop_spot = drop["spot"]
    handled = {str(e["d"]["cart"]) for e in evs if e["ev"] == "pick"}
    moved = [(math.hypot(carts_end[c][0] - v[0], carts_end[c][1] - v[1]), c) for c, v in carts0.items()
             if c not in handled and c in carts_end]
    out["other_cart_max_mm"] = 1000 * max(moved)[0] if moved else 0.0
    out["other_cart_count"] = len(moved)
    out["vmax"] = float(np.nanmax(T["v"]))
    out["dist_total"] = float(sum(p["dist"] for p in out["phases"]))
    out["train"] = dict(triorb_r=TRIORB_R, dock=DOCK, dolly=DOLLY, cart=CART,
                        length_docked=TRIORB_R + max(DOCK + CART[0] / 2, DOCK + DOLLY[0] / 2),
                        width=max(CART[1], DOLLY[1], 2 * TRIORB_R),
                        spin_radius_geom=max(math.hypot(DOCK + CART[0] / 2, CART[1] / 2), math.hypot(DOCK + DOLLY[0] / 2, DOLLY[1] / 2)),
                        spin_radius_midpoint=max(math.hypot(DOCK / 2 + CART[0] / 2, CART[1] / 2), DOCK / 2 + TRIORB_R))
    out["carts_at"] = carts_at
    out["plan_pts"] = {k: v for k, v in plan_pts.items()}
    out["legs"] = legs
    return out


# ---- figures ----------------------------------------------------------------------------
def fig_overview(T, A, plan, carts0, out):
    x0, x1 = -1.5, L.BLOCK_CD[2] + 2.5
    y0, y1 = 11.0, 50.5                      # crop: ULD room (north) and the empty south end are left out
    W = 6.4
    H = W * (y1 - y0) / (x1 - x0)
    fig, ax = plt.subplots(figsize=(W, H))
    draw_plan(ax, plan, carts0, labels=True, label_size=6.5, clip=(x0, x1, y0, y1))
    t0 = A["t0"]
    for p in A["phases"]:
        k = p["no"]
        m = (T["t"] >= p["t_start"] + t0) & (T["t"] < p["t_end"] + t0)
        ax.plot(T["x"][m], T["y"][m], color=SERIES[k - 1], lw=1.8, solid_capstyle="round", zorder=3)
        arrows_along(ax, T["x"][m], T["y"][m], SERIES[k - 1], every=7.0)
        if p["pick"]:
            cx, cy = p["pick"]["cart_pose"][:2]
            ax.plot(cx, cy, marker="o", ms=4.5, mfc="white", mec=SERIES[k - 1], mew=1.4, zorder=5)
        if p["drop"]:
            cx, cy = p["drop"]["cart_pose"][:2]
            ax.plot(cx, cy, marker="s", ms=4.5, mfc=SERIES[k - 1], mec="white", mew=0.8, zorder=5)
        i0 = np.where(m)[0][0] if np.any(m) else None
        if i0 is not None:
            bx, by = T["x"][i0], T["y"][i0]
            off = {1: (-1.7, 0.0), 2: (1.6, 0.3), 3: (0.0, 1.7), 4: (1.7, -0.6), 5: (-1.7, 0.0)}[k]
            ax.text(bx + off[0], by + off[1], str(k), ha="center", va="center", fontsize=7.5, color="white", weight="bold",
                    bbox=dict(boxstyle="circle,pad=0.25", fc=SERIES[k - 1], ec="none"), zorder=6)
    ux, uy = R.SPOTS["uld"]
    ub = min(L.ULDS, key=lambda b: math.hypot((b[0] + b[2]) / 2 - ux, (b[1] + b[3]) / 2 - uy))
    ax.text((ub[0] + ub[2]) / 2, ub[3] + 0.2, _("ULD build-up\nstation"), ha="center", va="bottom", fontsize=6.5, color=INK2, zorder=1.6)
    hx, hy = R.HOME[:2]
    ax.plot(hx, hy, marker="^", ms=6, color=INK, zorder=5)
    ax.text(hx, hy - 0.5, _("parking"), ha="center", va="top", fontsize=6.5, color=INK)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.axis("off")
    scale_bar(ax, 17.0, 12.5, 10.0)
    h = [Line2D([0], [0], color=SERIES[p["no"] - 1], lw=2.5, label=f"{p['no']}  {p['name']}") for p in A["phases"]]
    h += [Line2D([0], [0], marker="o", ls="none", mfc="white", mec=INK, label=_("pick-up (cart centre)")),
          Line2D([0], [0], marker="s", ls="none", color=INK, label=_("drop-off (cart centre)"))]
    ax.legend(handles=h, loc="lower left", bbox_to_anchor=(0.01, 0.01), fontsize=7, frameon=True, framealpha=0.95, edgecolor=GRID)
    fig.subplots_adjust(0, 0, 1, 1)
    fig.savefig(os.path.join(out, "00_overview.png"), dpi=200)
    plt.close(fig)


def fig_phase(T, A, plan, p, out):
    k, color = p["no"], SERIES[p["no"] - 1]
    t0 = A["t0"]
    m = (T["t"] >= p["t_start"] + t0) & (T["t"] < p["t_end"] + t0)
    idx = np.where(m)[0]
    xs, ys = T["x"][m], T["y"][m]
    dxs, dys = T["dx"][m][~np.isnan(T["dx"][m])], T["dy"][m][~np.isnan(T["dy"][m])]
    allx = np.concatenate([xs, dxs])
    ally = np.concatenate([ys, dys])
    pad = 2.6
    x0, x1 = allx.min() - pad, allx.max() + pad
    y0, y1 = ally.min() - pad, ally.max() + pad
    W, H = 7.6, 5.1
    if (x1 - x0) / (y1 - y0) > W / H:
        cy = (y0 + y1) / 2
        hh = (x1 - x0) * H / W / 2
        y0, y1 = cy - hh, cy + hh
    else:
        cx = (x0 + x1) / 2
        hw = (y1 - y0) * W / H / 2
        x0, x1 = cx - hw, cx + hw
    fig, ax = plt.subplots(figsize=(W, H))
    carts = A["carts_at"][k]
    hl = {}
    if p["pick"]:
        hl[str(p["pick"]["cart"])] = color
    draw_plan(ax, plan, carts, highlight=hl, labels=True, label_size=7)
    # swept footprint (cart when loaded, dolly when empty): every 0.25 m of travel or 10 deg of turn
    s_last, yaw_last = -1.0, None
    s = 0.0
    for j, i in enumerate(idx):
        if j:
            s += math.hypot(T["x"][i] - T["x"][idx[j - 1]], T["y"][i] - T["y"][idx[j - 1]])
        turned = yaw_last is not None and abs(wrap(math.radians(T["dyaw"][i] - yaw_last))) > math.radians(10)
        if (s - s_last < 0.25 and not turned) or np.isnan(T["dx"][i]):
            continue
        s_last, yaw_last = s, T["dyaw"][i]
        if T["attached"][i]:
            ax.add_patch(Polygon(rect(T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]), *CART), closed=True,
                                 fc=color, ec="none", alpha=0.07, zorder=2))
        else:
            ax.add_patch(Polygon(rect(T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]), *DOLLY), closed=True,
                                 fc=color, ec="none", alpha=0.05, zorder=2))
    pp = np.array(A["plan_pts"].get(k, []))
    if len(pp) > 1:
        ax.plot(pp[:, 0], pp[:, 1], color=PLAN_LINE, lw=1.0, ls=(0, (1.5, 2.5)), zorder=2.5)
    ax.plot(T["dx"][m], T["dy"][m], color=color, lw=0.9, ls=(0, (4, 2)), alpha=0.75, zorder=2.8)
    ax.plot(xs, ys, color=color, lw=2.2, solid_capstyle="round", zorder=3)
    arrows_along(ax, xs, ys, color, every=4.0)
    if idx.size:
        i_s, i_e = idx[0], idx[-1]
        for i, a in ((i_s, 0.18), (i_e, 0.35)):
            if not np.isnan(T["dx"][i]):
                draw_train(ax, T["x"][i], T["y"][i], math.radians(T["yaw"][i]), T["dx"][i], T["dy"][i],
                           math.radians(T["dyaw"][i]), bool(T["attached"][i]), color, alpha=a, lw=0.8)
    if p["t_pick"] is not None:
        i = int(np.argmin(np.abs(T["t"] - (p["t_pick"] + t0))))
        draw_train(ax, T["x"][i], T["y"][i], math.radians(T["yaw"][i]), T["dx"][i], T["dy"][i], math.radians(T["dyaw"][i]),
                   True, color, alpha=0.35, lw=0.9)
    # spin circles, clustered for labelling
    clusters = []
    for sp in p["spins"]:
        ax.add_patch(Circle((sp["x"], sp["y"]), sp["radius"], fc="none", ec=color, lw=0.9, ls=(0, (3, 3)), zorder=2.6))
        for c in clusters:
            if math.hypot(c["x"] - sp["x"], c["y"] - sp["y"]) < 1.2:
                c["n"] += 1
                c["r"] = max(c["r"], sp["radius"])
                break
        else:
            clusters.append(dict(x=sp["x"], y=sp["y"], n=1, r=sp["radius"]))
    # label placement: anchors first, then legend corner, scale bar, callouts, spin labels
    pl = Placer(x0, x1, y0, y1, W, np.concatenate([xs, dxs]), np.concatenate([ys, dys]))
    anchors = []
    if p["pick"]:
        anchors.append(("pick", tuple(p["pick"]["cart_pose"][:2])))
    if p["drop"]:
        anchors.append(("drop", tuple(p["drop"]["cart_pose"][:2])))
    anchors.append(("gap", tuple(p["clearance_xy"])))
    for _kind, (ax_, ay_) in anchors:
        pl.add((ax_ - 0.5, ay_ - 0.5, ax_ + 0.5, ay_ + 0.5))
    for c in clusters:
        pl.add((c["x"] - c["r"], c["y"] - c["r"], c["x"] + c["r"], c["y"] + c["r"]))
    corners = ["upper right", "upper left", "lower right", "lower left"]
    leg_loc = pl.pick([(pl.corner_box(2.15, 1.25, c), c, 0.0) for c in corners])
    sb_lo = pl.pick([(pl.corner_box(1.0, 0.3, c), c, 0.0) for c in ("lower left", "lower right")])
    sb_x = x0 + 0.5 if sb_lo == "lower left" else x1 - 5.5
    scale_bar(ax, sb_x, y0 + 0.5, 5.0)
    for kind, (cx, cy) in anchors:
        if kind == "pick":
            ax.plot(cx, cy, marker="o", ms=6, mfc="white", mec=color, mew=1.6, zorder=5)
            off = p["pick"].get("dolly_cart_offset") or {}
            txt = _("pick-up: cart {c} at {s}").format(c=p['pick']['cart'], s=SPOT_NAMES.get(p['pick_spot'], p['pick_spot']))
            if off:
                txt += _("\nalign error {a} / {b} mm, {d}\u00b0").format(a=f"{abs(off['lon_mm']):.0f}", b=f"{abs(off['lat_mm']):.0f}", d=f"{abs(off['yaw_deg']):.1f}")
            pl.callout(ax, (cx, cy), txt)
        elif kind == "drop":
            ax.plot(cx, cy, marker="s", ms=6, mfc=color, mec="white", mew=0.8, zorder=5)
            tx, ty = p["drop"]["target"]
            ax.plot(tx, ty, marker="+", ms=9, color=INK, mew=1.0, zorder=5)
            pl.callout(ax, (cx, cy), _("drop-off: {s}\nplacement error {e} mm").format(s=SPOT_NAMES.get(p['drop']['spot'], p['drop']['spot']), e=f"{p['drop']['error_mm']:.0f}"))
        else:
            ax.plot(cx, cy, marker="x", ms=7, color=CLEAR_C, mew=1.4, zorder=5)
            pl.callout(ax, (cx, cy), _("smallest gap to {o}: {g} cm").format(o=p['clearance_obstacle'], g=f"{100 * p['clearance_min']:.0f}"), size=6.5, color=CLEAR_C)
    for c in clusters:
        pl.label_around(ax, c["x"], c["y"], c["r"], _("turn in place{n}\n\u2300{d} m").format(n=_(" x{n}").format(n=c['n']) if c['n'] > 1 else '', d=f"{2 * c['r']:.1f}"))
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.axis("off")
    h = [Line2D([0], [0], color=color, lw=2.2, label=_("TriOrb centre (measured)")),
         Line2D([0], [0], color=color, lw=0.9, ls=(0, (4, 2)), label=_("lift-dolly centre")),
         Line2D([0], [0], color=PLAN_LINE, lw=1.0, ls=(0, (1.5, 2.5)), label=_("planned route (routes.py)")),
         Patch(fc=color, alpha=0.12, label=_("swept footprint (cart / dolly)")),
         Line2D([0], [0], marker="o", ls="none", mfc="white", mec=color, mew=1.6, label=_("pick-up")),
         Line2D([0], [0], marker="s", ls="none", color=color, label=_("drop-off")),
         Line2D([0], [0], marker="+", ls="none", color=INK, label=_("target position")),
         Line2D([0], [0], marker="x", ls="none", color=CLEAR_C, label=_("smallest gap to an obstacle"))]
    ax.legend(handles=h, loc=leg_loc, fontsize=6.5, frameon=True, framealpha=0.95, edgecolor=GRID)
    fig.subplots_adjust(0, 0, 1, 1)
    fig.savefig(os.path.join(out, f"{k:02d}_{p['label']}.png"), dpi=200)
    plt.close(fig)


def fig_timeline(A, out):
    rows = [("api:wakeup", "/drive/wakeup"), ("api:set_pos", "/srv/drive/set_pos"), ("api:align_pos", "/drive/align_pos"),
            ("api:run_lifter", "/drive/run_lifter"), ("api:set_path", "/action/drive/set_path"),
            ("sim:hitch", _("sim/hitch (sim only)")), ("staff", _("staff (simulated)"))]
    yi = {n: i for i, (n, _) in enumerate(rows)}
    fig, ax = plt.subplots(figsize=(12.0, 3.6))
    tmax = A["total_s"]
    for p in A["phases"]:
        c = SERIES[p["no"] - 1]
        ax.axvspan(p["t_start"], p["t_end"], color=c, alpha=0.06, lw=0)
        ax.text((p["t_start"] + p["t_end"]) / 2, -0.55, f"{p['no']}  {p['label']}", ha="center", va="bottom", fontsize=8, color=INK, weight="bold")
        for a in p["api"]:
            if a["name"] not in yi:
                continue
            y = yi[a["name"]]
            if a["t_done"] is not None and a["t_done"] > a["t"]:
                ax.add_patch(Rectangle((a["t"], y - 0.32), a["t_done"] - a["t"], 0.64, fc=c, ec="none", zorder=3))
            else:
                ax.plot(a["t"], y, marker="|", ms=12, color=c, mew=2.0, zorder=3)
    p1 = A["phases"][0]
    labels = [("api:wakeup", "1"), ("api:set_pos", "2"), ("api:align_pos", "3"), ("api:run_lifter", "4"), ("api:set_path", "5"), ("api:run_lifter", "6")]
    for name, num in labels:
        cand = [a for a in p1["api"] if a["name"] == name]
        if name == "api:run_lifter":
            cand = [a for a in cand if a["d"] == ("up" if num == "4" else "down")]
        if name == "api:set_pos":
            cand = cand[:1]
        if name == "api:set_path":
            cand = [a for a in cand if p1["t_pick"] is not None and a["t"] > p1["t_pick"]][:1]
        if cand:
            a = cand[0]
            ax.text(a["t"], yi[name] + 0.42, num, ha="center", va="bottom", fontsize=7, color="white", weight="bold",
                    bbox=dict(boxstyle="circle,pad=0.2", fc=INK, ec="none"), zorder=6)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[1] for r in rows], fontsize=8)
    ax.set_ylim(-0.7, len(rows) - 0.4)
    ax.invert_yaxis()
    ax.set_xlim(0, tmax)
    ax.set_xlabel(_("time from mission start [s]"), fontsize=8, color=INK2)
    ax.tick_params(axis="x", labelsize=8, colors=INK2)
    ax.tick_params(axis="y", length=0)
    for sp in ("top", "right", "left"):
        ax.spines[sp].set_visible(False)
    ax.spines["bottom"].set_color(BASE)
    ax.grid(axis="x", color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    fig.subplots_adjust(left=0.17, right=0.99, top=0.97, bottom=0.17)
    fig.savefig(os.path.join(out, "06_api_timeline.png"), dpi=200)
    plt.close(fig)


def fig_turning(T, A, out):
    """Design circle (under-cart, 1.48 m) next to the measured swept circle of the A-method train."""
    sp = None
    for p in A["phases"]:
        for s in p["spins"]:
            if s["loaded"]:
                sp = (p, s)
                break
        if sp:
            break
    fig, axes = plt.subplots(1, 3, figsize=(10.5, 4.0))
    frames = [(_("Under-cart design"), 1.48, None), (_("Front-fork design"), 2.75, None),
              (_("A-method train, measured in simulation"), None, sp)]
    for ax, (title, d, meas) in zip(axes, frames):
        ax.add_patch(Rectangle((-1.5, -1.5), 3.0, 3.0, fc="#f4f4f4", ec="#c4d3d9", lw=0.8))
        ax.text(-1.5, -1.62, "3 \u00d7 3 m", ha="left", va="top", fontsize=7, color=INK2)
        if d is not None:
            r = d / 2
            ax.add_patch(Circle((0, 0), r - 0.10, fc="none", ec="#c4d3d9", lw=0.8))
            ax.add_patch(Circle((0, 0), r, fc="none", ec="#316889" if d > 2 else "#087b78", lw=1.6))
            ax.add_patch(Rectangle((-0.5, -0.4), 1.0, 0.8, fc="#cfe3d8", ec="#5c8a74", lw=0.8))
            if d < 2:
                ax.add_patch(Rectangle((-0.4, -0.25), 0.8, 0.5, fc="#2b6a8e", ec="none"))
            else:
                ax.add_patch(Rectangle((-1.25, -0.25), 0.5, 0.5, fc="#2b6a8e", ec="none"))
                for yy in (-0.15, 0.15):
                    ax.add_patch(Rectangle((-0.75, yy - 0.03), 0.7, 0.06, fc="#d99a4e", ec="none"))
            ax.text(0, 1.75, f"{d:.2f} m", ha="center", va="bottom", fontsize=13, weight="bold", color="#182a38")
        elif meas:
            p, s = meas
            color = SERIES[p["no"] - 1]
            t0 = A["t0"]
            mm = (T["step_i"] == s["step_i"]) & (T["step"] == "spin") & (T["t"] >= p["t_start"] + t0) & (T["t"] < p["t_end"] + t0)
            ii = np.where(mm)[0]
            pick = np.linspace(0, len(ii) - 1, min(9, len(ii))).astype(int) if len(ii) else []
            for j, i in enumerate(ii[pick]):
                a = 0.35 if j in (0, len(pick) - 1) else 0.10
                draw_train(ax, T["x"][i] - s["x"], T["y"][i] - s["y"], math.radians(T["yaw"][i]), T["dx"][i] - s["x"], T["dy"][i] - s["y"],
                           math.radians(T["dyaw"][i]), bool(T["attached"][i]), color, alpha=a, lw=0.6)
            ax.add_patch(Circle((0, 0), s["radius"], fc="none", ec=color, lw=1.6))
            ax.add_patch(Circle((0, 0), s["radius"] + 0.10, fc="none", ec="#c4d3d9", lw=0.8))
            ax.plot(0, 0, marker="o", ms=3, color=INK)
            ax.text(0, 1.75, _("{d} m  (+0.10 m margin: {x} m)").format(d=f"{2 * s['radius']:.2f}", x=f"{2 * s['radius'] + 0.2:.2f}"), ha="center", va="bottom", fontsize=11, weight="bold", color="#182a38")
            ax.text(0, -1.95, _("turn about the TriOrb centre, {a}\u00b0 with cart {c}").format(a=f"{abs(wrap(math.radians(s['yaw_to'] - s['yaw_from']))) * 180 / math.pi:.0f}", c=p['pick']['cart']),
                    ha="center", va="top", fontsize=7, color=INK2)
        ax.set_title(title, fontsize=8.5, color="#12394a", pad=4)
        ax.set_xlim(-2.1, 2.1)
        ax.set_ylim(-2.3, 2.3)
        ax.set_aspect("equal")
        ax.axis("off")
    fig.subplots_adjust(left=0.01, right=0.99, top=0.9, bottom=0.02, wspace=0.05)
    fig.savefig(os.path.join(out, "07_turning.png"), dpi=200)
    plt.close(fig)
    return sp[1] if sp else None


def fig_lineup(T, A, out):
    """Room needed in front of the cart to line up and slide under: design values vs measured."""
    p = A["phases"][0]
    lu = p["lineup"]
    fig, axes = plt.subplots(2, 1, figsize=(10.5, 3.9))
    ax = axes[0]
    for x_off, (name, total, kind) in ((0.0, (_("Under-cart design: 1.49 m"), 1.49, "under")), (3.2, (_("Front-fork design: 2.22 m"), 2.22, "fork"))):
        ax.text(x_off, 0.75, name, fontsize=8.5, color="#12394a", weight="bold", ha="left", va="bottom")
        if kind == "under":
            ax.add_patch(Rectangle((x_off, -0.3), 0.8, 0.5, fc="#2b6a8e", ec="none"))
            ax.add_patch(Rectangle((x_off + 0.49, -0.4), 1.0, 0.8, fc="#cfe3d8", ec="#5c8a74", lw=0.8, alpha=0.9))
            ax.add_patch(Rectangle((x_off + 0.59, -0.25), 0.8, 0.5, fc="#bcd5ea", ec="#2b6a8e", lw=0.8))
        else:
            ax.add_patch(Rectangle((x_off, -0.25), 0.5, 0.5, fc="#2b6a8e", ec="none"))
            ax.add_patch(Rectangle((x_off + 0.6, -0.25), 0.5, 0.5, fc="#bcd5ea", ec="#2b6a8e", lw=0.8))
            for yy in (-0.15, 0.15):
                ax.add_patch(Rectangle((x_off + 0.6, yy - 0.03), 1.2, 0.06, fc="#d99a4e", ec="none"))
            ax.add_patch(Rectangle((x_off + 1.22, -0.4), 1.0, 0.8, fc="#cfe3d8", ec="#5c8a74", lw=0.8, alpha=0.9))
        ax.annotate("", xy=(x_off + total, -0.62), xytext=(x_off, -0.62), arrowprops=dict(arrowstyle="|-|", color=INK, lw=1.0, mutation_scale=4))
        ax.text(x_off + total / 2, -0.7, f"{total:.2f} m", ha="center", va="top", fontsize=8, color=INK)
    ax.set_xlim(-0.2, 7.0)
    ax.set_ylim(-1.1, 1.1)
    ax.set_aspect("equal")
    ax.axis("off")
    ax = axes[1]
    color = SERIES[0]
    if lu:
        t0 = A["t0"]
        i0 = int(np.argmin(np.abs(T["t"] - (lu["t"] + t0))))
        i1 = int(np.argmin(np.abs(T["t"] - ((lu["t_done"] or lu["t"]) + t0))))
        x_r, y_r, yaw_r = T["x"][i0], T["y"][i0], math.radians(T["yaw"][i0])
        c, s_ = math.cos(yaw_r), math.sin(yaw_r)

        def loc(x, y):
            dx, dy = x - x_r, y - y_r
            return c * dx + s_ * dy, -s_ * dx + c * dy

        cx, cy = lu["cart_xy"]
        lcx, lcy = loc(cx, cy)
        ax.text(-TRIORB_R, 0.75, _("A-method train, measured (R1): {r} m from the TriOrb's rear to the far edge of the cart").format(r=f"{lu['room']:.2f}"),
                fontsize=8.5, color="#12394a", weight="bold", ha="left", va="bottom")
        cyaw = A["carts_at"][1][lu["cart"]][3] - yaw_r
        ax.add_patch(Polygon(rect(lcx, lcy, cyaw, *CART), closed=True, fc="#cfe3d8", ec="#5c8a74", lw=0.8, alpha=0.9))
        for i, a, lab in ((i0, 0.9, _("start")), (i1, 0.45, _("stop"))):
            rx, ry = loc(T["x"][i], T["y"][i])
            ddx, ddy = loc(T["dx"][i], T["dy"][i])
            draw_train(ax, rx, ry, math.radians(T["yaw"][i]) - yaw_r, ddx, ddy, math.radians(T["dyaw"][i]) - yaw_r, False, color, alpha=a * 0.4, lw=0.8)
            ax.text(rx, -0.45, lab, ha="center", va="top", fontsize=7, color=INK2)
        x_far = lcx + CART[0] / 2
        ax.annotate("", xy=(x_far, -0.72), xytext=(-TRIORB_R, -0.72), arrowprops=dict(arrowstyle="|-|", color=INK, lw=1.0, mutation_scale=4))
        ax.text((x_far - TRIORB_R) / 2, -0.8, f"{lu['room']:.2f} m", ha="center", va="top", fontsize=8, color=INK)
        ax.set_xlim(-0.2 - TRIORB_R, 7.0 - TRIORB_R)
    ax.set_ylim(-1.2, 1.1)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.subplots_adjust(left=0.01, right=0.99, top=0.98, bottom=0.02, hspace=0.05)
    fig.savefig(os.path.join(out, "08_lineup.png"), dpi=200)
    plt.close(fig)


def write_series(T, A, out):
    t0 = A["t0"]
    m = (T["t"] >= t0) & (T["t"] <= A["t_end"])
    t = T["t"][m] - t0
    v = T["v"][m]
    clear_all = np.full(len(T["t"]), np.nan)
    for p in A["phases"]:
        mm = (T["t"] >= p["t_start"] + t0) & (T["t"] < p["t_end"] + t0)
        clear_all[mm] = p["_clear"]
    cl = clear_all[m]
    tb = np.arange(0, math.ceil(t.max()) + 1, 1.0)
    ib = np.clip(np.searchsorted(tb, t, side="right") - 1, 0, len(tb) - 1)
    vmax = np.full(len(tb), np.nan)
    cmin = np.full(len(tb), np.nan)
    for i in range(len(tb)):
        sel = ib == i
        if np.any(sel):
            vmax[i] = np.nanmax(v[sel])
            cmin[i] = np.nanmin(cl[sel]) if np.any(~np.isnan(cl[sel])) else np.nan
    json.dump(dict(t=[float(x) for x in tb], speed=[None if np.isnan(x) else round(float(x), 3) for x in vmax],
                   clearance=[None if np.isnan(x) else round(float(x), 3) for x in cmin],
                   phases=[dict(no=p["no"], label=p["label"], name=p["name"], t_start=p["t_start"], t_end=p["t_end"]) for p in A["phases"]]),
              open(os.path.join(out, "series.json"), "w"), indent=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log_dir")
    ap.add_argument("--out", default=None)
    ap.add_argument("--lang", default="en", choices=["en", "ja"])
    a = ap.parse_args()
    set_lang(a.lang)
    if a.out is None:
        a.out = os.path.join(ROOT, "docs", "images", "flow_check" + ("_ja" if a.lang == "ja" else ""))
    os.makedirs(a.out, exist_ok=True)
    T = load_rows(os.path.join(a.log_dir, "trajectory.csv"))
    evs = load_events(os.path.join(a.log_dir, "events.csv"))
    carts0 = json.load(open(os.path.join(a.log_dir, "carts_start.json")))
    carts_end = json.load(open(os.path.join(a.log_dir, "carts_end.json"))) if os.path.exists(os.path.join(a.log_dir, "carts_end.json")) else carts0
    info = json.load(open(os.path.join(a.log_dir, "run_info.json")))
    plan = json.load(open(os.path.join(ROOT, "usd", "plan_colliders.json")))
    A = analyse(T, evs, carts0, carts_end, info, plan)
    fig_overview(T, A, plan, {k: v[:4] for k, v in carts0.items()}, a.out)
    for p in A["phases"]:
        fig_phase(T, A, plan, p, a.out)
    fig_timeline(A, a.out)
    A["spin_example"] = fig_turning(T, A, a.out)
    fig_lineup(T, A, a.out)
    write_series(T, A, a.out)
    for p in A["phases"]:
        p.pop("_clear")
    A.pop("carts_at")
    A.pop("plan_pts")
    A.pop("legs")
    A["log_dir"] = os.path.abspath(a.log_dir)
    json.dump(A, open(os.path.join(a.out, "metrics.json"), "w"), indent=1,
              default=lambda o: float(o) if isinstance(o, (np.floating, np.integer)) else str(o))
    for p in A["phases"]:
        print(f"{p['no']} {p['name']:30} {p['duration']:6.1f} s {p['dist']:6.2f} m  vmax {p['vmax']:.2f}  cycle_ok={p['cycle_ok']} "
              f"drop={p['drop']['error_mm'] if p['drop'] else None} mm  spins={[round(2 * s['radius'], 2) for s in p['spins']]} "
              f"xt(loaded/empty)={1000 * p['cross_track_loaded']:.0f}/{1000 * p['cross_track_empty']:.0f} mm  "
              f"clear={p['clearance_min']:.3f} m ({p['clearance_obstacle']})  lineup={p['lineup']['room'] if p['lineup'] else None}  pick_spot={p['pick_spot']}")
    print(f"total {A['total_s']:.0f} s, {A['dist_total']:.1f} m, vmax {A['vmax']:.2f} m/s, other carts max {A['other_cart_max_mm']:.0f} mm")
    print("train:", A["train"])


if __name__ == "__main__":
    main()
