"""Procedural visual models (merged meshes) for the airport cargo warehouse.

All builders return a MeshAccumulator in the object's local frame
(origin on the floor at the object's centre, +z up).
"""

from __future__ import annotations

import math
import random

import numpy as np

import layout as L
from meshkit import MeshAccumulator, rotz

# ----------------------------------------------------------------------------
# TriOrb BASE (494 x 494 mm, three omni-ball wheels).  Body is not modified.
# ----------------------------------------------------------------------------
TRIORB_SIDE = 0.494
TRIORB_H = 0.20            # body height (assumed; not in the public spec)
TRIORB_BALL_R = 0.075
HITCH_X = 0.30             # tow-bar pin, ahead of the body centre (bracket on top plate)
LIDAR_Z = 0.27


def _truncated_triangle(circum_r: float, cut: float, n_round: int = 4):
    """CCW outline of an equilateral triangle (one corner at +x) with rounded corners."""
    pts = []
    for k in range(3):
        a = math.radians(120 * k)
        c = np.array([math.cos(a), math.sin(a)]) * (circum_r - cut)
        # round the corner with an arc of radius `cut*0.9` centred inward
        r = cut * 0.9
        for j in range(n_round + 1):
            t = a - math.radians(60) + math.radians(120) * j / n_round
            pts.append(c + r * np.array([math.cos(t), math.sin(t)]) * 1.0)
    return pts


def triorb_visual() -> MeshAccumulator:
    m = MeshAccumulator()
    R = TRIORB_SIDE / math.sqrt(3)          # circumradius of a 494 mm-side triangle
    outline = _truncated_triangle(R, 0.07)
    m.prism("triorb_body", outline, 0.035, TRIORB_H - 0.012)
    inner = _truncated_triangle(R * 0.93, 0.07)
    m.prism("triorb_top", inner, TRIORB_H - 0.012, TRIORB_H)
    # centre disc on the top plate (as in the product image)
    m.cylinder("triorb_body", (0, 0, TRIORB_H + 0.002), 0.085, 0.006, seg=32)
    # omni balls + LED markers
    for k in range(3):
        a = math.radians(120 * k)
        c = np.array([math.cos(a), math.sin(a)]) * (R - 0.10)
        m.sphere("triorb_ball", (c[0], c[1], TRIORB_BALL_R), TRIORB_BALL_R, seg=20, rings=12)
        e = np.array([math.cos(a + math.pi / 3), math.sin(a + math.pi / 3)]) * (R * 0.42)
        m.box("triorb_led", (e[0], e[1], TRIORB_H * 0.6), (0.012, 0.05, 0.03), yaw=a + math.pi / 3)
    # front arrow LED
    m.box("triorb_led", (R * 0.55, 0, TRIORB_H + 0.001), (0.05, 0.015, 0.003))
    # tow bracket (clamped on the top plate) + hitch pin
    m.box("lift_orange", (HITCH_X - 0.10, 0, TRIORB_H + 0.012), (0.24, 0.08, 0.02))
    m.cylinder("steel_dark", (HITCH_X, 0, TRIORB_H - 0.03), 0.012, 0.11)
    # safety scanner on a short mast
    m.cylinder("steel_dark", (-0.02, 0, (TRIORB_H + LIDAR_Z) / 2), 0.012, LIDAR_Z - TRIORB_H)
    m.cylinder("safety_yellow", (-0.02, 0, LIDAR_Z), 0.04, 0.06, seg=24)
    m.cylinder("screen", (-0.02, 0, LIDAR_Z + 0.01), 0.041, 0.02, seg=24, caps=False)
    # warning lamp
    m.cylinder("safety_red", (-0.12, 0.08, TRIORB_H + 0.03), 0.018, 0.05)
    return m


# ----------------------------------------------------------------------------
# Non-powered low-floor lift dolly ("A: 全輪リフト牽引式")
# local frame: origin = dolly centre on the floor, +x = away from the TriOrb
# ----------------------------------------------------------------------------
DOLLY_RAIL_Y = 0.19
DOLLY_RAIL_W = 0.09
DOLLY_RAIL_LEN = 1.10
DOLLY_RAIL_Z = (0.02, 0.08)
DOLLY_HITCH_X = -0.80          # tow-bar eye (pin on the TriOrb) in dolly frame
DOLLY_AXLE_X = +0.45           # fixed (non-swivel) wheels; the hitch-side wheels swivel
DECK_T = 0.02
DECK_W = 0.12
DECK_LEN = 1.00
DECK_TOP_LOW = 0.115           # 25 mm under the cage-cart floor (0.14 m)
LIFT_STROKE = 0.06             # deck top 0.175 m -> cart casters 35 mm off the floor


def dolly_frame_visual() -> MeshAccumulator:
    m = MeshAccumulator()
    z0, z1 = DOLLY_RAIL_Z
    for s in (-1, 1):
        y = s * DOLLY_RAIL_Y
        m.box_minmax("lift_orange", (-DOLLY_RAIL_LEN / 2, y - DOLLY_RAIL_W / 2, z0), (DOLLY_RAIL_LEN / 2, y + DOLLY_RAIL_W / 2, z1))
        # low-profile wheels inside the rails
        for x in (-0.45, 0.0, DOLLY_AXLE_X):
            m.cylinder("rubber", (x, y, 0.025), 0.025, 0.035, axis=(0, 1, 0), seg=12)
        # hydraulic/electric lift unit housing (visual)
        m.box("steel_dark", (-0.30, y, 0.06), (0.16, 0.05, 0.04))
    # hitch-side crossbar (outside the cart footprint) + tow bar
    m.box_minmax("lift_orange", (-0.62, -DOLLY_RAIL_Y - 0.045, z0), (-0.55, DOLLY_RAIL_Y + 0.045, 0.10))
    m.bar("steel", (-0.62, -0.12, 0.09), (DOLLY_HITCH_X, 0, 0.15), 0.03)
    m.bar("steel", (-0.62, 0.12, 0.09), (DOLLY_HITCH_X, 0, 0.15), 0.03)
    m.cylinder("steel_dark", (DOLLY_HITCH_X, 0, 0.15), 0.03, 0.02, seg=16)
    # battery/control box for the lift on the crossbar
    m.box("steel_dark", (-0.585, 0, 0.13), (0.06, 0.30, 0.06))
    m.box("safety_yellow", (-0.585, 0.16, 0.13), (0.065, 0.02, 0.065))
    return m


def deck_visual() -> MeshAccumulator:
    m = MeshAccumulator()
    for s in (-1, 1):
        y = s * DOLLY_RAIL_Y
        m.box("lift_orange", (0, y, -DECK_T / 2), (DECK_LEN, DECK_W, DECK_T))
        # rubber pads
        for x in (-0.40, 0.0, 0.40):
            m.box("rubber", (x, y, 0.003), (0.12, DECK_W - 0.02, 0.006))
    return m


# ----------------------------------------------------------------------------
# Cage cart (roll box pallet, brown steel frame + white plastic panels)
# local frame: x = insertion axis (1.00 m), y = 0.80 m
# ----------------------------------------------------------------------------
def cage_cart_visual(loaded: bool, seed: int = 0) -> MeshAccumulator:
    m = MeshAccumulator()
    lx, ly, h = L.CART_L / 2, L.CART_W / 2, L.CART_H
    zb = L.CART_BASE_Z
    zf = zb + L.CART_FLOOR_T
    t = 0.022
    # base frame + white floor plate
    m.box_minmax("cage_white", (-lx + 0.01, -ly + 0.01, zb + 0.02), (lx - 0.01, ly - 0.01, zf))
    for y in (-ly, ly):
        m.bar("cage_brown", (-lx, y, zb + 0.0175), (lx, y, zb + 0.0175), 0.035)
    for x in (-lx, lx):                    # end bars above the parts of the dolly that pass below
        m.bar("cage_brown", (x, -ly, zb + 0.0375), (x, ly, zb + 0.0375), 0.035)
    for y in (-0.150, 0.150):              # runners the lift rails push against
        m.box_minmax("cage_brown", (-0.36, y - 0.022, zb), (0.36, y + 0.022, zb + 0.02))
    # casters (4 swivel) with forks
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * L.CASTER_X, sy * L.CASTER_Y
            m.cylinder("rubber", (cx, cy, L.CASTER_R), L.CASTER_R, 0.030, axis=(0, 1, 0), seg=20)
            for dy in (-0.019, 0.019):
                m.box("steel", (cx, cy + dy, 0.080), (0.04, 0.004, 0.08))
            m.box("steel", (cx, cy, 0.145), (0.07, 0.06, 0.05))
    # walls: two long sides (y=+-ly) and the far end (x=+lx); x=-lx is the open gate side
    walls = [((-lx, -ly), (lx, -ly)), ((-lx, ly), (lx, ly)), ((lx, -ly), (lx, ly))]
    for (a, b) in walls:
        a, b = np.array(a), np.array(b)
        L_ = np.linalg.norm(b - a)
        n = max(2, int(L_ / 0.1))
        for i in range(n + 1):
            p = a + (b - a) * i / n
            m.bar("cage_brown", (p[0], p[1], zf), (p[0], p[1], h), t if i in (0, n) else 0.008)
        for z in np.linspace(zf + 0.05, h, 7):
            m.bar("cage_brown", (a[0], a[1], z), (b[0], b[1], z), 0.012)
        # white lattice panels on the lower half (as in the site photos)
        mid = (a + b) / 2
        d = (b - a) / L_
        yaw = math.atan2(d[1], d[0])
        nrm = np.array([-d[1], d[0]])
        pc = mid + nrm * 0.0
        m.box("cage_white", (pc[0], pc[1], zf + 0.35), (L_ - 0.06, 0.012, 0.55), yaw=yaw)
    # top rails / corner posts thicker
    for (x, y) in ((-lx, -ly), (-lx, ly), (lx, -ly), (lx, ly)):
        m.bar("cage_brown", (x, y, zb), (x, y, h + 0.02), 0.03)
    # gate strap at the open side
    m.bar("safety_yellow", (-lx, -ly, 0.9), (-lx, ly, 0.9), 0.02)
    m.bar("safety_yellow", (-lx, -ly, 1.3), (-lx, ly, 1.3), 0.02)
    if loaded:
        rnd = random.Random(seed)
        z = zf
        for layer in range(rnd.randint(2, 4)):
            hz = rnd.uniform(0.22, 0.38)
            x = -lx + 0.05
            while x < lx - 0.25:
                dx = rnd.uniform(0.25, 0.45)
                y = -ly + 0.05
                while y < ly - 0.2:
                    dy = rnd.uniform(0.2, 0.35)
                    x1, y1 = min(x + dx, lx - 0.04), min(y + dy, ly - 0.04)
                    mat = "cardboard" if rnd.random() < 0.7 else "cardboard_dark"
                    m.box_minmax(mat, (x + 0.01, y + 0.01, z), (x1 - 0.01, y1 - 0.01, z + hz - 0.01))
                    if rnd.random() < 0.6:
                        m.box("label_white", ((x + x1) / 2, y + 0.005, z + hz * 0.6), (0.09, 0.004, 0.07))
                    y = y1
                x = x + dx
            z += hz
    return m


def cage_cart_folded_visual() -> MeshAccumulator:
    """Folded cage cart standing on its casters."""
    m = MeshAccumulator()
    for x in np.linspace(-0.5, 0.5, 11):
        m.bar("cage_brown", (x, 0, 0.12), (x, 0, 1.75), 0.012)
    for z in np.linspace(0.15, 1.75, 8):
        m.bar("cage_brown", (-0.5, 0, z), (0.5, 0, z), 0.014)
    for z in (0.5, 1.0, 1.45):
        m.box("cage_white", (0, 0.02, z), (0.9, 0.012, 0.42))
    m.box_minmax("cage_brown", (-0.5, -0.12, 0.10), (0.5, 0.12, 0.14))
    for x in (-0.42, 0.42):
        for y in (-0.08, 0.08):
            m.cylinder("rubber", (x, y, 0.05), 0.05, 0.03, axis=(1, 0, 0), seg=12)
    return m


# ----------------------------------------------------------------------------
# ULD (AAY-type contoured container) on a ULD dolly
# ----------------------------------------------------------------------------
def uld_on_dolly_visual(lx: float, ly: float) -> MeshAccumulator:
    """lx: along the dolly, ly: across. Footprint taken from the plan rectangle."""
    m = MeshAccumulator()
    deck = 0.50
    # dolly frame
    m.box_minmax("dolly_white", (-lx / 2 - 0.05, -ly / 2 - 0.05, 0.30), (lx / 2 + 0.05, ly / 2 + 0.05, 0.40))
    for x in np.linspace(-lx / 2 + 0.1, lx / 2 - 0.1, int(lx / 0.45)):
        for y in (-ly / 4, ly / 4):
            m.cylinder("rubber", (x, y, 0.45), 0.05, ly / 2 - 0.15, axis=(0, 1, 0), seg=12)
    for sx in (-1, 1):
        for sy in (-1, 1):
            m.cylinder("rubber", (sx * (lx / 2 - 0.3), sy * (ly / 2 - 0.15), 0.18), 0.18, 0.12, axis=(0, 1, 0), seg=16)
    m.bar("dolly_white", (-lx / 2 - 0.05, 0, 0.35), (-lx / 2 - 0.8, 0, 0.35), 0.06)
    m.box("safety_red", (lx / 2 + 0.06, ly / 2 - 0.2, 0.42), (0.02, 0.1, 0.06))
    # contoured container: profile in (y,z), extruded along x
    H = 1.62
    W = ly
    prof = [(-W / 2, 0), (W / 2, 0), (W / 2, H * 0.62), (W / 2 - 0.45, H), (-W / 2 + 0.45, H), (-W / 2, H * 0.62)]

    def xf(pts, deck=deck):
        # pts are (u=y, v=z, w=x) -> (x, y, z)
        out = np.empty_like(pts)
        out[:, 0] = pts[:, 2]
        out[:, 1] = pts[:, 0]
        out[:, 2] = pts[:, 1] + deck
        return out

    m.prism("uld_alu", prof, -lx / 2, lx / 2, xform=xf)
    # edge rails / ribs
    for x in (-lx / 2, lx / 2):
        for i in range(len(prof)):
            a, b = prof[i], prof[(i + 1) % len(prof)]
            m.bar("steel", (x, a[0], a[1] + deck), (x, b[0], b[1] + deck), 0.04)
    m.box("uld_curtain", (lx / 2 + 0.01, 0, deck + H * 0.4), (0.01, W * 0.8, H * 0.7))
    m.box("label_white", (0, -W / 2 - 0.005, deck + H * 0.85), (1.0, 0.005, 0.14))
    return m


# ----------------------------------------------------------------------------
# Truck (small box truck), cab towards -y (shutter side)
# ----------------------------------------------------------------------------
def truck_visual(w: float, l: float) -> MeshAccumulator:
    m = MeshAccumulator()
    cab = 1.8
    box_l = l - cab - 0.1
    m.box_minmax("steel_dark", (-w / 2 + 0.2, -l / 2, 0.45), (w / 2 - 0.2, l / 2, 0.75))
    m.box_minmax("truck_white", (-w / 2, -l / 2 + cab + 0.1, 0.80), (w / 2, l / 2, 3.2))
    m.box_minmax("truck_cab", (-w / 2 + 0.05, -l / 2, 0.6), (w / 2 - 0.05, -l / 2 + cab, 2.6))
    m.box_minmax("glass", (-w / 2 + 0.2, -l / 2 - 0.01, 1.7), (w / 2 - 0.2, -l / 2 + 0.05, 2.4))
    for y in (-l / 2 + 0.9, l / 2 - 1.2, l / 2 - 0.5):
        for x in (-w / 2 + 0.25, w / 2 - 0.25):
            m.cylinder("rubber", (x, y, 0.45), 0.45, 0.3, axis=(1, 0, 0), seg=20)
    # rear door frame (facing the warehouse)
    m.box_minmax("steel", (-w / 2, l / 2 - 0.02, 0.80), (w / 2, l / 2 + 0.03, 3.2))
    m.box_minmax("steel_dark", (-w / 2 + 0.1, l / 2 + 0.03, 0.85), (w / 2 - 0.1, l / 2 + 0.04, 3.1))
    return m


# ----------------------------------------------------------------------------
# Conveyors
# ----------------------------------------------------------------------------
def belt_conveyor_visual(length: float, width: float, height: float = 0.80) -> MeshAccumulator:
    """Belt conveyor along local +y."""
    m = MeshAccumulator()
    m.box_minmax("belt", (-width / 2 + 0.05, -length / 2, height - 0.04), (width / 2 - 0.05, length / 2, height))
    for s in (-1, 1):
        m.box_minmax("conveyor_frame", (s * width / 2 - 0.05 * (s > 0), -length / 2, height - 0.15), (s * width / 2 + 0.05 * (s < 0), length / 2, height + 0.04))
    for y in np.arange(-length / 2 + 0.3, length / 2, 1.5):
        for s in (-1, 1):
            m.box("conveyor_frame", (s * (width / 2 - 0.05), y, (height - 0.15) / 2), (0.05, 0.05, height - 0.15))
        m.box("conveyor_frame", (0, y, 0.15), (width - 0.1, 0.04, 0.04))
    # end rollers
    for y in (-length / 2, length / 2):
        m.cylinder("roller", (0, y, height - 0.06), 0.06, width - 0.1, axis=(1, 0, 0), seg=14)
    # side guide rails
    for s in (-1, 1):
        m.box_minmax("safety_yellow", (s * width / 2 - 0.02, -length / 2, height + 0.04), (s * width / 2 + 0.02, length / 2, height + 0.08))
    return m


def roller_conveyor_visual(length: float, width: float, height: float = 0.75, pitch: float = 0.1, axis: str = "y") -> MeshAccumulator:
    """Gravity roller conveyor along local +y, on casters."""
    m = MeshAccumulator()
    for y in np.arange(-length / 2 + pitch / 2, length / 2, pitch):
        m.cylinder("roller", (0, y, height - 0.03), 0.025, width - 0.08, axis=(1, 0, 0), seg=10, caps=False)
    for s in (-1, 1):
        m.box_minmax("conveyor_frame", (s * width / 2 - 0.03, -length / 2, height - 0.10), (s * width / 2 + 0.03, length / 2, height))
    for y in np.arange(-length / 2 + 0.25, length / 2, 1.2):
        for s in (-1, 1):
            m.box("conveyor_frame", (s * (width / 2 - 0.05), y, (height - 0.1) / 2 + 0.08), (0.04, 0.04, height - 0.1 - 0.08))
            m.cylinder("rubber", (s * (width / 2 - 0.05), y, 0.05), 0.05, 0.03, axis=(1, 0, 0), seg=10)
        m.bar("conveyor_frame", (-width / 2 + 0.05, y, 0.15), (width / 2 - 0.05, y + 0.5, height - 0.12), 0.025)
    return m


def xray_machine_visual(lx: float, ly: float) -> MeshAccumulator:
    """X-ray screening machine; tunnel along local x."""
    m = MeshAccumulator()
    H = 2.0
    tw, th, tz = 1.10, 1.00, 0.75
    m.box_minmax("xray_body", (-lx / 2, -ly / 2, 0), (lx / 2, -tw / 2, H))
    m.box_minmax("xray_body", (-lx / 2, tw / 2, 0), (lx / 2, ly / 2, H))
    m.box_minmax("xray_body", (-lx / 2, -tw / 2, tz + th), (lx / 2, tw / 2, H))
    m.box_minmax("xray_body", (-lx / 2, -tw / 2, 0), (lx / 2, tw / 2, tz - 0.05))
    m.box_minmax("belt", (-lx / 2 - 0.01, -tw / 2 + 0.05, tz - 0.05), (lx / 2 + 0.01, tw / 2 - 0.05, tz))
    m.box_minmax("xray_blue", (-lx / 2 - 0.005, -ly / 2, H - 0.35), (lx / 2 + 0.005, ly / 2, H - 0.15))
    for x in (-lx / 2 - 0.01, lx / 2 + 0.01):
        for y in np.linspace(-tw / 2 + 0.08, tw / 2 - 0.08, 8):
            m.box("curtain_lead", (x, y, tz + th / 2), (0.006, 0.12, th - 0.02))
    # operator console
    m.box_minmax("xray_body", (-0.4, -ly / 2 - 0.8, 0), (0.4, -ly / 2 - 0.2, 0.95))
    m.box("screen", (0, -ly / 2 - 0.5, 1.25), (0.6, 0.05, 0.4))
    m.box("safety_red", (lx / 2 - 0.2, -ly / 2 - 0.01, 1.2), (0.08, 0.02, 0.08))
    m.box("safety_yellow", (-lx / 2 + 0.3, -ly / 2 - 0.01, 1.6), (0.4, 0.01, 0.12))
    return m


# ----------------------------------------------------------------------------
# Small props
# ----------------------------------------------------------------------------
def pallet_with_boxes_visual(seed: int) -> MeshAccumulator:
    m = MeshAccumulator()
    rnd = random.Random(seed)
    for x in (-0.5, 0.0, 0.5):
        m.box("pallet_wood", (x, 0, 0.06), (0.1, 1.0, 0.1))
    m.box("pallet_wood", (0, 0, 0.13), (1.1, 1.0, 0.03))
    z = 0.145
    for _ in range(rnd.randint(2, 4)):
        hz = rnd.uniform(0.25, 0.4)
        for ix in range(2):
            for iy in range(2):
                if rnd.random() < 0.85:
                    m.box("cardboard" if rnd.random() < 0.6 else "cardboard_dark",
                          (-0.27 + 0.54 * ix, -0.24 + 0.48 * iy, z + hz / 2), (0.5, 0.45, hz - 0.01))
        z += hz
    return m


def safety_post_chain_visual(p0, p1) -> MeshAccumulator:
    m = MeshAccumulator()
    p0, p1 = np.array(p0, float), np.array(p1, float)
    n = max(1, int(np.linalg.norm(p1 - p0) / 1.2))
    pts = [p0 + (p1 - p0) * i / n for i in range(n + 1)]
    for p in pts:
        m.cylinder("safety_yellow", (p[0], p[1], 0.45), 0.03, 0.9, seg=12)
        m.cylinder("steel_dark", (p[0], p[1], 0.02), 0.12, 0.04, seg=16)
    for a, b in zip(pts[:-1], pts[1:]):
        for k in range(6):
            t0, t1 = k / 6, (k + 1) / 6
            sag = lambda t: 0.8 - 0.12 * 4 * t * (1 - t)
            q0 = a + (b - a) * t0
            q1 = a + (b - a) * t1
            m.bar("safety_yellow", (q0[0], q0[1], sag(t0)), (q1[0], q1[1], sag(t1)), 0.012)
    return m


def column_visual(h: float) -> MeshAccumulator:
    m = MeshAccumulator()
    m.box("steel", (0, 0, h / 2), (0.30, 0.012, h))
    m.box("steel", (0, 0.15, h / 2), (0.30, 0.02, h))
    m.box("steel", (0, -0.15, h / 2), (0.30, 0.02, h))
    m.box("safety_yellow", (0, 0, 0.6), (0.36, 0.36, 1.2))
    return m


def shutter_visual(width: float, open_h: float, wall_h: float) -> MeshAccumulator:
    """Rolled-up shutter (drum + guides) over an opening along local x."""
    m = MeshAccumulator()
    m.cylinder("shutter", (0, 0, open_h + 0.3), 0.3, width, axis=(1, 0, 0), seg=16)
    for s in (-1, 1):
        m.box("steel_dark", (s * width / 2, 0, open_h / 2), (0.12, 0.15, open_h))
    m.box("safety_yellow", (0, 0, open_h - 0.05), (width, 0.12, 0.1))
    return m


def lamp_visual() -> MeshAccumulator:
    m = MeshAccumulator()
    m.box("steel_dark", (0, 0, 0.05), (1.2, 0.25, 0.08))
    m.box("lamp", (0, 0, 0.0), (1.1, 0.18, 0.02))
    return m
