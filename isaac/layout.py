"""Warehouse layout (airport cargo warehouse, schematic) in metres.

Source: a floor-plan image.
The plan has no scale bar, so the scale was estimated from known object sizes:
ULD footprint (~3.2 x 2.4 m), truck width (~2.4 m) and the 1.20 m gap between
cage-cart rows given in the design.  Result: 0.11 m per image pixel.
World frame: x = right on the plan, y = up on the plan, origin = bottom-left
corner of the plan (image pixel (290, 590)).  All values below are metres.
"""

S = 0.11  # m / px
PX0, PY0 = 290, 590


def P(px, py):
    return ((px - PX0) * S, (PY0 - py) * S)


def R(px0, py0, px1, py1):
    """image rectangle -> (xmin, ymin, xmax, ymax) in metres"""
    x0, y1 = P(px0, py0)
    x1, y0 = P(px1, py1)
    return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


WALL_H = 9.0       # eaves height of the hall
WALL_T = 0.25

# --- building blocks (dark grey on the plan) -------------------------------
BLOCK_A = R(290, 50, 479, 370)     # west hall: conveyor/inspection, storage
BLOCK_B = R(479, 133, 675, 286)    # north-east hall: X-ray screening
# Site check (2026-12-20): the south wall of the west hall is in line with the south wall of
# the X-ray hall, and the trucks stay outside (they back up to shutters in that wall).
BLOCK_A = (BLOCK_A[0], BLOCK_B[1], BLOCK_A[2], BLOCK_A[3])
BLOCK_CD = R(547, 286, 675, 590)   # south-east hall: ULD build-up / aircraft side

# --- painted floor zones (light grey on the plan) ---------------------------
# Site check (2026-12-20): the inspection area (belt + infeed) sits further south than drawn
INSPECTION_DY = -3.0
STORAGE_DY = 0.6           # cart rows kept clear of the (moved) south wall and its columns


def _dy(r, dy):
    return (r[0], r[1] + dy, r[2], r[3] + dy)


ZONE_INSPECTION = _dy(R(292, 52, 326, 181), INSPECTION_DY)     # conveyor belt / inspection area
ZONE_ULD_ROOM = R(355, 52, 477, 131)       # ULD room (north)
ZONE_STORAGE = _dy(R(292, 210, 477, 283), STORAGE_DY)       # cage-cart storage
ZONE_XRAY = R(514, 132, 631, 156)

# --- green entrance areas ---------------------------------------------------
ENTRANCES = [
    R(317, 274, 358, 283),   # loading point from truck bay into storage
    R(480, 153, 492, 200),   # A -> B door
    R(484, 279, 509, 285),   # B south doors
    R(518, 279, 543, 285),
    R(660, 455, 672, 572),   # aircraft side loading strip (east)
    R(549, 490, 557, 540),   # west door of south hall
]

# --- equipment --------------------------------------------------------------
CONVEYOR_BELT = _dy(R(304, 57, 321, 162), INSPECTION_DY)       # inspection belt conveyor (dashed blue)
XRAY_MACHINE = R(559, 134, 587, 156)
XRAY_IN = R(519, 138, 555, 153)
XRAY_OUT = R(590, 138, 627, 153)
ULD_DECK_V = R(564, 490, 580, 583)         # roller deck (solid light blue, L-shape)
ULD_DECK_H = R(580, 508, 655, 520)

ULDS = [  # (xmin, ymin, xmax, ymax)
    R(368, 58, 396, 80), R(368, 90, 396, 112),
    R(489, 239, 512, 269), R(485, 234, 508, 264),
    R(622, 477, 650, 500), R(622, 528, 650, 550),
]
ULDS_OUTSIDE = [R(685, 446, 707, 474), R(685, 487, 707, 515)]
TUG_OUTSIDE = R(685, 528, 707, 582)
# trucks parked outside, rear 0.35 m from the south wall of the west hall
TRUCKS = []
for _t in (R(355, 306, 377, 360), R(387, 306, 409, 360)):
    _len = _t[3] - _t[1]
    TRUCKS.append((_t[0], BLOCK_A[1] - 0.35 - _len, _t[2], BLOCK_A[1] - 0.35))

# --- cage carts -------------------------------------------------------------
# Tall brown mesh cage as in the site photos, 1000 x 800 x 1700 mm.  The low cage in the
# dolly CAD is only a stand-in ("assumed, pending a measured drawing") and is not used.
# Under the floor nothing is measured yet, so it follows what the dolly CAD needs: runners 150 mm and floor
# 170 mm above the ground, casters far enough out (y 350 mm) for the 622 mm wide path of the dolly casters.
CART_L, CART_W, CART_H = 1.000, 0.800, 1.700
CART_BASE_Z = 0.150       # underside of the support runners
CART_FLOOR_T = 0.040      # runners + deck: cargo stands at 0.190 m
CASTER_R = 0.050
CASTER_X, CASTER_Y = 0.400, 0.350

# storage rows: 4 rows x 11 carts (plan rows at py 220/239/258/277)
STORAGE_CARTS = []
for row_py in (220, 239, 258, 277):
    for k in range(11):
        px = 378 + k * 9.6
        x, y = P(px, row_py + 3)
        STORAGE_CARTS.append((x, y + STORAGE_DY, 1.5708))   # long side across the row
# one slot of the first row is kept free: R2 brings the screened cart there
STORAGE_FREE_SLOT = (P(378 + 8 * 9.6, 223)[0], P(378, 223)[1] + STORAGE_DY, 1.5708)
STORAGE_CARTS = [c for c in STORAGE_CARTS if abs(c[0] - STORAGE_FREE_SLOT[0]) > 0.1 or abs(c[1] - STORAGE_FREE_SLOT[1]) > 0.1]
# west column 2 x 6
for col_px in (295, 304):
    for k in range(6):
        x, y = P(col_px, 232 + k * 9.5)
        STORAGE_CARTS.append((x + 0.15, y + STORAGE_DY, 1.5708))

# carts parked at the end of the inspection belt (drawn on the plan)
BELT_END_CARTS = [(8.2, 47.5, 0.0), (8.2, 48.5, 0.0)]   # empty carts waiting behind the infeed (clear of the drive corridor)
ROLLER_INFEED = (3.55, 47.7 + INSPECTION_DY)                            # x start, y centre (runs along +x)

# --- A-method demo (R1 feed transport) --------------------------------------
# Loaded cart just unloaded through the truck door; TriOrb comes from the north,
# pushes the lift dolly under it, lifts it and tows it to the belt infeed.
PICKUP_CART = (7.0, 34.6, -1.5708)          # x, y, yaw (yaw = insertion axis); in front of truck door 0
UNLOAD_SPOT_2 = (5.0, 34.6, -1.5708)        # second unloading spot (empty carts are returned here)
DROP_STATION = (4.8, 46.3 + INSPECTION_DY)                  # cart drop box in front of the roller infeed
TRIORB_HOME = (5.0, 37.6, 1.5708)          # x, y, yaw: parked in the storage aisle
# full flow: R2 picks screened cargo at the X-ray exit, R3 brings a
# storage cart to the ULD build-up station in the south hall
XRAY_EXIT_CART = (38.3, 47.4, 0.0)          # screened-cargo cart at the end of the X-ray out-feed
ULD_STATION = (35.0, 14.5, 1.5708)          # cart stand next to the ULDs being built up

# Light positions (ceiling), every ~8 m over the halls
def ceiling_light_grid():
    pts = []
    for (x0, y0, x1, y1) in (BLOCK_A, BLOCK_B, BLOCK_CD):
        nx = max(1, int((x1 - x0) / 8))
        ny = max(1, int((y1 - y0) / 8))
        for i in range(nx):
            for j in range(ny):
                pts.append((x0 + (i + 0.5) * (x1 - x0) / nx, y0 + (j + 0.5) * (y1 - y0) / ny))
    return pts
