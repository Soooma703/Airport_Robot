"""Full export flow for one TriOrb that tows the unpowered lift dolly.

Pure Python (no ROS) so that scripts/check_routes.py can sweep the same steps before anything drives.

The TriOrb drives in front and the dolly follows on a free pin, so there are only two kinds of motion:
  * "tow"  : pull forward along straight legs joined by rounded corners.  The points are positions of the
             dolly (= cart) centre line; the last one is where the dolly centre stops.
  * "back" : push the dolly straight back onto a cart ("dock") or with a cart into a spot ("place").
There is no turning on the spot and no sideways motion of the train.
Rules used for the route: pull with load wherever the spot can be driven through; push only where the spot
is closed on the far side, always in a straight line, and after a straight pull that lines the dolly up.
Spots are cage-cart centres and must match isaac/layout.py.
"""
import math

SPOTS = {
    "unload_1": (7.0, 34.6, 90.0),       # unloading area, in front of truck door 0 (loaded cart from the truck)
    "unload_2": (5.0, 34.6, 90.0),       # unloading area, second spot (empty carts come back here)
    "infeed": (4.8, 43.3, 180.0),        # belt-conveyor infeed (staff move parcels to the roller conveyor)
    "xray_exit": (38.3, 47.4, 180.0),    # end of the X-ray out-feed (screened cargo)
    "storage": (18.128, 40.97, 90.0),    # free slot in the first storage row
    "storage_k7": (17.072, 40.97, 90.0),  # loaded storage cart for the next flight (R3)
    "uld": (35.0, 14.5, -90.0),          # ULD build-up station (south hall)
}                                        # last value: heading of the train while it is at the spot
HOME = (5.0, 37.6, 90.0)                 # TriOrb centre; the dolly stands behind it (south)
Y_MAIN = 44.0                            # east-west corridor A -> door -> B

STEPS = [
    ("say", "[R1] feed transport: unloading area -> belt-conveyor infeed"),
    ("wake",),
    ("tow", [(5.0, 37.5), (7.0, 39.7), (7.0, 41.4)]),
    ("dock", "unload_1"),
    ("lift",),
    ("tow", [(7.0, 43.3), (4.8, 43.3)]),
    ("lower", "infeed"),
    ("cargo", "infeed", False, "staff move the parcels onto the roller conveyor"),

    ("say", "[R4] empty-cart return: infeed -> unloading area"),
    ("lift",),
    ("tow", [(2.9, 43.3), (2.9, 37.0), (7.0, 37.0), (7.0, 39.6)]),
    ("place", "unload_1"),
    ("lower", "unload_1"),

    ("say", "[R2] post-inspection transport: X-ray exit -> storage"),
    ("tow", [(7.0, Y_MAIN), (36.6, Y_MAIN), (36.6, 47.4), (34.2, 47.4)]),
    ("dock", "xray_exit"),
    ("lift",),
    ("tow", [(36.9, 47.4), (33.5, Y_MAIN), (18.128, Y_MAIN), (18.128, 46.2)]),
    ("place", "storage"),
    ("lower", "storage"),

    ("say", "[R3] ULD supply: storage -> ULD build-up station"),
    ("tow", [(18.128, 43.2), (17.072, 44.9), (17.072, 46.1)]),
    ("dock", "storage_k7"),
    ("lift",),
    ("tow", [(17.072, Y_MAIN), (35.0, Y_MAIN), (35.0, 14.5)]),
    ("lower", "uld"),
    ("cargo", "uld", False, "staff load the parcels into the ULD"),

    ("say", "[R4] empty-cart return: ULD station -> unloading area"),
    ("lift",),
    ("tow", [(35.0, 13.2), (32.0, 13.2), (32.0, Y_MAIN), (8.1, Y_MAIN), (8.1, 37.3), (5.0, 37.3), (5.0, 39.8)]),
    ("place", "unload_2"),
    ("lower", "unload_2"),
    ("tow", [(5.0, HOME[1] - 0.875)]),
]


def spot_pose(name):
    x, y, deg = SPOTS[name]
    return x, y, math.radians(deg)


# speeds (m/s): straight empty / straight with a cart / in curves / pushing back
V_EMPTY, V_LOADED, V_CURVE, V_BACK = 0.50, 0.40, 0.25, 0.20


# entering a cart: the dolly's rear end is still 8 cm in front of the cart; 40 mm play per side in the design
DOCK_GATE = dict(gate=1.03, room=0.028, corner=0.39)
# pushing a cart into a row or a spot: checked 1.1 m before the end; 148 mm to the neighbouring cart
PLACE_GATE = dict(gate=1.10, room=0.045, corner=0.52)


def make_leg(step, dolly, loaded, target=None):
    """Follower for a "tow", "dock" or "place" step.  dolly = pose where the leg starts (x, y, phi)."""
    import importlib
    T = importlib.import_module((__package__ + ".tow_planner") if __package__ else "tow_planner")
    if step[0] == "tow":
        return T.Follower(T.plan_tow(dolly, step[1]), v_max=V_LOADED if loaded else V_EMPTY, v_curve=V_CURVE)
    return T.PushBack(dolly, target or spot_pose(step[1]), v_max=V_BACK, **(DOCK_GATE if step[0] == "dock" else PLACE_GATE))
