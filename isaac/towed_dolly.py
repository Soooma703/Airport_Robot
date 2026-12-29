"""TriOrb BASE + towed lift dolly as separate bodies joined by one free yaw pin.

  * TriOrb: kinematic, follows its velocity command (that is what the drive unit does).
  * Dolly: dynamic body.  Nothing commands it: it moves only because the pin pulls or pushes it.
  * Four swivel casters: fork (free yaw, 12 mm trail) + wheel (free spin), each a dynamic body with
    friction in the bearing and on the floor.
    The CAD model has four free swivels.  Pushed backwards like that the dolly does not run straight
    reliably (scripts/test_reverse_stats.py), so the simulation holds the two rear casters straight
    (PARAM["rear_lock"]), as a directional lock on those casters would do.  Set it to 0 for the CAD state.
  * Lift: the only powered axis of the dolly.  A lifted cage is locked to the rails, so its mass is
    added to the dolly while it is carried.
Friction values are assumptions (the design has none); they are collected in PARAM.
"""
import math

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

import official_model as O
import layout as L
import triorb_body as TB
from meshkit import MeshAccumulator, add_box_collider, add_sphere_collider, make_physics_material, make_rigid_body

PARAM = dict(
    dolly_mass=40.0,        # frame, scissors, motor, battery (no weight in the design: assumed)
    fork_mass=1.0, wheel_mass=1.0,
    cage_mass=30.0, cargo_mass=60.0,   # design's split of the 100 kg lifted mass (10 kg are the rails)
    roll_coeff=0.020,       # rolling resistance / wheel load, small hard casters on concrete
    swivel_arm=0.0015,      # friction torque in the swivel per wheel load (m)
    tyre_mu=0.7,
    v_max=0.65, w_max=3.0,  # catalogue values
    a_lin=0.8, a_ang=4.0,   # assumed drive limits
    rear_lock=1,            # 1 = the two rear casters are held straight (NOT in the CAD model), 0 = as in the CAD model
)
WHEELS = {"LF": (1, 1), "LR": (-1, 1), "RF": (1, -1), "RR": (-1, -1)}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_quat(y):
    return [math.cos(y / 2), 0.0, 0.0, math.sin(y / 2)]


def _joint(stage, path, a, b, pa, pb, axis):
    j = UsdPhysics.RevoluteJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([a])
    j.CreateBody1Rel().SetTargets([b])
    j.CreateLocalPos0Attr(Gf.Vec3f(*pa))
    j.CreateLocalPos1Attr(Gf.Vec3f(*pb))
    j.CreateLocalRot0Attr(Gf.Quatf(1))
    j.CreateLocalRot1Attr(Gf.Quatf(1))
    j.CreateAxisAttr(axis)
    j.CreateCollisionEnabledAttr(False)
    return j


def _bearing(j, torque):
    """Coulomb-like friction: a velocity drive to zero with a torque limit."""
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force")
    d.CreateTargetVelocityAttr(0.0)
    d.CreateStiffnessAttr(0.0)
    d.CreateDampingAttr(1.0)
    d.CreateMaxForceAttr(float(torque))
    return d


def build(stage, root, pose, visuals=True):
    """Bodies, joints and CAD meshes.  pose = TriOrb centre (x, y, yaw), train straight."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)

    def w(px, py=0.0, pz=0.0):
        return (x + c * px - s * py, y + s * px + c * py, pz)

    UsdGeom.Scope.Define(stage, root)
    base = root + "/base_link"
    make_rigid_body(stage, base, (x, y, 0), th, mass=30.0, kinematic=True)
    TB.collider(stage, base + "/col")
    dolly = root + "/dolly"
    make_rigid_body(stage, dolly, w(O.LIFT_X), th, mass=PARAM["dolly_mass"])
    slick = make_physics_material(stage, "/World/PhysicsMaterials/dolly_side", 0.2, 0.2)
    add_box_collider(stage, dolly + "/col_frame", (0, 0, 0.068), (O.FRAME_L, 2 * 0.192, 0.084), physics_material=slick)
    add_box_collider(stage, dolly + "/col_brakes", (0, 0, 0.055), (0.17, O.FRAME_W, 0.09), physics_material=slick)
    tyre = make_physics_material(stage, "/World/PhysicsMaterials/dolly_tyre", PARAM["tyre_mu"], PARAM["tyre_mu"])
    joints = root + "/joints"
    UsdGeom.Scope.Define(stage, joints)
    # the pin holds the dolly in x and y only: yaw is free, and height, pitch and roll are left free so that
    # the four casters carry the weight (with a plain hinge the TriOrb would hold the dolly up)
    pin = UsdPhysics.Joint.Define(stage, joints + "/hitch_pin")
    pin.CreateBody0Rel().SetTargets([base])
    pin.CreateBody1Rel().SetTargets([dolly])
    pin.CreateLocalPos0Attr(Gf.Vec3f(O.PIN_X, 0, 0.080))
    pin.CreateLocalPos1Attr(Gf.Vec3f(O.LT, 0, 0.080))
    pin.CreateLocalRot0Attr(Gf.Quatf(1))
    pin.CreateLocalRot1Attr(Gf.Quatf(1))
    pin.CreateCollisionEnabledAttr(False)
    for ax in ("transX", "transY"):
        lim = UsdPhysics.LimitAPI.Apply(pin.GetPrim(), ax)
        lim.CreateLowAttr(1.0)          # low > high = locked
        lim.CreateHighAttr(-1.0)
    paths = {"root": root, "base": base, "dolly": dolly, "forks": [], "wheels": [], "drives": []}
    for k, (sx, sy) in WHEELS.items():
        wx, wy = sx * O.CASTER_X, sy * O.CASTER_Y
        fork, wheel = f"{root}/fork_{k}", f"{root}/wheel_{k}"
        make_rigid_body(stage, fork, w(O.LIFT_X + wx + O.CASTER_TRAIL, wy), th, mass=PARAM["fork_mass"])
        make_rigid_body(stage, wheel, w(O.LIFT_X + wx, wy, O.CASTER_R), th, mass=PARAM["wheel_mass"])
        for p, inertia, com in ((fork, (0.004, 0.004, 0.004), (0, 0, 0.07)), (wheel, (0.0012, 0.0012, 0.0012), (0, 0, 0))):
            m = UsdPhysics.MassAPI(stage.GetPrimAtPath(p))
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
            m.CreateCenterOfMassAttr(Gf.Vec3f(*com))
        add_sphere_collider(stage, wheel + "/col", (0, 0, 0), O.CASTER_R, tyre)
        js = _joint(stage, f"{joints}/swivel_{k}", dolly, fork, (wx + O.CASTER_TRAIL, wy, 0.09), (0, 0, 0.09), "Z")
        if PARAM["rear_lock"] and sx < 0:
            js.CreateLowerLimitAttr(0.0)
            js.CreateUpperLimitAttr(0.0)
        jw = _joint(stage, f"{joints}/axle_{k}", fork, wheel, (-O.CASTER_TRAIL, 0, O.CASTER_R), (0, 0, 0), "Y")
        paths["drives"].append((_bearing(js, 0.1), _bearing(jw, 0.1)))
        paths["forks"].append(fork)
        paths["wheels"].append(wheel)
    for p in [dolly] + paths["forks"] + paths["wheels"]:
        rb = PhysxSchema.PhysxRigidBodyAPI(stage.GetPrimAtPath(p))
        rb.CreateSolverPositionIterationCountAttr(24)
        rb.CreateSolverVelocityIterationCountAttr(4)
        rb.CreateSleepThresholdAttr(0.0)
        rb.CreateMaxAngularVelocityAttr(5000.0)
    if visuals:
        G = O.load_groups()
        O.write_group(stage, base + "/Visual", "robot", G)
        TB.write(stage, base + "/Visual/TriOrb")
        # the design's adapter ends at the 494 mm box; the real rear side is further in, so it is drawn longer
        arm = MeshAccumulator()
        arm.box_minmax("steel_dark", (-0.250, -0.055, 0.059), (-0.140, 0.055, 0.102))
        arm.write(stage, base + "/Visual/adapter_extension")
        O.write_group(stage, dolly + "/Visual", "frame", G)
        for k in WHEELS:
            O.write_group(stage, f"{root}/fork_{k}/Visual", f"fork_{k}", G)
            O.write_group(stage, f"{root}/wheel_{k}/Visual", f"wheel_{k}", G)
        paths["lift_ops"] = {}
        for g in ("rise", "slide", "slide_up", "mid", "link_A", "link_B", "jaw"):
            xf = UsdGeom.Xform.Define(stage, f"{dolly}/{g}")
            t = xf.AddTranslateOp()
            r = xf.AddRotateYOp()
            O.write_group(stage, f"{dolly}/{g}", g, G)
            paths["lift_ops"][g] = (t, r, UsdGeom.Imageable(xf))
    return paths


def pose_lift(ops, h):
    """Move the lift parts of the CAD (exported at 43 mm) to the height h."""
    dz, dx = h - O.CAD_RISE, O.slider_dx(h) - O.slider_dx(O.CAD_RISE)
    da = math.degrees(O.link_angle(h) - O.link_angle(O.CAD_RISE))
    mid0 = np.array([(0.260 + O.slider_dx(O.CAD_RISE)) / 2, 0, (O.LOWER_PIVOT + O.FOLDED_TOP + O.CAD_RISE) / 2])
    mid1 = mid0 + np.array([dx / 2, 0, dz / 2])
    for g, (t, r, vis) in ops.items():
        if g in ("link_A", "link_B"):
            a = -da if g == "link_A" else da        # RotateY(+) turns +x towards -z
            ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
            rm = np.array([ca * mid0[0] + sa * mid0[2], 0, -sa * mid0[0] + ca * mid0[2]])
            t.Set(Gf.Vec3d(*map(float, mid1 - rm)))
            r.Set(a)
        else:
            d = {"rise": (0, 0, dz), "jaw": (0, 0, dz), "slide": (dx, 0, 0), "slide_up": (dx, 0, dz), "mid": (dx / 2, 0, dz / 2)}[g]
            t.Set(Gf.Vec3d(*map(float, d)))
            if g == "jaw":
                vis.GetVisibilityAttr().Set("inherited" if h >= 0.008 - 1e-4 else "invisible")


class TowedTrain:
    """State of the train.  Only the TriOrb has a command input; there is no hitch lock."""

    def __init__(self, pose):
        self.x, self.y, self.th = pose
        self.v = np.zeros(3)
        self.cmd = np.zeros(3)
        self.cmd_time = -1e9
        self.phi = self.th
        c, s = math.cos(self.th), math.sin(self.th)
        self.dolly = [self.x + c * O.LIFT_X, self.y + s * O.LIFT_X, 0.0]
        self.dolly_vel = np.zeros(6)
        self.lift_h = self.lift_target = 0.0
        self.attached = None
        self.payload = 0.0
        self.events = []
        self.max_hitch = 0.0

    # commands
    def set_cmd(self, vx, vy, w, t):
        self.cmd[:] = (vx, vy, w)
        self.cmd_time = t

    def lifter(self, cmd):
        self.lift_target = O.STROKE if cmd == "up" else 0.0 if cmd == "down" else self.lift_target

    @property
    def hitch_angle(self):
        """yaw of the dolly relative to the TriOrb"""
        return wrap(self.phi - self.th)

    @property
    def lift_state(self):
        if abs(self.lift_h - self.lift_target) > 1e-4:
            return "lifting" if self.lift_target > self.lift_h else "lowering"
        return "up" if self.lift_target > 0 else "down"

    def dolly_pose(self):
        return (self.dolly[0], self.dolly[1], self.phi)

    def deck_pose(self):
        return (self.dolly[0], self.dolly[1], O.RAIL_TOP_LOW + self.lift_h, self.phi)

    # physics
    def bind(self, stage, paths):
        """Create the tensor views (after play)."""
        from isaacsim.core.experimental.prims import RigidPrim

        self.paths, self.stage = paths, stage
        self.base_v = RigidPrim(paths["base"])
        self.dolly_v = RigidPrim(paths["dolly"])
        self._idx = None
        self._set_load(0.0)

    def _set_load(self, payload):
        """Mass of the dolly (+ carried cage) and the bearing friction that belongs to the wheel load."""
        p = PARAM
        self.payload = payload
        m = p["dolly_mass"] + payload
        zc = (p["dolly_mass"] * 0.075 + payload * 0.65) / m
        izz = p["dolly_mass"] * (O.FRAME_L ** 2 + 0.40 ** 2) / 12 + payload * (L.CART_L ** 2 + L.CART_W ** 2) / 12
        ixx = p["dolly_mass"] * 0.4 ** 2 / 12 + payload * (L.CART_W ** 2 + 1.1 ** 2) / 12 + (p["dolly_mass"] * payload / m) * 0.575 ** 2
        iyy = p["dolly_mass"] * O.FRAME_L ** 2 / 12 + payload * (L.CART_L ** 2 + 1.1 ** 2) / 12 + (p["dolly_mass"] * payload / m) * 0.575 ** 2
        self.dolly_v.set_masses([[m]])
        self.dolly_v.set_coms([[0.0, 0.0, zc]], [[1.0, 0.0, 0.0, 0.0]])
        self.dolly_v.set_inertias([[ixx, 0, 0, 0, iyy, 0, 0, 0, izz]])
        n = (m + 4 * (p["fork_mass"] + p["wheel_mass"])) * 9.81 / 4
        self.wheel_load = n
        for swivel, axle in self.paths["drives"]:
            swivel.GetMaxForceAttr().Set(float(p["swivel_arm"] * n))
            axle.GetMaxForceAttr().Set(float(p["roll_coeff"] * n * O.CASTER_R))

    def pre_step(self, dt, t):
        """Integrate the TriOrb and hand its next pose to PhysX as a kinematic target."""
        import warp as wp

        cmd = self.cmd.copy() if (t - self.cmd_time) < 0.5 else np.zeros(3)      # 0.5 s command watchdog
        n = math.hypot(cmd[0], cmd[1])
        if n > PARAM["v_max"]:
            cmd[:2] *= PARAM["v_max"] / n
        cmd[2] = max(-PARAM["w_max"], min(PARAM["w_max"], cmd[2]))
        dv = cmd - self.v
        lin = math.hypot(dv[0], dv[1])
        if lin > PARAM["a_lin"] * dt:
            dv[:2] *= PARAM["a_lin"] * dt / lin
        dv[2] = max(-PARAM["a_ang"] * dt, min(PARAM["a_ang"] * dt, dv[2]))
        self.v += dv
        c, s = math.cos(self.th), math.sin(self.th)
        self.x += (c * self.v[0] - s * self.v[1]) * dt
        self.y += (s * self.v[0] + c * self.v[1]) * dt
        self.th = wrap(self.th + self.v[2] * dt)
        q = yaw_quat(self.th)
        view = self.base_v._physics_rigid_body_view
        data = wp.array(np.array([[self.x, self.y, 0.0, q[1], q[2], q[3], q[0]]], np.float32), dtype=wp.float32, device="cpu")
        if self._idx is None:
            self._idx = wp.array(np.array([0], np.int32), dtype=wp.int32, device="cpu")
        view.set_kinematic_targets(data, self._idx)
        dh = self.lift_target - self.lift_h
        self.lift_h += max(-O.LIFT_SPEED * dt, min(O.LIFT_SPEED * dt, dh))

    def read(self):
        t = np.asarray(self.dolly_v._physics_rigid_body_view.get_transforms().numpy())[0]
        self.dolly = [float(t[0]), float(t[1]), float(t[2])]
        x, y, z, w = map(float, t[3:7])
        self.phi = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.max_hitch = max(self.max_hitch, abs(self.hitch_angle))
