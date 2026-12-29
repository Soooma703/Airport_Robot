"""One swivel caster under a carriage that is pushed at 0.2 m/s with the caster 5 deg off the leading position.
Rolling without side slip gives tan(d/2) = tan(d0/2) exp(v t / trail): it must flip to 180 deg within ~0.3 s."""
import math, os, sys
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "isaac"))
import isaacsim.core.experimental.utils.app as au, isaacsim.core.experimental.utils.stage as su
from isaacsim.core.simulation_manager import SimulationManager as SM
from isaacsim.core.experimental.prims import RigidPrim
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema, UsdShade
import official_model as O, scene_builder, towed_dolly as D
from meshkit import *

def run(name, collider="sphere", damping=1.0, viter=4, piter=24, solver="TGS", hz=240, torque=0.18, slide=True):
    su.create_new_stage(); st = su.get_current_stage()
    UsdGeom.SetStageUpAxis(st, "Z"); UsdGeom.SetStageMetersPerUnit(st, 1.0); UsdGeom.Xform.Define(st, "/World")
    for q in ("PhysicsMaterials", "Looks"): UsdGeom.Scope.Define(st, "/World/" + q)
    scene_builder.build_physics_scene(st)
    PhysxSchema.PhysxSceneAPI(st.GetPrimAtPath("/physicsScene")).GetSolverTypeAttr().Set(solver)
    d0 = math.radians(5)
    make_rigid_body(st, "/World/base", (0, 0, 0.3), 0, mass=10, kinematic=True)
    make_rigid_body(st, "/World/carr", (0, 0, 0.15), 0, mass=11.0)
    j = UsdPhysics.PrismaticJoint.Define(st, "/World/slide"); j.CreateBody0Rel().SetTargets(["/World/base"]); j.CreateBody1Rel().SetTargets(["/World/carr"]); j.CreateAxisAttr("Z"); j.CreateLocalPos0Attr(Gf.Vec3f(0,0,-0.15)); j.CreateLocalPos1Attr(Gf.Vec3f(0)); j.CreateLocalRot0Attr(Gf.Quatf(1)); j.CreateLocalRot1Attr(Gf.Quatf(1))
    make_rigid_body(st, "/World/fork", (0, 0, 0), d0, mass=1.0)
    make_rigid_body(st, "/World/wheel", (-.012 * math.cos(d0), -.012 * math.sin(d0), .042), d0, mass=1.0)
    for p, i, c in (("/World/fork", .004, (0, 0, .07)), ("/World/wheel", .0012, (0, 0, 0))):
        m = UsdPhysics.MassAPI(st.GetPrimAtPath(p)); m.CreateDiagonalInertiaAttr(Gf.Vec3f(i)); m.CreateCenterOfMassAttr(Gf.Vec3f(*c))
    ty = make_physics_material(st, "/World/PhysicsMaterials/t", .7, .7)
    if collider == "sphere": add_sphere_collider(st, "/World/wheel/col", (0, 0, 0), .042, ty)
    else:
        cy = UsdGeom.Cylinder.Define(st, "/World/wheel/col"); cy.CreateRadiusAttr(.042); cy.CreateHeightAttr(.03); cy.CreateAxisAttr("Y")
        UsdPhysics.CollisionAPI.Apply(cy.GetPrim()); UsdShade.MaterialBindingAPI.Apply(cy.GetPrim()).Bind(ty, UsdShade.Tokens.weakerThanDescendants, "physics")
    js = D._joint(st, "/World/js", "/World/carr", "/World/fork", (0, 0, -.06), (0, 0, .09), "Z")
    jw = D._joint(st, "/World/jw", "/World/fork", "/World/wheel", (-.012, 0, .042), (0, 0, 0), "Y")
    D._bearing(js, torque).GetDampingAttr().Set(damping); D._bearing(jw, .1).GetDampingAttr().Set(damping)
    for p in ("/World/carr", "/World/fork", "/World/wheel"):
        r = PhysxSchema.PhysxRigidBodyAPI(st.GetPrimAtPath(p)); r.CreateSolverPositionIterationCountAttr(piter); r.CreateSolverVelocityIterationCountAttr(viter); r.CreateMaxAngularVelocityAttr(5000.); r.CreateSleepThresholdAttr(0.)
    app.update(); SM.setup_simulation(dt=1 / hz, device="cpu"); au.play(); app.update()
    import warp as wp
    b, f, w = RigidPrim("/World/base"), RigidPrim("/World/fork"), RigidPrim("/World/wheel")
    x, out = 0.0, []
    for k in range(int(1.6 * hz)):
        if k > 0.2 * hz: x -= 0.2 / hz
        b._physics_rigid_body_view.set_kinematic_targets(wp.array(np.array([[x, 0, .3, 0, 0, 0, 1]], np.float32), device="cpu"), wp.array(np.array([0], np.int32), device="cpu"))
        SM.step(steps=1)
        if k % (hz // 5) == 0:
            q = f.get_world_poses()[1].numpy()[0]; out.append(round(math.degrees(2 * math.atan2(q[3], q[0]))))
    ww = w.get_velocities()[1].numpy()[0]
    print("CASTER %-22s fork yaw every 0.2 s: %s  wheel spin %.2f (4.76 rolling) z %.4f" % (name, out, np.linalg.norm(ww), w.get_world_poses()[0].numpy()[0][2]), flush=True)
    au.stop(); app.update()

run("as used")
run("120 Hz", hz=120)
run("damping .01", damping=.01)
run("no bearing friction", damping=0.0)
run("viter 1", viter=1)
run("viter 0 piter 64", viter=0, piter=64)
run("PGS", solver="PGS")
run("cylinder", collider="cyl")
run("cylinder damping .01", collider="cyl", damping=.01)
app.close()
