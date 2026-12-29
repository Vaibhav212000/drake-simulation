"""Can Drake include air? Add drag as an external force and compare with the exact formula."""
import numpy as np
from pydrake.all import (AbstractValue, AddMultibodyPlantSceneGraph, DiagramBuilder, ExternallyAppliedSpatialForce,
    LeafSystem, RigidTransform, Simulator, SpatialForce, SpatialInertia)
from pydrake.multibody import plant as mp
print("built-in aero blocks:", [n for n in ("Wing", "Propeller") if hasattr(mp, n)])
RHO, CD, A, G = 1.2, 0.85, np.pi * .01**2, 9.81     # air kg/m3, rough drag coefficient end-on, peg end area

class AirDrag(LeafSystem):
    def __init__(self, plant, body):
        super().__init__(); self.body = body.index()
        self.v = self.DeclareAbstractInputPort("velocities", plant.get_body_spatial_velocities_output_port().Allocate())
        self.DeclareAbstractOutputPort("force", lambda: AbstractValue.Make([ExternallyAppliedSpatialForce()]), self.calc)
    def calc(self, context, output):
        v = self.v.Eval(context)[self.body].translational()
        f = ExternallyAppliedSpatialForce(); f.body_index = self.body; f.p_BoBq_B = np.zeros(3)
        f.F_Bq_W = SpatialForce(np.zeros(3), -0.5 * RHO * CD * A * np.linalg.norm(v) * v)
        output.set_value([f])

def fall(mass, height, air, dt):
    b = DiagramBuilder(); plant, _ = AddMultibodyPlantSceneGraph(b, dt)
    peg = plant.AddRigidBody("peg", SpatialInertia.SolidCylinderWithMass(mass, .01, .1, [0, 0, 1])); plant.Finalize()
    if air:
        d = b.AddSystem(AirDrag(plant, peg)); b.Connect(plant.get_body_spatial_velocities_output_port(), d.get_input_port())
        b.Connect(d.get_output_port(), plant.get_applied_spatial_force_input_port())
    s = Simulator(b.Build()); c = plant.GetMyMutableContextFromRoot(s.get_mutable_context())
    plant.SetFreeBodyPose(c, peg, RigidTransform([0, 0, height])); T0 = np.sqrt(2 * height / G)
    s.AdvanceTo(T0)          # compare distance fallen at the no-air landing time
    return height - plant.EvalBodyPoseInWorld(c, peg).translation()[2], T0

for h, dt in ((.005, 1e-5), (100., 1e-3)):
    for m in (.247, 1., 2.):
        T0 = np.sqrt(2 * h / G); vt = np.sqrt(2 * m * G / (RHO * CD * A))
        exact = vt**2 / G * np.log(np.cosh(G * T0 / vt)); land = vt / G * np.arccosh(np.exp(G * h / vt**2))
        a, n = fall(m, h, True, dt)[0], fall(m, h, False, dt)[0]
        print(f"drop {h:g} m, {m:g} kg: behind no-air peg by drake={1e3*(n-a):.6f} mm, exact={1e3*(h-exact):.6f} mm | lands later by {1e3*(land-T0):.6f} ms of {1e3*T0:.1f} ms")
