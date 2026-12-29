"""Setup check: a 1 kg ball rests on a plate; both contact models must carry its weight."""
import importlib.metadata as md
import urllib.request
import numpy as np
from pydrake.all import (AddCompliantHydroelasticProperties, AddMultibodyPlantSceneGraph, Box,
    AddRigidHydroelasticProperties, ContactModel, CoulombFriction, DiagramBuilder, Meshcat,
    ProximityProperties, AddContactMaterial, RigidTransform, Simulator, SpatialInertia, Sphere)

def rest_force(model):
    b = DiagramBuilder()
    plant, _ = AddMultibodyPlantSceneGraph(b, 1e-3)
    plant.set_contact_model(model)
    def props(rigid):
        p = ProximityProperties()
        AddContactMaterial(10.0, 1e6, CoulombFriction(.5, .5), p)
        if rigid: AddRigidHydroelasticProperties(0.05, p)
        else: AddCompliantHydroelasticProperties(0.01, 1e6, p)
        return p
    plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform([0, 0, -.05]), Box(1, 1, .1), "plate", props(True))
    ball = plant.AddRigidBody("ball", SpatialInertia.SolidSphereWithMass(1.0, .05))
    plant.RegisterCollisionGeometry(ball, RigidTransform(), Sphere(.05), "ball", props(False))
    plant.Finalize()
    d = b.Build(); s = Simulator(d); c = s.get_mutable_context(); pc = plant.GetMyMutableContextFromRoot(c)
    plant.SetFreeBodyPose(pc, ball, RigidTransform([0, 0, .051]))
    s.AdvanceTo(2.0)
    r = plant.get_contact_results_output_port().Eval(pc)
    pts = [abs(r.point_pair_contact_info(i).contact_force()[2]) for i in range(r.num_point_pair_contacts())]
    hyd = [abs(r.hydroelastic_contact_info(i).F_Ac_W().translational()[2]) for i in range(r.num_hydroelastic_contacts())]
    return pts, hyd

print("drake", md.version("drake"))
pts, hyd = rest_force(ContactModel.kPoint);        print("point:", pts, hyd)
assert len(pts) == 1 and not hyd and np.isclose(pts[0], 9.81, rtol=.02)
pts, hyd = rest_force(ContactModel.kHydroelastic); print("hydro:", pts, hyd)
assert len(hyd) == 1 and not pts and np.isclose(hyd[0], 9.81, rtol=.02)
m = Meshcat(7000); assert urllib.request.urlopen(m.web_url(), timeout=5).status == 200
print("meshcat OK\nALL CHECKS PASSED")
