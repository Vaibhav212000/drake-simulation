"""Attempt 1: straight from the 'Authoring a Multibody Simulation' tutorial."""
import numpy as np
from pydrake.all import (AddDefaultVisualization, AddMultibodyPlantSceneGraph, DiagramBuilder,
                         Parser, RigidTransform, Simulator, StartMeshcat)
meshcat = StartMeshcat()
builder = DiagramBuilder()
plant, scene_graph = AddMultibodyPlantSceneGraph(builder, time_step=0.001)
parser = Parser(builder)
parser.AddModels("/work/models/plate.sdf")
parser.AddModels("/work/models/peg.sdf")
plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link"))
plant.Finalize()
peg = plant.GetBodyByName("peg_link")
# plate top is at z = 0.01, peg half-length is 0.05, start 5 mm above the plate
plant.SetDefaultFloatingBaseBodyPose(peg, RigidTransform([0, 0, 0.065]))
AddDefaultVisualization(builder=builder, meshcat=meshcat)
diagram = builder.Build()
simulator = Simulator(diagram)
simulator.Initialize()
ctx = plant.GetMyContextFromRoot(simulator.get_context())
for t in (0, .02, .05, .1, .2, .5, 1, 2, 3):
    simulator.AdvanceTo(t)
    X = plant.EvalBodyPoseInWorld(ctx, peg); r = plant.get_contact_results_output_port().Eval(ctx)
    fz = sum(r.point_pair_contact_info(i).contact_force()[2] for i in range(r.num_point_pair_contacts())) \
       + sum(r.hydroelastic_contact_info(i).F_Ac_W().translational()[2] for i in range(r.num_hydroelastic_contacts()))
    tilt = np.degrees(np.arccos(np.clip(X.rotation().matrix()[2, 2], -1, 1)))
    print(f"t={t:4.2f}s  z={X.translation()[2]*1000:8.3f} mm  tilt={tilt:7.3f} deg  Fz={fz:8.3f} N  point={r.num_point_pair_contacts()} hydro={r.num_hydroelastic_contacts()}")
