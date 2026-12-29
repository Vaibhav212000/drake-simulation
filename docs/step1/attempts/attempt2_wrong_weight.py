"""Step 1: a 1 kg peg drops 5 mm onto a plate and comes to rest.

  ./run.sh python src/step1_peg_on_plate.py --hold            hydroelastic contact, viewer stays open
  ./run.sh python src/step1_peg_on_plate.py --contact point   the point-contact version
"""
import argparse
import numpy as np
from pydrake.all import (AddDefaultVisualization, AddMultibodyPlant, DiagramBuilder,
                         MultibodyPlantConfig, Parser, RigidTransform, Simulator, StartMeshcat)

ap = argparse.ArgumentParser()
ap.add_argument("--contact", choices=["hydroelastic", "point"], default="hydroelastic")
ap.add_argument("--hold", action="store_true", help="keep Meshcat open until you press Enter")
args = ap.parse_args()

# 1. Build: physics (plant) + geometry (scene_graph)
meshcat = StartMeshcat()
builder = DiagramBuilder()
plant, scene_graph = AddMultibodyPlant(
    MultibodyPlantConfig(time_step=0.001, contact_model=args.contact), builder)

# 2. Load the parts, fix the plate to the world, finish the model
parser = Parser(builder)
parser.AddModels("/work/models/plate.sdf")
parser.AddModels("/work/models/peg.sdf")
plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link"))
plant.Finalize()

# 3. Start pose: plate top 10 mm + half the peg 50 mm + 5 mm gap = 65 mm
peg = plant.GetBodyByName("peg_link")
plant.SetDefaultFloatingBaseBodyPose(peg, RigidTransform([0, 0, 0.065]))

# 4. Viewer, then simulate
AddDefaultVisualization(builder=builder, meshcat=meshcat)
simulator = Simulator(builder.Build())
context = plant.GetMyContextFromRoot(simulator.get_context())   # the plant's own part of the state

def contact_force_z():
    r = plant.get_contact_results_output_port().Eval(context)
    point = [r.point_pair_contact_info(i).contact_force()[2] for i in range(r.num_point_pair_contacts())]
    hydro = [r.hydroelastic_contact_info(i).F_Ac_W().translational()[2] for i in range(r.num_hydroelastic_contacts())]
    return abs(sum(point) + sum(hydro))

meshcat.StartRecording()
forces = []
for t in np.arange(0.001, 2.0005, 0.001):
    simulator.AdvanceTo(t)
    if t > 1:
        forces.append(contact_force_z())
meshcat.PublishRecording()

# 5. Check the physics
weight = plant.CalcTotalMass(context) * 9.81
z = plant.EvalBodyPoseInWorld(context, peg).translation()[2] * 1000
print(f"contact={args.contact}  height={z:.3f} mm (expected 60)")
print(f"weight={weight:.3f} N  force: mean={np.mean(forces):.3f}  min={min(forces):.3f}  max={max(forces):.3f}")
steady = max(forces) - min(forces) < 0.01 * weight
print("STEP 1 PASSED" if steady and abs(np.mean(forces) - weight) < 0.01 * weight else "force is not steady")

with open(f"/work/results/step1_{args.contact}.html", "w") as f:
    f.write(meshcat.StaticHtml())                               # 3D replay you can open offline
if args.hold:
    input(f"Open {meshcat.web_url()} - press Enter here to quit ")
