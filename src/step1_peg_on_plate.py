"""Step 1: a steel dowel pin (20 x 100 mm, 0.246 kg) drops 5 mm onto a plate and comes to rest.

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
meshcat.SetCameraPose([0.25, -0.25, 0.15], [0, 0, 0.04])        # the default camera is metres away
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
weight = peg.get_mass(context) * 9.81        # the peg only: CalcTotalMass also counts the plate
z = plant.EvalBodyPoseInWorld(context, peg).translation()[2] * 1000
print(f"contact={args.contact}  height={z:.4f} mm (expected 60)")
print(f"weight={weight:.4f} N  force: mean={np.mean(forces):.4f}  min={min(forces):.4f}  max={max(forces):.4f}")
checks = {"force equals weight": abs(np.mean(forces) - weight) < 0.01 * weight,
          "force is steady": max(forces) - min(forces) < 0.01 * weight,
          "peg has not sunk": abs(z - 60) < 0.02}
for name, ok in checks.items():
    print(("ok    " if ok else "FAIL  ") + name)
print("STEP 1 PASSED" if all(checks.values()) else "STEP 1 NOT PASSED")

with open(f"/work/results/step1_{args.contact}.html", "w") as f:
    f.write(meshcat.StaticHtml())                               # 3D replay you can open offline
if args.hold:
    input(f"Open {meshcat.web_url()} - press Enter here to quit ")
