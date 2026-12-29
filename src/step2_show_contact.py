"""See the contact: where the peg touches the plate, and the force there.

  ./run.sh python src/step2_show_contact.py --hold                    hydroelastic: a patch
  ./run.sh python src/step2_show_contact.py --contact point --hold    point contact: one point
"""
import argparse
from pydrake.all import (AddMultibodyPlant, DiagramBuilder, MeshcatVisualizer, MeshcatVisualizerParams, MultibodyPlantConfig,
                         Parser, RigidTransform, Role, Simulator, StartMeshcat)
from pydrake.multibody.meshcat import ContactVisualizer, ContactVisualizerParams
ap = argparse.ArgumentParser()
ap.add_argument("--contact", choices=["hydroelastic", "point"], default="hydroelastic"); ap.add_argument("--hold", action="store_true")
args = ap.parse_args()

meshcat = StartMeshcat()
builder = DiagramBuilder()                                                     # the empty box we put blocks in

# Blocks 1 and 2: physics (plant) and geometry (scene_graph), already connected to each other
plant, scene_graph = AddMultibodyPlant(MultibodyPlantConfig(time_step=0.001, contact_model=args.contact), builder)
plant.set_name("plant"); scene_graph.set_name("scene_graph")
parser = Parser(builder); parser.AddModels("/work/models/plate.sdf"); parser.AddModels("/work/models/peg.sdf")
plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link")); plant.Finalize()
plant.SetDefaultFloatingBaseBodyPose(plant.GetBodyByName("peg_link"), RigidTransform([0, 0, 0.065]))

# Block 3 draws the parts. Block 4 draws the contact: patch, pressure colours and force arrow
MeshcatVisualizer.AddToBuilder(builder, scene_graph, meshcat, MeshcatVisualizerParams(role=Role.kIllustration, prefix="parts")).set_name("draw_parts")
ContactVisualizer.AddToBuilder(builder, plant, meshcat, ContactVisualizerParams(
    prefix="contact", newtons_per_meter=40, radius=0.0012)).set_name("draw_contact")   # 40 N would be a 1 m arrow

diagram = builder.Build(); diagram.set_name("peg_on_plate")                     # close the box: ready to run
simulator = Simulator(diagram); simulator.AdvanceTo(0.3); diagram.ForcedPublish(simulator.get_context())

results = plant.get_contact_results_output_port().Eval(plant.GetMyContextFromRoot(simulator.get_context()))
for i in range(results.num_hydroelastic_contacts()):
    c = results.hydroelastic_contact_info(i); s = c.contact_surface()
    print(f"hydroelastic: {s.num_faces()} small faces, area {s.total_area()*1e6:.1f} mm2, force {abs(c.F_Ac_W().translational()[2]):.3f} N")
for i in range(results.num_point_pair_contacts()):
    c = results.point_pair_contact_info(i)
    print(f"point: 1 point at x={c.contact_point()[0]*1e3:.1f} mm, y={c.contact_point()[1]*1e3:.1f} mm, force {abs(c.contact_force()[2]):.3f} N")

# See-through parts, so the contact shows. Set it on each shape: on the whole group, the saved page ignores it
for part in ("peg", "plate"):
    meshcat.SetProperty(f"/drake/parts/{part}/{part}_link/{part}/visual", "modulated_opacity", 0.25)
meshcat.SetProperty("/Grid", "visible", False); meshcat.SetProperty("/Axes", "visible", False)
meshcat.SetCameraPose([0.045, -0.075, 0.06], [0, 0, 0.022])
open(f"/work/results/contact_{args.contact}.html", "w").write(meshcat.StaticHtml())
open("/work/results/diagram.dot", "w").write(diagram.GetGraphvizString(max_depth=1))
if args.hold: input(f"Open {meshcat.web_url()} - press Enter here to quit ")
