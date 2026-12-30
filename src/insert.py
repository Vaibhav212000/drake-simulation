"""Step 3: a soft hand lowers the peg onto a plate and keeps pushing with 5 N.

  ./run.sh python src/insert.py plate --hold
  options: --contact point   --modulus 1e8 (softer steel)

The plate should feel the peg's weight plus the push: 2.415 + 5 = 7.415 N.
"""
import argparse, csv
import numpy as np
from pydrake.all import (AddContactMaterial, AddMultibodyPlant, AddRigidHydroelasticProperties, Box, CoulombFriction, DiagramBuilder,
                         MeshcatVisualizer, MultibodyPlantConfig, Parser, ProximityProperties, RigidTransform, Simulator, StartMeshcat)
from hand import K, add_hand

ap = argparse.ArgumentParser()
ap.add_argument("where", choices=["plate"])            # the hole comes in step 4
ap.add_argument("--contact", choices=["hydroelastic", "point"], default="hydroelastic")
ap.add_argument("--modulus", default="1e11"); ap.add_argument("--hold", action="store_true")
args = ap.parse_args()

HALF = 0.05                               # half the peg's length, m
PUSH, SPEED, START, DT = 5.0, 0.015, 0.006, 0.0005   # N, m/s, m above the plate, s
low = HALF - PUSH / K[2]                  # the hand stops 2.5 mm "inside" the plate, so the stretched spring pushes with PUSH
T = (HALF + START - low) / SPEED + 1.0    # time to get there, plus 1 s of rest
target = lambda t: np.array([0, 0, max(HALF + START - SPEED * t, low)])

meshcat = StartMeshcat()
builder = DiagramBuilder()
plant, scene_graph = AddMultibodyPlant(MultibodyPlantConfig(time_step=DT, contact_model=args.contact), builder)
sdf = open("/work/models/peg.sdf").read().replace("<uri>peg.obj", "<uri>file:///work/models/peg.obj")
assert "modulus>1e8<" in sdf
Parser(builder).AddModelsFromString(sdf.replace("modulus>1e8<", f"modulus>{args.modulus}<"), "sdf")

p = ProximityProperties(); AddContactMaterial(None, None, CoulombFriction(0.6, 0.42), p); AddRigidHydroelasticProperties(p)
size, centre = Box(0.2, 0.2, 0.02), RigidTransform([0, 0, -0.01])     # a fixed steel plate, its top at height 0
plant.RegisterCollisionGeometry(plant.world_body(), centre, size, "plate", p)
plant.RegisterVisualGeometry(plant.world_body(), centre, size, "plate_look", [0.5, 0.6, 0.7, 0.45])
plant.Finalize()
peg = plant.GetBodyByName("peg_link")
add_hand(builder, plant, peg, target)
MeshcatVisualizer.AddToBuilder(builder, scene_graph, meshcat)
diagram = builder.Build(); simulator = Simulator(diagram)
context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
weight = peg.get_mass(context) * 9.81
plant.SetFreeBodyPose(context, peg, RigidTransform(target(0) - [0, 0, weight / K[2]]))   # already hanging on the spring

meshcat.SetCameraPose([0.03, -0.2, 0.06], [0, 0, 0.015]); meshcat.SetProperty("/Grid", "visible", False); meshcat.SetProperty("/Axes", "visible", False)
port = plant.get_contact_results_output_port(); rows = []
meshcat.StartRecording()
for k in range(1, int(T / DT) + 1):
    simulator.AdvanceTo(k * DT); res = port.Eval(context); f = np.zeros(3)      # total force on the peg from the plate
    for i in range(res.num_hydroelastic_contacts()):
        h = res.hydroelastic_contact_info(i); g = h.F_Ac_W().translational()
        frame = scene_graph.model_inspector().GetFrameId(h.contact_surface().id_M())
        f += g if plant.GetBodyFromFrameId(frame) == peg else -g
    for i in range(res.num_point_pair_contacts()):
        c = res.point_pair_contact_info(i); f += c.contact_force() * (1 if c.bodyB_index() == peg.index() else -1)
    tip = plant.EvalBodyPoseInWorld(context, peg).multiply([0, 0, -HALF])
    rows.append([k * DT, target(k * DT)[2] * 1e3 - 50, tip[2] * 1e3, f[0], f[2]])
meshcat.StopRecording(); meshcat.PublishRecording()

name = f"plate_{args.contact}_{args.modulus}"
open(f"/work/results/step3_{name}.html", "w").write(meshcat.StaticHtml())
with open(f"/work/results/step3_{name}.csv", "w", newline="") as fp:
    w = csv.writer(fp); w.writerow("time_s hand_mm tip_mm side_N up_N".split()); w.writerows([[round(v, 6) for v in r] for r in rows])

A = np.array(rows); rest = A[A[:, 0] > T - 0.3]; mean, swing = rest[:, 4].mean(), np.ptp(rest[:, 4])
print(f"{name}: tip stops at {rest[-1, 2]:.3f} mm | steady force {mean:.4f} N, swing {swing:.4f} N (expected {weight + PUSH:.4f} N) | highest {A[:, 4].max():.2f} N")
for text, ok in (("peg reaches the plate", abs(rest[-1, 2]) < 0.1), ("steady force = weight + push", abs(mean - weight - PUSH) < 0.02 * (weight + PUSH)),
                 ("steady force does not wobble", swing < 0.1)):
    print("  ok   " if ok else "  FAIL ", text)
if args.hold: input(f"Open {meshcat.web_url()} - press Enter here to quit ")
