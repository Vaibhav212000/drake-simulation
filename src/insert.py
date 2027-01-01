"""Steps 3 to 7: a soft hand pushes the peg onto a plate, or into a hole.

  ./run.sh python src/insert.py plate --hold
  ./run.sh python src/insert.py hole --offset 1 --hold      1 mm off-centre
  ./run.sh python src/insert.py hole --tilt 2 --hold        held 2 degrees tilted
  options: --contact point   --modulus 1e8 (softer steel)   --friction 0.3   --dt 0.00025 (time step, s)
           --gap 0.1 (free space on each side, mm)   --speed 2 (hand speed, mm/s)   --damping 0 (contact damping, s/m; Drake's default if not given)
  --fast is for many runs: no viewer, no files, stops as soon as the answer is clear, prints one JSON line
  --save NAME (with --fast) also keeps the curve in results/NAME.csv

At the bottom, the peg should feel its weight plus the push: 2.415 + 5 = 7.415 N.
"""
import argparse, csv, json
import numpy as np
from pydrake.all import (AddContactMaterial, AddMultibodyPlant, AddRigidHydroelasticProperties, Box, CoulombFriction, DiagramBuilder,
                         MeshcatVisualizer, MultibodyPlantConfig, Parser, ProximityProperties, RigidTransform, RotationMatrix,
                         Simulator, StartMeshcat)
from hand import K, add_hand

ap = argparse.ArgumentParser()
ap.add_argument("where", choices=["plate", "hole"])
ap.add_argument("--offset", type=float, default=0.0)   # how far the hand is off-centre, mm
ap.add_argument("--tilt", type=float, default=0.0)     # how far the hand holds the peg tilted, degrees
ap.add_argument("--friction", type=float, default=0.6); ap.add_argument("--dt", type=float, default=0.0005)
ap.add_argument("--speed", type=float, default=15.0); ap.add_argument("--damping", type=float); ap.add_argument("--save")
ap.add_argument("--gap", type=float, default=0.25)     # free space on each side of the peg, mm
ap.add_argument("--fast", action="store_true")
ap.add_argument("--depth", type=float, default=5.0)    # with --fast: this deep counts as "in", mm
ap.add_argument("--contact", choices=["hydroelastic", "point"], default="hydroelastic")
ap.add_argument("--modulus", default="1e11"); ap.add_argument("--hold", action="store_true")
args = ap.parse_args()

R, HALF = 0.0100075, 0.05                 # peg radius and half length, m
GAP, DEPTH = args.gap / 1000, 0.025               # hole: free space on each side (our choice, a loose fit) and depth, m
PUSH, SPEED, START, DT = 5.0, args.speed / 1000, 0.006, args.dt   # N, m/s, m above the surface, s
LIMIT = 20.0                              # with --fast: needing more push than this counts as stuck, N
bottom = 0.0 if args.where == "plate" else -DEPTH    # height where the peg should stop
low = HALF + bottom - PUSH / K[2]         # the hand stops 2.5 mm below that, so the stretched spring pushes with PUSH
T = (HALF + START - low) / SPEED + 1.0    # time to get there, plus 1 s of rest
off = args.offset / 1000
tilt = np.radians(args.tilt); lean = HALF * np.array([np.sin(tilt), 0, np.cos(tilt) - 1])   # so the TIP stays at the offset when tilted
target = lambda t: np.array([off, 0, max(HALF + START - SPEED * t, low)]) + lean

meshcat = None if args.fast else StartMeshcat()
builder = DiagramBuilder()
plant, scene_graph = AddMultibodyPlant(MultibodyPlantConfig(time_step=DT, contact_model=args.contact), builder)
sdf = open("/work/models/peg.sdf").read().replace("<uri>peg.obj", "<uri>file:///work/models/peg.obj")
assert "modulus>1e8<" in sdf and "static>0.6<" in sdf and "dynamic>0.42<" in sdf
if args.damping is not None:
    sdf = sdf.replace("<drake:mu_static>", f"<drake:hunt_crossley_dissipation>{args.damping}</drake:hunt_crossley_dissipation><drake:mu_static>")
MU = (args.friction, 0.7 * args.friction)     # static and sliding friction
sdf = sdf.replace("static>0.6<", f"static>{MU[0]}<").replace("dynamic>0.42<", f"dynamic>{MU[1]}<")
Parser(builder).AddModelsFromString(sdf.replace("modulus>1e8<", f"modulus>{args.modulus}<"), "sdf")

def block(name, size, centre):            # a fixed steel block
    p = ProximityProperties(); AddContactMaterial(args.damping, None, CoulombFriction(*MU), p); AddRigidHydroelasticProperties(p)
    plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform(centre), Box(*size), name, p)
    plant.RegisterVisualGeometry(plant.world_body(), RigidTransform(centre), Box(*size), name + "_look", [0.5, 0.6, 0.7, 0.45])

if args.where == "plate":
    block("plate", [0.2, 0.2, 0.02], [0, 0, -0.01])
else:                                     # seen from the front: wall, gap, wall, and a floor under them
    w = 0.03
    block("left", [w, 0.06, DEPTH], [-(R + GAP + w / 2), 0, -DEPTH / 2])
    block("right", [w, 0.06, DEPTH], [R + GAP + w / 2, 0, -DEPTH / 2])
    block("floor", [2 * (R + GAP + w), 0.06, 0.01], [0, 0, -DEPTH - 0.005])
plant.Finalize()
peg = plant.GetBodyByName("peg_link")
add_hand(builder, plant, peg, target, tilt)
if meshcat: MeshcatVisualizer.AddToBuilder(builder, scene_graph, meshcat)
diagram = builder.Build(); simulator = Simulator(diagram)
context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
weight = peg.get_mass(context) * 9.81
plant.SetFreeBodyPose(context, peg, RigidTransform(RotationMatrix.MakeYRotation(tilt), target(0) - [0, 0, weight / K[2]]))   # already hanging on the spring

if meshcat:
    meshcat.SetCameraPose([0.03, -0.2, 0.06], [0, 0, 0.015]); meshcat.SetProperty("/Grid", "visible", False); meshcat.SetProperty("/Axes", "visible", False)
    meshcat.StartRecording()
port = plant.get_contact_results_output_port(); rows = []
for k in range(1, int(T / DT) + 1):
    simulator.AdvanceTo(k * DT); res = port.Eval(context); f = np.zeros(3)      # total force on the peg from the steel
    for i in range(res.num_hydroelastic_contacts()):
        h = res.hydroelastic_contact_info(i); g = h.F_Ac_W().translational()
        frame = scene_graph.model_inspector().GetFrameId(h.contact_surface().id_M())
        f += g if plant.GetBodyFromFrameId(frame) == peg else -g
    for i in range(res.num_point_pair_contacts()):
        c = res.point_pair_contact_info(i); f += c.contact_force() * (1 if c.bodyB_index() == peg.index() else -1)
    X = plant.EvalBodyPoseInWorld(context, peg); m = X.rotation().matrix(); tip = X.multiply([0, 0, -HALF])
    rows.append([k * DT, target(k * DT)[2] * 1e3 - 50, tip[2] * 1e3, f[0], f[2], tip[0] * 1e3, np.degrees(np.arctan2(m[0, 2], m[2, 2]))])
    if args.fast and (tip[2] < -args.depth / 1000 or (f[2] > LIMIT and k * DT > 0.5)): break       # deep enough, or pushed too hard
if args.fast:
    A = np.array(rows); hit = A[:, 4] > 0; B = A[A[:, 0] > A[np.argmax(hit), 0] + 0.02] if hit.any() else A    # leave out the first-touch spike
    if args.save: np.savetxt(f"/work/results/{args.save}.csv", A, delimiter=",", fmt="%.6f", header="time_s,hand_mm,tip_mm,side_N,up_N,tip_x_mm,tilt_deg", comments="")
    print("JSON" + json.dumps(dict(offset=args.offset, tilt=args.tilt, ok=bool(A[-1, 2] < -args.depth), tip_mm=round(A[-1, 2], 3), peak_N=round(B[:, 4].max(), 3))))
    raise SystemExit
meshcat.StopRecording(); meshcat.PublishRecording()

name = f"step3_plate_{args.contact}_{args.modulus}" if args.where == "plate" else f"step4_hole_{args.contact}_{args.offset:g}mm_{args.modulus}" + (f"_tilt{args.tilt:g}" if args.tilt else "") + (f"_gap{args.gap:g}" if args.gap != 0.25 else "")
open(f"/work/results/{name}.html", "w").write(meshcat.StaticHtml())
with open(f"/work/results/{name}.csv", "w", newline="") as fp:
    w = csv.writer(fp); w.writerow("time_s hand_mm tip_mm side_N up_N tip_x_mm tilt_deg".split()); w.writerows([[round(v, 6) for v in r] for r in rows])

A = np.array(rows); rest = A[A[:, 0] > T - 0.3]; mean, swing = rest[:, 4].mean(), np.ptp(rest[:, 4])
moving = A[(A[:, 2] < -0.5) & (A[:, 2] > bottom * 1e3 + 0.5)]      # inside the hole, not yet at the bottom
print(f"{name}: tip stops at {rest[-1, 2]:.3f} mm (goal {bottom * 1e3:.0f}) | steady force {mean:.4f} N, swing {swing:.4f} N (expected {weight + PUSH:.4f} N) | highest {A[:, 4].max():.2f} N"
      + (f" | on the way down: up to {moving[:, 4].max():.3f} N" if len(moving) else ""))
for text, ok in (("peg reaches the bottom", abs(rest[-1, 2] - bottom * 1e3) < 0.1), ("steady force = weight + push", abs(mean - weight - PUSH) < 0.02 * (weight + PUSH)),
                 ("steady force does not wobble", swing < 0.1)):
    print("  ok   " if ok else "  FAIL ", text)
if args.hold: input(f"Open {meshcat.web_url()} - press Enter here to quit ")
