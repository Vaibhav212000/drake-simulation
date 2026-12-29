"""Log contact force and location for one variant, using the current models/."""
import json, re, sys, time
import numpy as np
from pydrake.all import (AddMultibodyPlant, DiagramBuilder, MultibodyPlantConfig, Parser, RigidTransform, Simulator)
name, model, dt, E, margin, T = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4], sys.argv[5], 2.0
b = DiagramBuilder(); plant, _ = AddMultibodyPlant(MultibodyPlantConfig(time_step=dt, contact_model=model), b)
s = open("/work/models/peg.sdf").read().replace("<uri>peg.obj", "<uri>file:///work/models/peg.obj")
s = re.sub(r"(<drake:hydroelastic_modulus>)[^<]*", r"\g<1>" + E, s); s = re.sub(r"(<drake:hydroelastic_margin>)[^<]*", r"\g<1>" + margin, s)
p = Parser(b); p.AddModels("/work/models/plate.sdf"); p.AddModelsFromString(s, "sdf")
plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link")); plant.Finalize()
peg = plant.GetBodyByName("peg_link"); plant.SetDefaultFloatingBaseBodyPose(peg, RigidTransform([0, 0, .065]))
sim = Simulator(b.Build()); c = plant.GetMyContextFromRoot(sim.get_context()); port = plant.get_contact_results_output_port(); rows = []; w = time.time()
for k in range(1, round(T / dt) + 1):
    sim.AdvanceTo(k * dt); r = port.Eval(c); f = 0; x = y = None
    for i in range(r.num_point_pair_contacts()): q = r.point_pair_contact_info(i); f += q.contact_force()[2]; x, y = q.contact_point()[:2]
    for i in range(r.num_hydroelastic_contacts()): q = r.hydroelastic_contact_info(i); f += q.F_Ac_W().translational()[2]; x, y = q.contact_surface().centroid()[:2]
    X = plant.EvalBodyPoseInWorld(c, peg); m = X.rotation().matrix()
    rows.append([k * dt, abs(f), None if x is None else x * 1e3, None if y is None else y * 1e3, float(np.degrees(np.arctan2(np.hypot(m[0, 2], m[1, 2]), m[2, 2]))), X.translation()[2] * 1e3])
t = [r for r in rows if r[0] > 1]; F = np.array([r[1] for r in t]); C = np.array([r[2:4] for r in t if r[2] is not None])
print(f"{name:14s} F mean={F.mean():.4f} min={F.min():.4f} max={F.max():.4f} | radius mean={np.hypot(*C.T).mean():.2f} mm | moved>1mm={np.mean(np.hypot(*np.diff(C, axis=0).T) > 1):.0%} | tilt max={max(r[4] for r in t):.4f} | end z={rows[-1][5]:.4f} | peak={max(r[1] for r in rows):.0f} N | wall={time.time()-w:.1f}s")
json.dump(rows, open(f"/work/results/steel_{name}.json", "w"))
