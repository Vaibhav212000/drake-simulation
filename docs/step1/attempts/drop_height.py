"""Why does the force not settle? Log force + contact location every step for one variant."""
import json, sys, time
import numpy as np
from pydrake.all import (AddMultibodyPlant, ContactModel, DiagramBuilder, MultibodyPlantConfig,
                         Parser, RigidTransform, Simulator)
name, model, dt, margin, T, drop = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), 2.0, float(sys.argv[5])
def sdf(f, tags):
    s = open(f"/work/docs/step1/attempts/models_1kg/{f}.sdf").read()
    import re; s = re.sub(r"<drake:proximity_properties>.*?</drake:proximity_properties>", "", s, flags=re.S)
    s = s.replace("</collision>", f"<drake:proximity_properties>{tags}</drake:proximity_properties></collision>")
    return s.replace('<sdf version="1.7">', '<sdf version="1.7" xmlns:drake="drake.mit.edu">') if "xmlns:drake" not in s else s
b = DiagramBuilder()
plant, sg = AddMultibodyPlant(MultibodyPlantConfig(time_step=dt, contact_model=model), b)
if model != "point":
    c = sg.get_config(); c.default_proximity_properties.margin = margin; sg.set_config(c)
    P, Q = "<drake:compliant_hydroelastic/><drake:hydroelastic_modulus>1e7</drake:hydroelastic_modulus><drake:mesh_resolution_hint>0.005</drake:mesh_resolution_hint>", "<drake:rigid_hydroelastic/>"
else: P = Q = ""
p = Parser(b); p.AddModelsFromString(sdf("plate", Q), "sdf"); p.AddModelsFromString(sdf("peg", P), "sdf")
plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link")); plant.Finalize()
peg = plant.GetBodyByName("peg_link"); plant.SetDefaultFloatingBaseBodyPose(peg, RigidTransform([0, 0, .06 + drop]))
d = b.Build(); s = Simulator(d); ctx = plant.GetMyContextFromRoot(s.get_context()); port = plant.get_contact_results_output_port()
rows = []; w = time.time()
for k in range(1, int(round(T / dt)) + 1):
    s.AdvanceTo(k * dt); r = port.Eval(ctx); f = 0; x = y = None; n = 0
    for i in range(r.num_point_pair_contacts()):
        q = r.point_pair_contact_info(i); f += q.contact_force()[2]; x, y = q.contact_point()[:2]; n += 1
    for i in range(r.num_hydroelastic_contacts()):
        q = r.hydroelastic_contact_info(i); f += q.F_Ac_W().translational()[2]; x, y = q.contact_surface().centroid()[:2]; n += 1
    R = plant.EvalBodyPoseInWorld(ctx, peg); m = R.rotation().matrix()
    rows.append([k * dt, abs(f), None if x is None else x * 1e3, None if y is None else y * 1e3, float(np.degrees(np.arctan2(np.hypot(m[0, 2], m[1, 2]), m[2, 2]))), R.translation()[2] * 1e3])
wall = time.time() - w
t = [r for r in rows if r[0] > 1]; F = np.array([r[1] for r in t]); C = np.array([[r[2], r[3]] for r in t if r[2] is not None])
rad = np.hypot(*C.T)
jumps = np.mean(np.hypot(*np.diff(C, axis=0).T) > 1) if len(C) > 1 else 0
hit = next(r for r in rows if r[1] > 0); pk = max(rows, key=lambda r: r[1]); after = [r for r in rows if r[0] > hit[0]]
print(f"{name:20s} dt={dt:g} hit at {hit[0]*1e3:.1f} ms | peak {pk[1]:.0f} N at {pk[0]*1e3:.1f} ms | impulse first 20 ms={sum(r[1] for r in rows if hit[0] <= r[0] < hit[0]+.02)*dt:.3f} Ns | rebound max z={max(r[5] for r in after):.2f} mm | max tilt={max(r[4] for r in rows):.3f} deg | last 1 s F mean={F.mean():.3f} min={F.min():.3f} max={F.max():.3f} end z={rows[-1][5]:.2f}")
json.dump(rows, open(f"/work/results/step1_{name}.json", "w"))
