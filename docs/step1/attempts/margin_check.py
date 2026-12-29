"""Static check: push the peg a known depth into the plate and read the force. No dynamics."""
import re, sys
import numpy as np
from pydrake.all import *
def force(kind, margin, depth, E="1e8", dt=1e-3):
    s = open("/work/models/peg.sdf").read().replace("<uri>peg.obj", "<uri>file:///work/models/peg.obj")
    s = re.sub(r"(<drake:hydroelastic_modulus>)[^<]*", r"\g<1>" + E, s); s = re.sub(r"(<drake:hydroelastic_margin>)[^<]*", r"\g<1>" + str(margin), s)
    if kind == "cylinder":
        s = re.sub(r"<mesh>.*?</mesh>", "<cylinder><radius>0.0100075</radius><length>0.1</length></cylinder>", s)
        s = s.replace("<drake:compliant_hydroelastic/>", "<drake:compliant_hydroelastic/><drake:mesh_resolution_hint>0.002</drake:mesh_resolution_hint>")
    b = DiagramBuilder(); plant, sg = AddMultibodyPlant(MultibodyPlantConfig(time_step=dt, contact_model="hydroelastic"), b)
    p = Parser(b); p.AddModels("/work/models/plate.sdf"); p.AddModelsFromString(s, "sdf"); plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link")); plant.Finalize()
    d = b.Build(); c = d.CreateDefaultContext(); pc = plant.GetMyMutableContextFromRoot(c)
    plant.SetFreeBodyPose(pc, plant.GetBodyByName("peg_link"), RigidTransform([0, 0, .06 - depth]))
    q = sg.get_query_output_port().Eval(sg.GetMyContextFromRoot(c)); S = q.ComputeContactSurfaces(HydroelasticContactRepresentation.kPolygon)
    if not S: return "no surface"
    x = S[0]; n = x.num_faces(); area = x.total_area()
    F = sum(x.area(i) * x.poly_e_MN().Evaluate(i, x.centroid(i)) for i in range(n)) if hasattr(x.poly_e_MN(), "Evaluate") else float("nan")
    return f"faces={n} area={area*1e6:.1f} mm2 force={F:.3f} N"
for k in ("mesh", "cylinder"):
    for m in (0, 1e-5, 1e-4):
        for dep in (5e-6, 5e-5, 4e-4):
            try: r = force(k, m, dep)
            except Exception as e: r = f"{type(e).__name__}: {str(e)[:150]}"
            print(f"{k:8s} margin={m:g} depth={dep*1e3:.3f} mm: {r}", flush=True)
