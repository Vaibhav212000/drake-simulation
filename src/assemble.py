"""Step 8: CAD in, pass/fail report out.

  ./run.sh python src/assemble.py PIN.step BOARD.step NAME [--offset 1.0 --tilt 1.0 --push 20]

--offset and --tilt: how far off the robot may be (mm, degrees). --push: the hardest it may push (N).
"""
import argparse, json, multiprocessing as mp, sys, time
from pathlib import Path
import numpy as np
from pydrake.all import (AddCompliantHydroelasticProperties, AddContactMaterial, AddMultibodyPlant, AddRigidHydroelasticProperties, CoulombFriction, DiagramBuilder,
                         Mesh, MultibodyPlantConfig, ProximityProperties, RigidTransform, RotationMatrix, Simulator, SpatialInertia, UnitInertia)
from hand import K, add_hand
G, DT, SPEED, START, RHO = 9.81, 5e-4, 0.010, 0.002, 7850.      # hand speed m/s, start height m, steel kg/m^3 (assumed: STEP files don't say)
TOOL_M, TOOL_I = 0.3, 2e-4                                      # gripper that holds the pin, kg and kg m^2 (assumed)

def insert(job):
    """Push the pin in once. offset = (x, y) mm, tilt = (about x, about y) degrees."""
    folder, info, offset, tilt, push, keep = job; L, depth = info["length"] / 1e3, info["depth"] / 1e3
    b = DiagramBuilder(); plant, sg = AddMultibodyPlant(MultibodyPlantConfig(time_step=DT, contact_model="hydroelastic"), b)
    def props(rigid):
        p = ProximityProperties(); AddContactMaterial(0.0, None, CoulombFriction(0.6, 0.42), p)      # contact damping off, see step 6
        AddRigidHydroelasticProperties(p) if rigid else AddCompliantHydroelasticProperties(0.01, 1e11, p); return p
    m = info["pin_volume"] * 1e-9 * RHO; r = info["pin_d"] / 2e3; i = m * (3 * r * r + L * L) / 12 + TOOL_I; M = m + TOOL_M
    pin = plant.AddRigidBody("pin", SpatialInertia(M, np.zeros(3), UnitInertia(i / M, i / M, (m * r * r / 2 + TOOL_I) / M)))      # origin at the pin's middle
    plant.RegisterCollisionGeometry(pin, RigidTransform([0, 0, -L / 2]), Mesh(f"{folder}/pin.obj"), "pin", props(False))
    plant.RegisterCollisionGeometry(plant.world_body(), RigidTransform(), Mesh(f"{folder}/board.obj"), "board", props(True)); plant.Finalize()
    t = np.radians(np.linalg.norm(tilt)); R = RotationMatrix() if t == 0 else RotationMatrix(__import__("pydrake.common.eigen_geometry", fromlist=["AngleAxis"]).AngleAxis(t, np.array([*tilt, 0]) / np.linalg.norm(tilt)))
    lean = R @ np.array([0, 0, L / 2]); off = np.array([*offset, 0]) / 1e3; low = -depth - 0.0005 - push * 1.25 / K[2]
    goal = lambda time: off + [0, 0, max(START - SPEED * time, low)] + lean
    hand = add_hand(b, plant, pin, lambda time: goal(time) + [0, 0, M * G / K[2]]); hand.R = R      # the robot carries the weight itself
    sim = Simulator(b.Build()); c = plant.GetMyMutableContextFromRoot(sim.get_mutable_context()); plant.SetFreeBodyPose(c, pin, RigidTransform(R, goal(0)))
    port = plant.get_contact_results_output_port(); rows = []; hit = None; result = "stuck"
    for k in range(1, int((START - low) / SPEED / DT) + 200):
        sim.AdvanceTo(k * DT); q = port.Eval(c); f = np.zeros(3)
        for j in range(q.num_hydroelastic_contacts()):
            h = q.hydroelastic_contact_info(j); g = h.F_Ac_W().translational(); f += g if plant.GetBodyFromFrameId(sg.model_inspector().GetFrameId(h.contact_surface().id_M())) == pin else -g
        X = plant.EvalBodyPoseInWorld(c, pin); tip = X.multiply([0, 0, -L / 2]) * 1e3; a = X.rotation().matrix()[:, 2]
        if hit is None and f[2] > 0: hit = k
        rows.append([k * DT, *tip, *a, f[2], np.hypot(f[0], f[1])])
        if tip[2] < -depth * 1e3: result = "in"; break
        if f[2] > push and k > hit + 40: break                                                     # skip the first 20 ms touch spike
    A = np.array(rows); s = (hit or 0) + 40; peak = A[s:, 7].max() if len(A) > s else 0.0; z = -A[-1, 3]
    why = "" if result == "in" else ("tip sits on the edge" if z < 0.3 else "stuck while the chamfer slides" if z < info["chamfer_h"] else "jammed inside")
    return dict(offset=list(offset), tilt=list(tilt), ok=result == "in", push=float(peak), depth=float(z), why=why, curve=[[round(float(v), 4) for v in r] for r in rows[::20]] if keep else None)

def limit(job):
    """Largest offset or tilt that still goes in."""
    folder, info, what, push = job; a, b, step = (0.0, 3.0, .02) if what == "offset" else (0.0, 6.0, .06)
    while b - a > step:
        m = (a + b) / 2; r = insert((folder, info, (m, 0) if what == "offset" else (0, 0), (0, m) if what == "tilt" else (0, 0), push, False)); a, b = (m, b) if r["ok"] else (a, m)
    return what, round((a + b) / 2, 2)

def cases(o, t):
    d = o / 2 ** .5
    return [("Perfect", (0, 0), (0, 0)), ("Off to the right", (o, 0), (0, 0)), ("Off to the left", (-o, 0), (0, 0)), ("Off to the back", (0, o), (0, 0)), ("Off diagonally", (d, d), (0, 0)),
            ("Tilted", (0, 0), (0, t)), ("Off and tilted one way", (o, 0), (0, t)), ("Off and tilted the other way", (o, 0), (0, -t))]

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("pin"); ap.add_argument("board"); ap.add_argument("name")
    ap.add_argument("--offset", type=float, default=1.0); ap.add_argument("--tilt", type=float, default=1.0); ap.add_argument("--push", type=float, default=20.0); ap.add_argument("--nolimits", action="store_true"); a = ap.parse_args()
    from cad_in import read
    t0 = time.time(); folder = f"/work/results/{a.name}"; info = read(a.pin, a.board, folder); C = cases(a.offset, a.tilt)
    with mp.get_context("spawn").Pool(4) as pool:
        lim = None if a.nolimits else pool.map_async(limit, [(folder, info, w, a.push) for w in ("offset", "tilt")])
        res = pool.map(insert, [(folder, info, o, t, a.push, True) for _, o, t in C], 1); lim = dict(lim.get()) if lim else {}
    for (n, _, _), r in zip(C, res): r["name"] = n
    out = dict(info=info, offset=a.offset, tilt=a.tilt, push=a.push, limits=lim, cases=res, passed=all(r["ok"] for r in res), seconds=round(time.time() - t0)); json.dump(out, open(f"{folder}/result.json", "w")); from report import page; open(f"{folder}/report.html", "w").write(page(out))
    print("PASS" if out["passed"] else "FAIL", "limits", lim, out["seconds"], "s")
    for r in res: print(f"  {'ok  ' if r['ok'] else 'FAIL'} {r['name']:30} push {r['push']:6.2f} N  depth {r['depth']:.2f} mm  {r['why']}")
