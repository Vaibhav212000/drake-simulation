"""Step 2a: drop the steel peg with both contact models and save the force at every time step.

  ./run.sh python src/step2_force_log.py      writes results/step2_point.csv and step2_hydroelastic.csv
"""
import csv
from multiprocessing import Pool
import numpy as np
from pydrake.all import (AddMultibodyPlant, DiagramBuilder, MultibodyPlantConfig, Parser,
                         RigidTransform, Simulator)
DT, T, G = 0.001, 5.0, 9.81

def run(contact):
    builder = DiagramBuilder()
    plant, _ = AddMultibodyPlant(MultibodyPlantConfig(time_step=DT, contact_model=contact), builder)
    parser = Parser(builder); parser.AddModels("/work/models/plate.sdf"); parser.AddModels("/work/models/peg.sdf")
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("plate_link")); plant.Finalize()
    peg = plant.GetBodyByName("peg_link")
    plant.SetDefaultFloatingBaseBodyPose(peg, RigidTransform([0, 0, 0.065]))
    sim = Simulator(builder.Build()); ctx = plant.GetMyContextFromRoot(sim.get_context())
    port, mass = plant.get_contact_results_output_port(), peg.get_mass(ctx)
    com = peg.CalcCenterOfMassInBodyFrame(ctx)
    rows, v_old = [], 0.0
    for k in range(1, round(T / DT) + 1):
        sim.AdvanceTo(k * DT)
        r = port.Eval(ctx)
        f = abs(sum(r.point_pair_contact_info(i).contact_force()[2] for i in range(r.num_point_pair_contacts()))
                + sum(r.hydroelastic_contact_info(i).F_Ac_W().translational()[2] for i in range(r.num_hydroelastic_contacts())))
        X, V = plant.EvalBodyPoseInWorld(ctx, peg), plant.EvalBodySpatialVelocityInWorld(ctx, peg)
        v = V.Shift(X.rotation() @ com).translational()[2]           # speed of the centre of mass
        rows.append([k * DT, f, mass * ((v - v_old) / DT + G), v])   # force logged, force Newton needs, speed
        v_old = v
    with open(f"/work/results/step2_{contact}.csv", "w", newline="") as h:
        w = csv.writer(h); w.writerow(["time_s", "force_N", "newton_N", "speed_m_s"]); w.writerows(rows)
    a = np.array(rows); hit = int(np.argmax(a[:, 1] > 0)); late = a[a[:, 0] > 1]
    land = slice(hit, hit + 100); W = mass * G
    impulse, expected = a[land, 1].sum() * DT, mass * (a[hit + 99, 3] - a[hit - 1, 3]) + W * 100 * DT
    off = np.where(np.abs(a[:, 1] - W) > .02 * W)[0]                   # steps more than 2 % away from the weight
    settled = f"within 2 % of weight from {a[off[-1], 0]:.3f} s" if off[-1] < len(a) - 1 else "still more than 2 % off at the end"
    ok = {"average force equals weight": abs(late[:, 1].mean() - W) < .001 * W,
          "every step obeys Newton": np.max(np.abs(a[:, 1] - a[:, 2])) < .01,
          "landing impulse matches": abs(impulse - expected) < .01 * expected}
    return (f"{contact}: weight {W:.4f} N | rest mean {late[:,1].mean():.4f} min {late[:,1].min():.4f} max {late[:,1].max():.4f} | "
            f"lands at {a[hit,0]*1e3:.0f} ms, speed {-a[hit-1,3]:.4f} m/s, peak {a[:,1].max():.1f} N | impulse {impulse:.4f} vs {expected:.4f} N s | "
            f"worst Newton error {np.max(np.abs(a[:,1]-a[:,2])):.2e} N | {settled}\n" + "\n".join(("  ok    " if v else "  FAIL  ") + n for n, v in ok.items()))

if __name__ == "__main__":
    with Pool(2) as p:
        print("\n".join(p.map(run, ["point", "hydroelastic"])))
