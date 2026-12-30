"""Step 4b: where the peg ends up, and the force on the way: centred, 1 mm off, 2 mm off.

  ./run.sh python src/step4_plot.py      reads results/step4_hole_hydroelastic_*mm_1e11.csv, writes docs/step4/hole_three_cases.png
"""
import csv, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.size": 12, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(2, 3, figsize=(12, 9), height_ratios=[1.5, 1])
R, r, C, G, D = 10.0075, 9.0697, 3.5, 0.25, 25
for j, (o, title) in enumerate((("0", "Centred: goes in"), ("1", "1 mm off: slides in"), ("2", "2 mm off: stuck on the edge"))):
    d = {k: np.array(v, float) for k, v in zip(*[(lambda q: (q[0], list(zip(*q[1:]))))(list(csv.reader(open(f"/work/results/step4_hole_hydroelastic_{o}mm_1e11.csv"))))][0])}
    a = ax[0, j]; x, z, t = d["tip_x_mm"][-1], d["tip_mm"][-1], np.radians(d["tilt_deg"][-1])
    P = np.array([[-r, 0], [r, 0], [R, C], [R, 60], [-R, 60], [-R, C]]); P = np.c_[P[:, 0]*np.cos(t) + P[:, 1]*np.sin(t) + x, -P[:, 0]*np.sin(t) + P[:, 1]*np.cos(t) + z]
    for s in (-1, 1): a.add_patch(plt.Rectangle((s*(R+G) - (30 if s < 0 else 0), -D), 30, D, fc="#9fb0c0"))
    a.add_patch(plt.Rectangle((-41, -D-6), 82, 6, fc="#7f91a3")); a.add_patch(plt.Polygon(P, fc="#d9772b"))
    a.set(xlim=(-28, 28), ylim=(-31, 45), aspect="equal"); a.axis("off"); a.set_title(title, fontsize=15, weight="bold", color="#c1121f" if o == "2" else "#1566b0")
    b = ax[1, j]; b.plot(d["time_s"], d["up_N"], color="#c1121f" if o == "2" else "#1566b0", lw=2); b.axhline(7.415, color="#555", ls="--", lw=1)
    b.set(ylim=(0, 62), xlim=(0, d["time_s"][-1]), xlabel="time (s)"); b.grid(axis="y", alpha=.25)
    b.text(.06, 9.3, "7.4 N", color="#555"); 
ax[1, 0].set_ylabel("up-force on the peg (N)")
fig.tight_layout(); fig.savefig("/work/docs/step4/hole_three_cases.png", dpi=110)
