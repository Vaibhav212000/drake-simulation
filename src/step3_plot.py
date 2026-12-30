"""Step 3b: plot the force while the hand lowers the peg and pushes.

  ./run.sh python src/step3_plot.py      reads results/step3_plate_*_1e11.csv, writes docs/step3/hand_force.png
"""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
D = {m: np.genfromtxt(f"/work/results/step3_plate_{m}_1e11.csv", delimiter=",", skip_header=1) for m in ("point", "hydroelastic")}
STYLE = {"point": ("#c1121f", "Point contact"), "hydroelastic": ("#1566b0", "Hydroelastic contact")}
GOAL = 0.246196 * 9.81 + 5
plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#8a939e", "xtick.color": "#4a525c", "ytick.color": "#4a525c"})
fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.8), gridspec_kw={"width_ratios": [1.5, 1]})
for m, (c, name) in STYLE.items():
    t, f = D[m][:, 0], D[m][:, 4]
    for x in (a, b): x.plot(t, f, color=c, lw=2 if m == "hydroelastic" else 1.4, label=name)
end = D["point"][-1, 0]
a.set(xlim=(0, end), ylim=(0, 9), xlabel="time (s)", ylabel="force on the plate (N)"); a.set_title("The force grows gently, then stays", loc="left", weight="bold")
b.set(xlim=(1.5, 1.53), ylim=(7.0, 7.8), xlabel="time (s)"); b.set_title("At rest, zoomed in on 0.03 s", loc="left", weight="bold")
for x in (a, b):
    x.axhline(GOAL, color="#4a525c", lw=1.5, ls=(0, (6, 4)), zorder=1); x.grid(axis="y", color="#e3e7ec", lw=1); x.set_axisbelow(True); x.spines[["top", "right"]].set_visible(False)
a.annotate(f"weight + push = {GOAL:.3f} N", (0, GOAL), xytext=(4, 6), textcoords="offset points", color="#4a525c")
a.annotate("first touch:\none time step", (.342, 4.6), xytext=(-8, 0), textcoords="offset points", ha="right", color="#4a525c")
a.legend(frameon=False, loc="lower right"); fig.tight_layout(); fig.savefig("/work/docs/step3/hand_force.png", dpi=130)
