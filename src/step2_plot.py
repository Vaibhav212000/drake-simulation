"""Step 2b: plot the saved forces. Two charts, because the landing is 30 times bigger than the resting force.

  ./run.sh python src/step2_plot.py      reads results/step2_*.csv, writes docs/step2/force_comparison.png
"""
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
D = {m: np.genfromtxt(f"/work/results/step2_{m}.csv", delimiter=",", skip_header=1) for m in ("point", "hydroelastic")}
STYLE = {"point": ("#c1121f", "Point contact"), "hydroelastic": ("#1566b0", "Hydroelastic contact")}
W = 0.246196 * 9.81
plt.rcParams.update({"font.size": 11, "axes.edgecolor": "#8a939e", "xtick.color": "#4a525c", "ytick.color": "#4a525c"})
fig, (a, b) = plt.subplots(1, 2, figsize=(12, 4.8), gridspec_kw={"width_ratios": [1, 1.9]})
for m, (c, name) in STYLE.items():
    t, f = D[m][:, 0], D[m][:, 1]
    a.plot(t * 1e3, f, color=c, lw=2, marker="o", ms=5, mec="white", mew=.8, label=name); b.plot(t, f, color=c, lw=1.2 if m == "point" else 2, label=name)
a.set(xlim=(28, 60), ylim=(0, 88), xlabel="time after release (ms)", ylabel="force on the plate (N)"); a.set_title("Landing: both models spike", loc="left", weight="bold")
b.set(xlim=(.1, 5), ylim=(1.5, 6), xlabel="time after release (s)"); b.set_title("Resting: only point contact wobbles", loc="left", weight="bold")
for x in (a, b):
    x.axhline(W, color="#4a525c", lw=1.5, ls=(0, (6, 4)), zorder=1); x.grid(axis="y", color="#e3e7ec", lw=1); x.set_axisbelow(True); x.spines[["top", "right"]].set_visible(False)
b.annotate(f"peg's weight, {W:.3f} N", (5, W), xytext=(0, -16), textcoords="offset points", ha="right", color="#4a525c")
b.legend(frameon=False, loc="upper right"); fig.tight_layout(); fig.savefig("/work/docs/step2/force_comparison.png", dpi=130)
