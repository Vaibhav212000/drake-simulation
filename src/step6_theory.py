"""Step 6b: compare the slow insertions with theory calculated by hand.

  ./run.sh python src/step6_theory.py      reads results/step6_*.csv, writes docs/step6/theory_check.png and results/step6_theory.json

The phases (approach, chamfer, one-point, two-point contact) and the tilt rule follow Whitney's MIT 2.875 slides, "Rigid Part Mating".
The forces are worked out here from sliding friction and the hand's springs.
"""
import json, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
K, KR = 1000.0, 50.0                                   # hand: sideways spring N/m, tilt spring N m/rad
HALF, R, GAP, C, A = 0.05, 0.0100075, 0.00025, 0.0035, np.radians(15)     # peg half length, radius, gap, chamfer length (m) and angle
d, D, L = 2 * R, 2 * (R + GAP), HALF - C               # peg and hole width; L: from the hand's centre down to the chamfer

def ratio(mu): return (np.tan(A) + mu) / (1 - mu * np.tan(A))             # up-force / side force while the chamfer slides
def side(off, r): return (off - GAP) / (1 / K + L * (L - R * r) / KR)     # side force needed to bend the two springs until the peg fits
def jam(t): u = (D - d * np.cos(t)) / np.sin(t); return 1e3 * ((u + C) * np.cos(t) - R * np.sin(t))   # tip depth where both sides touch, mm
def load(name): return np.loadtxt(f"/work/results/step6_{name}.csv", delimiter=",", skiprows=1)        # time hand tip side up tip_x tilt
def peak(q): return q[q[:, 5] > GAP * 1e3 + 0.01][-50:, 4].max()          # highest push just before the chamfer has slid in

rows, tilts, worst = [], [], 0
print("chamfer sliding in       theory    sim")
for name, off, mu in (("0.6mm", .6, .42), ("0.8mm", .8, .42), ("1mm", 1., .42), ("1mm_friction0.3", 1., .21), ("1mm_friction0", 1., 0.)):
    r = ratio(mu); theory, sim = side(off / 1e3, r) * r, peak(load("push_" + name)); worst = max(worst, abs(sim / theory - 1))
    rows.append((f"{off:g} mm\nµ {mu:g}", theory, sim)); print(f"{off} mm, sliding friction {mu:<5} {theory:6.3f} {sim:6.3f} N  {100 * (sim / theory - 1):+.1f}%")
print("tilted, both sides touch")
for t in (2.5, 3, 4, 5):
    q = load(f"tilt_{t:g}"); sim, theory = -q[(q[:, 2] < -4) & (q[:, 4] > 1)][0, 2], jam(np.radians(t)); worst = max(worst, abs(sim / theory - 1))
    tilts.append((t, sim)); print(f"{t} degrees                  {theory:6.2f} {sim:6.2f} mm  {100 * (sim / theory - 1):+.1f}%")
cause = {n: peak(load("push_1mm_" + n)) for n in ("damped_fast", "damped_slow", "undamped_fast")}
json.dump(dict(chamfer=[r[1:] for r in rows], worst=worst, **cause), open("/work/results/step6_theory.json", "w"))
print("why step 4 was too high, 1 mm off:", ", ".join(f"{n.replace('_', ' ')} {v:.2f} N" for n, v in cause.items()), f"| theory {rows[2][1]:.2f} N")
print(("  ok   " if worst < 0.06 else "  FAIL ") + f" every simulation is within 6% of the theory (largest difference {100 * worst:.1f}%)")

plt.rcParams.update({"font.size": 13, "axes.spines.top": False, "axes.spines.right": False}); B, G = "#1566b0", "#9aa5b1"
fig, (x, y) = plt.subplots(1, 2, figsize=(14, 6), width_ratios=[1.25, 1]); i = np.arange(len(rows))
for o, k, c, l in ((-.2, 1, G, "theory"), (.2, 2, B, "simulation")):
    v = [w[k] for w in rows]; x.bar(i + o, v, .37, color=c, label=l)
    for p, z in zip(i, v): x.text(p + o, z + .008, f"{z:.2f}", ha="center", fontsize=12)
x.set(xticks=i, xticklabels=[w[0] for w in rows], ylabel="push needed (N)"); x.set_title("Chamfer sliding on the edge: highest push", loc="left", weight="bold"); x.legend(frameon=False, loc="upper left")
t = np.linspace(2.3, 5.3, 100); y.plot(t, jam(np.radians(t)), color=G, lw=3, label="theory"); y.scatter(*zip(*tilts), color=B, s=90, zorder=3, label="simulation")
y.set(xlabel="tilt (degrees)", ylabel="depth where it starts to jam (mm)", ylim=(0, 20)); y.set_title("Tilted peg: where both sides touch", loc="left", weight="bold"); y.legend(frameon=False); y.grid(axis="y", alpha=.25)
fig.tight_layout(); fig.savefig("/work/docs/step6/theory_check.png", dpi=100)
