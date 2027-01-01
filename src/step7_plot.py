"""Step 7b: one bar per setting, for tilt and for offset.

  ./run.sh python src/step7_plot.py      reads results/step7_0.json to step7_2.json, writes docs/step7/what_matters.png
"""
import json, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.size": 13, "axes.spines.top": False, "axes.spines.right": False, "axes.spines.bottom": False})
L = {(json.dumps(r["case"]), r["what"]): r["limit"] for i in range(3) for r in json.load(open(f"/work/results/step7_{i}.json"))}
rows = [("Normal", {}), ("Gap 0.1 mm", {"gap": 0.1}), ("Gap 0.05 mm", {"gap": 0.05}), ("Gap 0.02 mm", {"gap": 0.02}), ("Friction 0.1", {"friction": 0.1}), ("Friction 0.3", {"friction": 0.3}),
        ("Friction 0.9", {"friction": 0.9}), ("Time step 0.2 ms", {"dt": 0.0002}), ("Time step 1 ms", {"dt": 0.001})]
y = [0, 1.5, 2.5, 3.5, 5, 6, 7, 8.5, 9.5]
fig, ax = plt.subplots(1, 2, figsize=(14, 6), sharey=True)
for a, what, title, form in ((ax[0], "tilt", "Most tilt that still goes in (degrees)", "{:.2f}°"), (ax[1], "offset", "Most offset that still goes in (mm)", "{:.2f}")):
    v = [L[json.dumps(c), what] for _, c in rows]
    a.barh(y, v, 0.7, color=["#1566b0" if i == 0 else "#8db6da" for i in range(len(v))])
    for p, x in zip(y, v): a.text(x + max(v) * 0.012, p, form.format(x), va="center", bbox=dict(fc="white", ec="none", pad=1.5), zorder=3)
    a.axvline(v[0], color="#555", ls="--", lw=1); a.set_xticks([]); a.set_xlim(0, max(v) * 1.15); a.set_title(title, loc="left", weight="bold"); a.tick_params(length=0)
ax[0].set_yticks(y, [n for n, _ in rows]); ax[0].invert_yaxis()
fig.tight_layout(); fig.savefig("/work/docs/step7/what_matters.png", dpi=100)
