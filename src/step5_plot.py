"""Step 5b: the push needed at each offset, and the map of offset and tilt.

  ./run.sh python src/step5_plot.py      reads results/step5_offset.json and step5_tilt.json, writes docs/step5/limits.png
"""
import json, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.size": 13, "axes.spines.top": False, "axes.spines.right": False})
B, R = "#1566b0", "#c1121f"
o, t = (json.load(open(f"/work/results/step5_{n}.json")) for n in ("offset", "tilt"))
fig, (a, b) = plt.subplots(1, 2, figsize=(14, 6.2), width_ratios=[1, 1.15])
for ok, c, m, l in ((True, B, "o", "goes in"), (False, R, "X", "stuck (stopped at 20 N)")):
    a.scatter([r["offset"] for r in o if r["ok"] == ok], [min(r["peak_N"], 20) for r in o if r["ok"] == ok], c=c, marker=m, s=75, label=l, zorder=3)
    b.scatter([r["offset"] for r in t if r["ok"] == ok], [r["tilt"] for r in t if r["ok"] == ok], c=c, marker=m, s=130, label=l.split(" (")[0])
a.axvline(1.19, color="#555", ls="--", lw=1.2); a.text(1.16, 11, "limit from\ngeometry\n1.19 mm", ha="right", color="#444")
a.set(xlabel="offset (mm)", ylabel="highest push needed (N)", ylim=(-0.6, 22)); a.set_title("Straight peg", loc="left", weight="bold"); a.grid(axis="y", alpha=.25)
b.set(xlabel="offset of the tip (mm)", ylabel="tilt (degrees)", ylim=(-0.3, 3.4)); b.set_title("Tilted peg, to 24 mm of the 25 mm depth", loc="left", weight="bold")
a.legend(frameon=False, loc="upper left"); b.legend(frameon=False, loc="upper center", bbox_to_anchor=(.5, -.13), ncol=2)
fig.tight_layout(); fig.savefig("/work/docs/step5/limits.png", dpi=100)
