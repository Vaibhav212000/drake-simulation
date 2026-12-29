"""Attempt 1: the obvious plot, everything on one chart."""
import csv, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
for m in ("point", "hydroelastic"):
    r = list(csv.DictReader(open(f"/work/results/step2_{m}.csv"))); plt.plot([float(x["time_s"]) for x in r], [float(x["force_N"]) for x in r], label=m)
plt.legend(); plt.xlabel("time (s)"); plt.ylabel("force (N)"); plt.savefig("/work/docs/step2/attempts/attempt1.png", dpi=80)
