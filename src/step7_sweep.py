"""Step 7: change one setting at a time. How much offset and how much tilt can the peg still take?

  ./run.sh python src/step7_sweep.py 0      also 1 and 2: three parts that can run side by side (NO_PORT=1)

Writes results/step7_*.json. The hand moves at 10 mm/s with contact damping off, see step 6.
"""
import json, sys
from concurrent.futures import ThreadPoolExecutor
from step5_sweep import run

BASE = dict(damping=0, speed=10)
CASES = [{}] + [dict(gap=g) for g in (0.1, 0.05, 0.02)] + [dict(friction=f) for f in (0.1, 0.3, 0.9)] + [dict(dt=t) for t in (0.0002, 0.001)]
SEARCH = {"offset": (0.5, 1.9, 0.02, 5), "tilt": (0.0, 4.0, 0.06, 24)}       # from, to, stop when this close, depth that counts as in (mm)

def limit(job):                       # halve the range until the largest value that still goes in is known
    case, what = job; good, bad, close, depth = SEARCH[what]
    while bad - good > close:
        middle = round((good + bad) / 2, 4)
        if run({**BASE, **case, what: middle, "depth": depth})["ok"]: good = middle
        else: bad = middle
    return dict(case=case, what=what, limit=round((good + bad) / 2, 3))

part = int(sys.argv[1]); jobs = [(c, w) for c in CASES for w in ("tilt", "offset")][part::3]
with ThreadPoolExecutor(3) as pool: result = list(pool.map(limit, jobs))
json.dump(result, open(f"/work/results/step7_{part}.json", "w"))
for r in result: print(r["case"] or "normal", r["what"], r["limit"])
