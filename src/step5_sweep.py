"""Step 5: many insertions in parallel. Which offsets and tilts still go in?

  ./run.sh python src/step5_sweep.py offset      straight peg, 0 to 2 mm off
  ./run.sh python src/step5_sweep.py tilt        map of offset and tilt, to the full depth
  ./run.sh python src/step5_sweep.py limits      the exact limit, and how it moves when one setting changes

Writes results/step5_*.json. A run counts as "goes in" if it gets deep enough with no more than 20 N.
"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

WORKERS = 6

def run(case):
    cmd = [sys.executable, "/work/src/insert.py", "hole", "--fast"] + [x for k, v in case.items() for x in (f"--{k}", str(v))]
    out = subprocess.run(cmd, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1"})
    line = [l for l in out.stdout.splitlines() if l.startswith("JSON")]
    if not line: sys.exit(f"{case} failed:\n{out.stderr[-500:]}")
    return json.loads(line[0][4:])

def limit(case):                      # halve the range until the largest offset that goes in is known to 0.02 mm
    good, bad = 0.8, 2.0
    if not run({**case, "offset": good})["ok"] or run({**case, "offset": bad})["ok"]: return None
    while bad - good > 0.02:
        middle = round((good + bad) / 2, 4)
        if run({**case, "offset": middle})["ok"]: good = middle
        else: bad = middle
    return round((good + bad) / 2, 2)

if __name__ == "__main__":
    what = sys.argv[1]
    with ThreadPoolExecutor(WORKERS) as pool:
        if what == "offset":
            result = list(pool.map(run, [dict(offset=i / 10) for i in range(21)]))
            for r in result: print(f"{r['offset']} mm  {'goes in' if r['ok'] else 'STUCK  '}  {r['peak_N']:.2f} N")
        elif what == "tilt":
            result = list(pool.map(run, [dict(offset=i / 4, tilt=t, depth=24) for t in (0, 0.5, 1, 1.5, 2, 3) for i in range(-6, 7)]))
            for t in sorted({r["tilt"] for r in result}): print(f"{t} deg  " + " ".join("o" if r["ok"] else "X" for r in result if r["tilt"] == t))
        elif what == "limits":
            cases = [{}, dict(modulus="1e10"), dict(modulus="1e12"), dict(friction=0.3), dict(friction=0.1), dict(dt=0.00025), dict(contact="point")]
            result = [dict(case=c, limit_mm=l) for c, l in zip(cases, pool.map(limit, cases))]
            for r in result: print(r["case"] or "normal", "limit", r["limit_mm"], "mm")
        else: sys.exit(__doc__)
    json.dump(result, open(f"/work/results/step5_{what}.json", "w"))
