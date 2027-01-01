"""Step 6: slow insertions to compare with theory. Hand at 2 or 5 mm/s, contact damping off.

  ./run.sh python src/step6_runs.py      writes results/step6_*.csv (takes a few minutes)
"""
import os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

push = dict(speed=2, damping=0, dt=0.0002, depth=4.5)       # straight but off-centre: only the chamfer matters
tilt = dict(speed=5, damping=0, depth=24)                   # centred but tilted: goes deeper until both sides touch
RUNS = {"push_0.6mm": dict(push, offset=0.6), "push_0.8mm": dict(push, offset=0.8), "push_1mm": dict(push, offset=1),
        "push_1mm_friction0.3": dict(push, offset=1, friction=0.3), "push_1mm_friction0": dict(push, offset=1, friction=0),
        "push_1mm_damped_fast": dict(offset=1, depth=4.5), "push_1mm_damped_slow": dict(offset=1, depth=4.5, speed=2), "push_1mm_undamped_fast": dict(offset=1, depth=4.5, damping=0),
        "tilt_2.5": dict(tilt, tilt=2.5), "tilt_3": dict(tilt, tilt=3), "tilt_4": dict(tilt, tilt=4), "tilt_5": dict(tilt, tilt=5)}

def run(item):
    name, case = item
    cmd = [sys.executable, "/work/src/insert.py", "hole", "--fast", "--save", f"step6_{name}"] + [x for k, v in case.items() for x in (f"--{k}", str(v))]
    out = subprocess.run(cmd, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1"})
    line = [l for l in out.stdout.splitlines() if l.startswith("JSON")]
    if not line: sys.exit(f"{name} failed:\n{out.stderr[-500:]}")
    print(name, line[0][4:])

with ThreadPoolExecutor(6) as pool: list(pool.map(run, RUNS.items()))
