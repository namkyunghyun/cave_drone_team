"""Run every gain case on every seed, two simulators at a time (three ran out of memory).

    <cave-drone python> experiments/pid_gains/sweep.py
Runs already finished (out/<case>_s<seed>.json exists) are skipped, so it can be restarted.
"""
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "experiments" / "pid_gains" / "out"
CASES = {               # name: (KP, KI, KD)
    "A_P0.5": (0.5, 0.0, 0.0),
    "B_P0.8": (0.8, 0.0, 0.0),    # team1_pid as committed
    "C_P1.2": (1.2, 0.0, 0.0),
    "D_PD0.1": (0.8, 0.0, 0.1),
    "E_PD0.3": (0.8, 0.0, 0.3),
    "F_PID": (0.8, 0.05, 0.1),
}
SEEDS = [0, 3]
PARALLEL = 2
STAGGER_S = 20          # do not load two maps at the same moment

jobs = [(c, g, s) for s in SEEDS for c, g in CASES.items() if not (OUT / f"{c}_s{s}.json").exists()]
print(f"{len(jobs)} runs to go", flush=True)
running = []
while jobs or running:
    running = [(p, n) for p, n in running if p.poll() is None]
    if jobs and len(running) < PARALLEL:
        c, (kp, ki, kd), s = jobs.pop(0)
        log = open(OUT.parent / f"stderr_{c}_s{s}.txt", "w")
        p = subprocess.Popen([sys.executable, str(ROOT / "experiments/pid_gains/run_case.py"),
                              c, str(kp), str(ki), str(kd), str(s)], cwd=ROOT, stdout=subprocess.DEVNULL, stderr=log)
        running.append((p, f"{c}_s{s}"))
        print(time.strftime("%H:%M:%S"), "start", f"{c}_s{s}", flush=True)
        time.sleep(STAGGER_S)
        continue
    time.sleep(5)
print("done", flush=True)
for f in sorted(OUT.glob("*.json")):
    print(f.read_text().replace("\n", ""))
