"""One run of the gain sweep.

    python experiments/pid_gains/run_case.py <case> <kp> <ki> <kd> <seed>

Writes experiments/pid_gains/out/<case>_s<seed>.json (simulator result) and
experiments/pid_gains/out/<case>_s<seed>.{csv,jsonl} (team1_pid log, per-tick trace).
"""
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
os.chdir(ROOT)

case, kp, ki, kd, seed = sys.argv[1], *map(float, sys.argv[2:5]), int(sys.argv[5])
OUT = ROOT / "experiments" / "pid_gains" / "out"
OUT.mkdir(parents=True, exist_ok=True)
os.environ.update(PID_KP=str(kp), PID_KI=str(ki), PID_KD=str(kd), PID_TRACE=str(OUT / f"{case}_s{seed}.jsonl"))

import agents.team1_pid as base                       # noqa: E402
base.LOG = OUT / f"{case}_s{seed}.csv"                # this process only; the file is untouched
from experiments.pid_gains.gain_agent import Agent    # noqa: E402
from cavesim.config import SimConfig                  # noqa: E402
from cavesim.sim import run_mission                   # noqa: E402

r = run_mission("maps/rescue_easy", Agent, n_drones=1, lidar="lite", seed=seed,
                cfg=SimConfig(target_error_m=0.0))
keys = ["success", "lap_time_s", "rescued_at_s", "crashed", "crash_cause", "battery_dead",
        "out_of_course", "collisions", "worst_hit_ms"]
res = {"case": case, "kp": kp, "ki": ki, "kd": kd, "seed": seed, **{k: r.get(k) for k in keys}}
(OUT / f"{case}_s{seed}.json").write_text(json.dumps(res, default=str, indent=1))
print(json.dumps(res, default=str))
