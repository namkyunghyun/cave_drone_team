"""Run agents.team1 on several seeds, two at a time; finished seeds (runs/slam/<tag>_s<seed>.json) are skipped.

    <cave-drone python> runs/slam/batch.py <tag> <seed> [<seed> ...]
"""
import subprocess, sys, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
tag, seeds = sys.argv[1], [int(s) for s in sys.argv[2:]]
out = ROOT / "runs" / "slam"
jobs = [s for s in seeds if not (out / f"{tag}_s{s}.json").exists()]
log = open(out / f"{tag}_batch.log", "a")
running = []
while jobs or running:
    running = [p for p in running if p.poll() is None]
    if jobs and len(running) < 2:
        s = jobs.pop(0)
        err = open(out / f"{tag}_s{s}.err", "w")
        running.append(subprocess.Popen([sys.executable, str(out / "run_slam.py"), str(s), "0", f"{tag}_s{s}"],
                                        cwd=ROOT, stdout=err, stderr=subprocess.STDOUT))
        print(time.strftime("%H:%M:%S"), "start seed", s, file=log, flush=True)
        time.sleep(20)
        continue
    time.sleep(5)
print(time.strftime("%H:%M:%S"), "done", file=log, flush=True)
