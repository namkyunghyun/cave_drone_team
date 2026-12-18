"""Run agents.team1 over several maps and seeds, SUITE_N (default 2) simulators at a time, then print one table.

    <cave-drone python> runs/slam/suite.py <tag> <map>:<seed> [<map>:<seed> ...]
    e.g. runs/slam/suite.py val1 rescue_hard:0 course_gen101:0 course_gen102:0

Results: runs/slam/<tag>_<map>_s<seed>.json (finished ones are skipped), agent output in .err.
SLAM_ABORT is passed through (default 600,900 in run_slam.py).
"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "runs" / "slam"
tag0 = sys.argv[1]
N = int(os.environ.get("SUITE_N", "2"))    # simulators at a time (each ~0.5 GB RAM, several cores)
# [tag=]map:seed[:terr]  (terr = survivor coordinate error, m; tag other than the suite's: snapshots/team1_<tag>.py)
items = []
for a in sys.argv[2:]:
    t, _, rest = a.rpartition("=")
    a = rest.split(":")
    # 4th field "na": no early abort (SLAM_ABORT=0), name gets "_na"
    m = a[0] + ("_na" if len(a) > 3 and a[3] == "na" else "")
    items.append((t or tag0, m, a[1], a[2] if len(a) > 2 else "0"))
name = lambda t, m, s, e="0": f"{t}_{m}_s{s}" + (f"_e{e}" if e != "0" else "")
# SUITE_WAIT=a.json,b.json: runs started elsewhere hold the two slots until these exist
for w in filter(None, os.environ.get("SUITE_WAIT", "").split(",")):
    while not (OUT / w).exists():
        time.sleep(10)
jobs = [it for it in dict.fromkeys(items) if not (OUT / f"{name(*it)}.json").exists()]   # (after the wait: done ones skipped; no repeats)
tag = tag0
log = open(OUT / f"{tag}_suite.log", "a")
running = []
while jobs or running:
    running = [p for p in running if p.poll() is None]
    # SUITE_BUSY=a.json,...: runs started elsewhere each hold a slot until their result exists
    busy = sum(not (OUT / w).exists() for w in filter(None, os.environ.get("SUITE_BUSY", "").split(",")))
    if jobs and len(running) + busy < N:
        t, m, s, e = jobs.pop(0)
        env = dict(os.environ, SLAM_MAP=m.removesuffix("_na"), SLAM_TERR=e)
        if m.endswith("_na"):
            env["SLAM_ABORT"] = "0"
        if t != tag0:
            env["SLAM_AGENT"] = str(OUT / "snapshots" / f"team1_{t}.py")
        err = open(OUT / f"{name(t, m, s, e)}.err", "w")
        run = "run_slam.py"
        if os.environ.get("SUITE_TRUTH"):     # also log the true state of the last part (diagnosis): <name>.truth
            run = "run_truth.py"
            env.update(TRUTH_OUT=str(OUT / f"{name(t, m, s, e)}.truth"), TRUTH_WIN="270,900", PYTHONPATH=str(ROOT))
        running.append(subprocess.Popen([sys.executable, str(OUT / run), s, "0", name(t, m, s, e)],
                                        cwd=ROOT, env=env, stdout=err, stderr=subprocess.STDOUT))
        print(time.strftime("%H:%M:%S"), "start", t, m, s, e, file=log, flush=True)
        time.sleep(20)
        continue
    time.sleep(5)

print(f"{'ver':<5}{'map':<18}{'seed':>5}{'ok':>4}{'lap s':>8}{'rescue s':>9}{'hits':>6}{'worst':>7}  note")
for t, m, s, e in items:
    f = OUT / f"{name(t, m, s, e)}.json"
    if not f.exists():
        print(f"{t:<5}{m + ('/e' + e if e != '0' else ''):<18}{s:>5}  (no result)")
        continue
    r = json.loads(f.read_text())
    errs = (OUT / f"{name(t, m, s, e)}.err").read_text(errors="replace").count("agent error")
    note = []
    if r.get("crashed"):
        note.append(f"crash {r.get('crash_cause')}")
    if r.get("battery_dead"):
        note.append("battery")
    if r.get("out_of_course"):
        note.append("out of course")
    if errs:
        note.append(f"{errs} agent errors")
    resc = list((r.get("rescued_at_s") or {}).values())
    print(f"{t:<5}{m + ('/e' + e if e != '0' else ''):<18}{s:>5}{'Y' if r['success'] else 'N':>4}{r['lap_time_s'] or '-':>8}"
          f"{resc[0] if resc else '-':>9}{r['collisions'][0]:>6}{r['worst_hit_ms'][0]:>7}  {', '.join(note)}")
print(time.strftime("%H:%M:%S"), "done", file=log, flush=True)
