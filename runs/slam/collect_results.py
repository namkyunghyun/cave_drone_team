"""Every result json in runs/slam -> one table: runs/slam/results_all.csv

    cd runs/slam && python collect_results.py

Columns: tag, version, os, seed, target_error_m, success, lap_time_s, rescued_at_s, worst_hit_ms, collisions,
crashed, out_of_course, battery_dead, agent (snapshot file), agent_sha256 (first 16 hex of the snapshot as it is now
in this folder; for the w*/v* snapshots that never change after a run this is the code that ran), file.

os: from the json "os" field (runs after 2026-12-18 13:30), else from the agent path (/Users/... = mac,
C:\\... = windows); runs of agents/team1.py that name no snapshot are "unknown" (old runs, code changed since).
"""
import csv, glob, hashlib, json, os, re

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
rows, hashes = [], {}


def snap_hash(agent):
    base = re.split(r"[\\/]", agent or "")[-1]
    p = os.path.join("snapshots", base)
    if not base.startswith("team1_") or not os.path.exists(p):
        return ""
    if p not in hashes:
        hashes[p] = hashlib.sha256(open(p, "rb").read().replace(b"\r\n", b"\n")).hexdigest()[:16]
    return hashes[p]


for f in sorted(glob.glob("*.json")):
    m = re.match(r"(.+?)_(rescue_\w+?)_s(\d+)(_e20)?\.json$", f) or re.match(r"(.+?)_s(\d+)()(_e20)?\.json$", f)
    try:
        r = json.load(open(f))
    except Exception:
        continue
    if not isinstance(r, dict) or "lap_time_s" not in r:
        continue
    tag = m.group(1) if m else f[:-5]
    seed = r.get("seed", m.group(3) if m and m.lastindex >= 3 and m.group(3) else "")
    agent = r.get("agent", "")
    if r.get("os"):
        osn = "windows" if r["os"].lower().startswith("windows") else ("mac" if r["os"].startswith("Darwin") else r["os"])
    elif agent.startswith("/Users/"):
        osn = "mac"
    elif re.match(r"^[A-Za-z]:\\", agent):
        osn = "windows"
    else:
        osn = "unknown"
    snap = re.split(r"[\\/]", agent)[-1] if agent else ""
    ver = re.sub(r"^team1_|\.py$", "", snap) if snap.startswith("team1_") else ("agents/team1.py" if agent else "")
    hits = r.get("worst_hit_ms")
    hit = max(hits) if isinstance(hits, list) and hits else (hits if isinstance(hits, (int, float)) else "")
    rows.append(dict(tag=tag, version=ver, os=osn, seed=seed, target_error_m=r.get("target_error_m", ""),
                     success=r.get("success"), lap_time_s=r.get("lap_time_s"), rescued_at_s=r.get("rescued_at_s"),
                     worst_hit_ms=hit, collisions=r.get("collisions"), crashed=r.get("crashed"),
                     out_of_course=r.get("out_of_course"), battery_dead=r.get("battery_dead"),
                     agent=snap, agent_sha256=r.get("agent_sha256") or snap_hash(agent), file=f))

with open("results_all.csv", "w", newline="", encoding="utf-8") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
print(len(rows), "rows -> runs/slam/results_all.csv")
