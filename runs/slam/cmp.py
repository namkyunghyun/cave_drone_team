"""Compare versions on the seeds they share: python runs/slam/cmp.py v53 v57 ... (lap times, fails, runs over 400 s)."""
import json, re, sys
from pathlib import Path
import statistics as st
D = Path(__file__).parent
R = {}
for v in sys.argv[1:]:
    R[v] = {}
    for f in D.glob(f"{v}_rescue_easy_s*.json"):
        m = re.fullmatch(rf"{v}_rescue_easy_s(\d+)(?:_e(\d+))?", f.stem)
        if m:
            d = json.loads(f.read_text())
            R[v][int(m[2] or 0), int(m[1])] = d["lap_time_s"] if d["success"] else None
keys = sorted(set.intersection(*(set(r) for r in R.values())))
print("err   seed " + "".join(f"{v:>9}" for v in R))
for k in keys:
    print(f"{k[0]:>3} {k[1]:>6} " + "".join(f"{R[v][k] or 'FAIL':>9}" for v in R))
for v in R:
    for e in sorted({k[0] for k in keys}):
        x = [R[v][k] for k in keys if k[0] == e]
        ok = [t for t in x if t]
        print(f"{v} e{e}: runs {len(x)} fail {len(x) - len(ok)} over400 {sum(t > 400 for t in ok)} "
              f"median {st.median(ok):.1f} max {max(ok)}")
