"""Longest wait beside the survivor's place per flight log (explore, goal kind target, within 4 m across of the goal).
usage: python runs/slam/hold_time.py <tag> [<tag> ...]     a wait over 20 s is where mac96 differs from mac95"""
import csv, glob, math, os, sys
out = []
for tag in sys.argv[1:]:
    for f in glob.glob(f"runs/slam/{tag}_rescue_easy_s*.csv"):
        t0, best = None, 0.0
        for r in csv.reader(open(f)):
            if len(r) < 9 or r[1] != "explore" or r[8] != "target" \
                    or math.hypot(float(r[2]) - float(r[5]), float(r[3]) - float(r[6])) >= 4:
                t0 = None
                continue
            t0 = float(r[0]) if t0 is None else t0
            best = max(best, float(r[0]) - t0)
        out.append((round(best, 1), os.path.basename(f)))
out.sort(reverse=True)
print(len(out), "logs, over 20 s:", sum(w > 20 for w, _ in out))
print(*out[:10], sep="\n")
