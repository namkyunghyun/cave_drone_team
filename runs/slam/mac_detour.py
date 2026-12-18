# usage (in runs/slam): python mac_detour.py <tag> [e20] -> exploration time spent off the way home
# (the "back" track of the same run is the nearly shortest way base <-> survivor). Per run: seconds and metres
# flown more than OFF_M from that track; and over all runs the 10 m cells (x, y) where that time is spent.
import csv, glob, math, sys, statistics as S
import numpy as np

tag = sys.argv[1]; e20 = len(sys.argv) > 2
OFF_M = 3.0
cells = {}; per = []
for f in sorted(glob.glob(f"{tag}_rescue_easy_s*.csv")):
    if f.endswith("_e20.csv") != e20:
        continue
    R = list(csv.DictReader(open(f)))
    P = np.array([[float(a["x"]), float(a["y"]), float(a["z"])] for a in R])
    ph = np.array([a["phase"] for a in R]); kind = np.array([a["kind"] for a in R])
    back = P[ph == "back"]
    ex = (ph == "explore") & ~np.isin(kind, ["search", "target"])
    if len(back) < 10:
        continue
    from scipy.spatial import cKDTree
    d, _ = cKDTree(back[::3]).query(P[ex])
    off = d > OFF_M
    E = P[ex]
    step = np.r_[0, np.linalg.norm(np.diff(E[:, :2], axis=0), axis=1)]
    seed = f.split("_s")[-1].split("_")[0].split(".")[0]
    per.append((seed, ex.sum() * 0.1, off.sum() * 0.1, step[off].sum()))
    for p in E[off]:
        k = (int(p[0] // 10) * 10, int(p[1] // 10) * 10)
        cells.setdefault(k, {}); cells[k][seed] = cells[k].get(seed, 0) + 0.1
print("seed explore_s off_s off_xy_m")
for r in sorted(per, key=lambda r: r[2]):
    print(f"{r[0]:>6}{r[1]:8.1f}{r[2]:7.1f}{r[3]:8.0f}")
print("median off_s", S.median([r[2] for r in per]))
print("\ncell(x,y)  runs  total_s  mean_s_per_run(all runs)  zmean")
tot = sorted(cells.items(), key=lambda kv: -sum(kv[1].values()))
for k, v in tot[:25]:
    print(f"{str(k):14}{len(v):5}{sum(v.values()):9.1f}{sum(v.values()) / len(per):8.1f}")
