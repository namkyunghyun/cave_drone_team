# usage (in runs/slam): python mac_loss.py <tag> [e20] -> seconds lost against flying at VMAX (3 m/s, 3D),
# per phase and per likely cause, median over runs. Reads only our own flight logs.
import csv, glob, math, sys, statistics as S

tag = sys.argv[1]; e20 = len(sys.argv) > 2
VMAX = 3.0
agg = {}
for f in sorted(glob.glob(f"{tag}_rescue_easy_s*.csv")):
    if f.endswith("_e20.csv") != e20:
        continue
    R = list(csv.DictReader(open(f)))
    run = {}
    for a in R:
        ph = a["phase"]
        if ph not in ("explore", "back"):
            continue
        if a["kind"] in ("search", "target"):
            continue
        fl = lambda k: float(a[k]) if a[k] not in ("", "nan", "inf") else math.inf
        vx, vy, vz = fl("vx"), fl("vy"), fl("vz")
        v3 = math.sqrt(vx * vx + vy * vy + vz * vz); vh = math.hypot(vx, vy)
        lost = 0.1 * max(0.0, 1 - v3 / VMAX)
        fwd, near = fl("fwd_m"), fl("near_m")
        cd = math.dist((fl("cx"), fl("cy"), fl("cz")), (fl("x"), fl("y"), fl("z"))) if a["cx"] else math.inf
        if vh < 0.8 and abs(vz) > 0.4:
            cause = "vertical"
        elif fwd < 2.2:
            cause = "brake_ahead"
        elif near < 1.0:
            cause = "tight<1m"
        elif near < 1.2:
            cause = "yellow"
        elif cd < 2.5:
            cause = "carrot_short"
        else:
            cause = "other"
        run[(ph, cause)] = run.get((ph, cause), 0) + lost
        run[(ph, "ALL")] = run.get((ph, "ALL"), 0) + lost
    for k, x in run.items():
        agg.setdefault(k, []).append(x)
n = max(len(v) for v in agg.values())
print(f"runs {n}; seconds lost vs 3 m/s (median / mean)")
for k in sorted(agg):
    L = agg[k] + [0] * (n - len(agg[k]))
    print(f"{k[0]:8}{k[1]:14}{S.median(L):7.1f}{S.mean(L):7.1f}")
