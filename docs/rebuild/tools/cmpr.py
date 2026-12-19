"""Compare rebuild tags against a base tag on the seeds both have.
    python cmpr.py <base> <tag> [<tag> ...] [--e20]
Per tag: n, fails, mean/median/max lap, >350/>400, max hit, paired mean diff, better count, and phase times."""
import csv, glob, json, os, statistics as st, sys
import numpy as np
os.chdir(r"C:\Users\nonel\cave_rebuild\runs\slam")
args = [a for a in sys.argv[1:] if not a.startswith("--")]
E20 = "--e20" in sys.argv
base, tags = args[0], args[1:]


def runs(tag):
    out = {}
    for p in glob.glob(f"{tag}_rescue_easy_s*.json"):
        k = p[len(tag) + 1:-5]
        if k.endswith("_e20") != E20:
            continue
        out[k] = json.load(open(p))
    return out


def phases(tag, k):
    f = f"{tag}_{k}.csv"
    if not os.path.exists(f):
        return None
    R = list(csv.DictReader(open(f)))
    t = np.array([float(r["t"]) for r in R]); ph = np.array([r["phase"] for r in R]); kd = np.array([r["kind"] for r in R])
    x = np.array([float(r["x"]) for r in R]); y = np.array([float(r["y"]) for r in R])
    dt = np.r_[np.diff(t), 0.1]
    o = np.isin(ph, ("enter", "explore"))
    box = o & (x > 120) & (x < 175) & (y > -200) & (y < -150)
    return dict(out=dt[o].sum(), search=dt[o & (kd == "search")].sum(), shaft=dt[box].sum(), back=dt[ph == "back"].sum(), home=dt[ph == "home"].sum())


B = runs(base)
for tag in [base] + tags:
    T = runs(tag)
    if not T:
        print(tag, "no runs"); continue
    L = [j["lap_time_s"] for j in T.values() if j["lap_time_s"] is not None]
    fails = [k for k, j in T.items() if not j["success"]]
    hit = max(j["worst_hit_ms"][0] for j in T.values())
    pair = [(T[k]["lap_time_s"] - B[k]["lap_time_s"], k) for k in T if k in B and T[k]["success"] and B[k]["success"]]
    ph = [phases(tag, k) for k in T]; ph = [p for p in ph if p]
    pm = {k: st.mean(p[k] for p in ph) for k in ph[0]} if ph else {}
    print("%-5s n %2d fail %d  mean %6.1f med %6.1f max %6.1f  >350 %d >400 %d  hit %.2f  vs %s: %+5.1f (%d/%d better)  | %s"
          % (tag, len(T), len(fails), st.mean(L), st.median(L), max(L), sum(x > 350 for x in L), sum(x > 400 for x in L), hit,
             base, st.mean(d for d, _ in pair) if pair else 0, sum(d < 0 for d, _ in pair), len(pair),
             " ".join("%s %.1f" % kv for kv in pm.items())))
    if fails:
        for k in fails:
            print("    FAIL", k, T[k].get("crash_cause"), T[k].get("crashed"), T[k].get("out_of_course"))
if "--seeds" in sys.argv or True:
    ks = sorted(B, key=lambda k: (len(k), k))
    print("seed".ljust(16) + "".join(t.rjust(8) for t in [base] + tags))
    for k in ks:
        row = k.replace("rescue_easy_", "").ljust(16)
        for t in [base] + tags:
            f = f"{t}_{k}.json"
            v = json.load(open(f))["lap_time_s"] if os.path.exists(f) else "-"; row += ("%8.1f" % v) if isinstance(v, float) else ("FAIL" if v is None else str(v)).rjust(8)
        print(row)
