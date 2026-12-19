"""Outbound flight that is off the return route (> OFF m from every return point): where, how long, how many m.
Also: outbound length along the return route vs its length (back-and-forth on the right way)."""
import csv, glob, os, json, math, statistics as st
import numpy as np
from scipy.spatial import cKDTree
os.chdir(r"C:\Users\nonel\cave_drone_team\runs\slam")
OFF = 5.0
reg = {}
per = []
for jf in sorted(glob.glob("w8[69]_rescue_easy_s*.json")):
    tg = jf[:-5]
    if not os.path.exists(tg + ".csv"):
        continue
    j = json.load(open(jf))
    R = list(csv.DictReader(open(tg + ".csv")))
    A = np.array([[float(r[k]) for k in ("t", "x", "y", "z")] for r in R])
    ph = np.array([r["phase"] for r in R]); kd = np.array([r["kind"] for r in R])
    out = np.isin(ph, ("enter", "explore")) & (kd != "search")
    back = ph == "back"
    if back.sum() < 10:
        continue
    tree = cKDTree(A[back, 1:4])
    d = tree.query(A[:, 1:4])[0]
    seg = np.r_[0, np.linalg.norm(np.diff(A[:, 1:4], axis=0), axis=1)]
    dt = np.r_[0, np.diff(A[:, 0])]
    off = out & (d > OFF)
    on = out & ~off
    per.append((tg, j["lap_time_s"], dt[off].sum(), seg[off].sum(), dt[on].sum(), seg[on].sum()))
    # regions of off-route time, 25 m xy cells
    for i in np.flatnonzero(off):
        k = (int(A[i, 1] // 25) * 25, int(A[i, 2] // 25) * 25)
        reg.setdefault(k, [0.0, set()])
        reg[k][0] += dt[i]; reg[k][1].add(tg)
P = np.array([p[1:] for p in per])
print("runs", len(per))
print("off-route outbound: time med %.1f max %.1f, length med %.0f max %.0f" % (np.median(P[:, 1]), P[:, 1].max(), np.median(P[:, 2]), P[:, 2].max()))
print("on-route  outbound: time med %.1f, length med %.0f (return length ~357)" % (np.median(P[:, 3]), np.median(P[:, 4])))
print("corr(lap, off time) = %.2f" % np.corrcoef(P[:, 0], P[:, 1])[0, 1])
print("regions (x, y 25 m cells): total off-route s, runs touching")
for k, v in sorted(reg.items(), key=lambda kv: -kv[1][0])[:14]:
    print("  x %4d..%4d y %5d..%5d  %6.0f s  %3d runs" % (k[0], k[0] + 25, k[1], k[1] + 25, v[0], len(v[1])))
