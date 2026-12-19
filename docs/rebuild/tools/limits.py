"""Why are we not at 3 m/s? Per tick (outbound on-route and return): commanded xy speed and the likely limiter.
Time lost = sum dt * (1 - v_meas/3) attributed to: tight (near<1), brake (fwd small), climb (vz large),
yellow (near<1.2), other (corner / carrot / turning)."""
import csv, glob, os, json
import numpy as np
os.chdir(r"C:\Users\nonel\cave_drone_team\runs\slam")
tot = {}
nrun = 0
for jf in sorted(glob.glob("w8[69]_rescue_easy_s*.json")):
    if "_e20" in jf:
        continue
    tg = jf[:-5]
    if not os.path.exists(tg + ".csv"):
        continue
    R = list(csv.DictReader(open(tg + ".csv")))
    A = np.array([[float(r[k]) for k in ("t", "x", "y", "z", "vx", "vy", "vz", "fwd_m", "near_m")] for r in R])
    ph = np.array([r["phase"] for r in R])
    nrun += 1
    t = A[:, 0]; dt = np.r_[np.diff(t), 0.1]
    vm = np.r_[np.linalg.norm(np.diff(A[:, 1:3], axis=0), axis=1) / np.maximum(np.diff(t), 1e-3), 0]
    vzm = np.r_[np.diff(A[:, 3]) / np.maximum(np.diff(t), 1e-3), 0]
    # effective progress speed: xy, or vertical scaled to the 1.5 m/s limit
    eff = np.maximum(vm / 3.0, np.abs(vzm) / 1.5)
    loss = dt * np.clip(1 - eff, 0, 1)
    cxy = np.hypot(A[:, 4], A[:, 5])
    for P in ("explore", "back"):
        m = ph == P
        cls = np.full(len(A), "other", object)
        cls[(A[:, 8] < 1.2)] = "yellow<1.2"
        cls[(A[:, 8] < 1.0)] = "tight<1.0"
        cls[(A[:, 7] < 6.0)] = "brake fwd<6"
        cls[(np.abs(A[:, 6]) > 0.25) & (cxy < 2.0)] = "vertical"
        cls[(cxy > 2.85)] = "cmd full (lag/accel)"
        for c in set(cls[m]):
            k = (P, c)
            tot[k] = tot.get(k, 0.0) + loss[m & (cls == c)].sum()
print(nrun, "e0 runs; mean seconds lost per run vs 3 m/s xy (or 1.5 m/s z):")
for P in ("explore", "back"):
    print(P, "total %.1f" % sum(v for k, v in tot.items() if k[0] == P) / nrun if False else P)
    for k, v in sorted(((k, v) for k, v in tot.items() if k[0] == P), key=lambda kv: -kv[1]):
        print("   %-22s %5.1f s" % (k[1], v / nrun))
    print("   total %.1f s" % (sum(v for k, v in tot.items() if k[0] == P) / nrun))
