"""Time spent in the shaft area (x 120-175, y -200..-150) outbound, its z gain, and vz stats; and first room."""
import csv, glob, os, json
import numpy as np
os.chdir(r"C:\Users\nonel\cave_drone_team\runs\slam")
out = []
for jf in sorted(glob.glob("w8[69]_rescue_easy_s*.json")):
    tg = jf[:-5]
    if not os.path.exists(tg + ".csv"):
        continue
    R = list(csv.DictReader(open(tg + ".csv")))
    A = np.array([[float(r[k]) for k in ("t", "x", "y", "z", "vz", "vz_meas")] for r in R])
    ph = np.array([r["phase"] for r in R]); kd = np.array([r["kind"] for r in R])
    o = np.isin(ph, ("enter", "explore")) & (kd != "search")
    dt = np.r_[0, np.diff(A[:, 0])]
    box = o & (A[:, 1] > 120) & (A[:, 1] < 175) & (A[:, 2] > -200) & (A[:, 2] < -150)
    blind = box & (np.abs(A[:, 4] - 0.3) < 0.01)
    climbing = box & (A[:, 5] > 0.2)
    first = o & (A[:, 0] < 60)
    zb = A[box, 3]
    out.append((tg, dt[box].sum(), zb.min() if len(zb) else 0, zb.max() if len(zb) else 0, dt[blind].sum(), dt[climbing].sum(),
                (A[climbing, 5] * dt[climbing]).sum()))
O = np.array([o[1:] for o in out])
print("shaft box outbound time: med %.1f min %.1f max %.1f" % tuple(np.percentile(O[:, 0], [50, 0, 100])))
print("z range med %.1f -> %.1f" % (np.median(O[:, 1]), np.median(O[:, 2])))
print("ticks commanding vz=0.3 (blind climb): med %.1f s max %.1f" % (np.median(O[:, 3]), O[:, 3].max()))
print("time climbing (>0.2 m/s): med %.1f s, z climbed med %.1f m -> mean climb rate %.2f m/s" % (np.median(O[:, 4]), np.median(O[:, 5]), np.median(O[:, 5] / np.maximum(O[:, 4], 1e-9))))
for o in sorted(out, key=lambda o: -o[1])[:5]:
    print("  %-34s box %5.1f s  z %.1f..%.1f  blind %.1f  climbing %.1f" % o[:6])
