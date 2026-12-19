"""Split times between gates on the route (analysis only; the agent knows none of these).
    python docs/rebuild/tools/splits.py <glob> [<glob> ...]      e.g. "r0_*" "r1?_*"
Per split: min, 25 %, median, max seconds over the runs, and the mean flown length."""
import csv, glob, sys
from pathlib import Path
import numpy as np
D = Path(__file__).resolve().parents[3] / "runs" / "slam"
OUT = [("x50", lambda x, y, z: x > 50), ("x95", lambda x, y, z: x > 95), ("y-50", lambda x, y, z: y < -50),
       ("y-100", lambda x, y, z: y < -100), ("shaft in", lambda x, y, z: (x > 138) & (y < -155)),
       ("shaft top", lambda x, y, z: (z > 20) & (y < -170)), ("y-200", lambda x, y, z: (y < -200) & (z > 18))]
BACK = [("y-200", lambda x, y, z: y > -200), ("shaft foot", lambda x, y, z: (z < 9) & (y > -190)),
        ("junction", lambda x, y, z: x < 128), ("y-100", lambda x, y, z: y > -100), ("y-50", lambda x, y, z: y > -50),
        ("x95", lambda x, y, z: (x < 95) & (y > -30)), ("x50", lambda x, y, z: x < 50)]
rows, lens = [], []
for e20 in (False, True):
    rows, lens, names = [], [], None
    for g in sys.argv[1:]:
        for f in sorted(glob.glob(str(D / (g + ".csv")))):
            if f.endswith("_e20.csv") != e20 or "rescue_easy_s" not in f:
                continue
            R = list(csv.DictReader(open(f)))
            A = np.array([[float(r[k]) for k in "txyz"] for r in R]); ph = np.array([r["phase"] for r in R])
            b = np.flatnonzero(ph == "back"); h = np.flatnonzero(ph == "home")
            if not len(b) or not len(h):
                continue
            cum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(A[:, 1:], axis=0), axis=1))]
            idx, nm, i = [0], ["start"], 0
            ok = True
            for gates, lo, hi, end in ((OUT, 0, b[0], "rescue"), (BACK, b[0], h[0], "gps")):
                i = lo
                for n, c in gates:
                    m = np.flatnonzero(c(A[i:hi, 1], A[i:hi, 2], A[i:hi, 3]))
                    if not len(m):
                        ok = False; break
                    i += m[0]; idx.append(i); nm.append(n)
                idx.append(hi); nm.append(end)
            idx.append(len(A) - 1); nm.append("land")
            if ok:
                rows.append(np.diff(A[idx, 0])); lens.append(np.diff(cum[idx])); names = nm
    if not rows:
        continue
    T, L = np.array(rows), np.array(lens)
    print(f"== e{'20' if e20 else '0'}: {len(T)} runs   {'split':<24}{'min':>7}{'p25':>7}{'med':>7}{'p90':>7}{'max':>7}  | len min  med")
    for k in range(T.shape[1]):
        q = np.percentile(T[:, k], [0, 25, 50, 90, 100])
        print(f"{'':<16}{names[k] + ' -> ' + names[k + 1]:<24}" + "".join(f"{v:7.1f}" for v in q) + f"  | {L[:, k].min():6.1f} {np.median(L[:, k]):6.1f}")
    s = np.percentile(T, [0, 25, 50], axis=0).sum(1)
    print(f"{'':<16}sum of splits: min {s[0]:.1f}  p25 {s[1]:.1f}  med {s[2]:.1f}")
