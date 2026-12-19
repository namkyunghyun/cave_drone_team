"""Outbound split times, paired by seed, also for flights stopped early (analysis only; the agent knows no gates).
    python docs/rebuild/tools/outsplit.py <base tag> <first seed> <last seed> <tag> [...]"""
import csv, json, sys
from pathlib import Path
import numpy as np
D = Path(__file__).resolve().parents[3] / "runs" / "slam"
G = [("room1", lambda x, y, z: x > 50), ("x95", lambda x, y, z: x > 95), ("y-100", lambda x, y, z: y < -100),
     ("shaft in", lambda x, y, z: (x > 138) & (y < -153)), ("shaft top", lambda x, y, z: (z > 20) & (y < -170))]


def split(tag, s):
    f = D / f"{tag}_rescue_easy_s{s}.csv"
    if not f.exists():
        return None
    R = [r for r in csv.DictReader(open(f)) if r["phase"] in ("enter", "explore")]
    t, x, y, z = (np.array([float(r[k]) for r in R]) for k in "txyz")
    out, i, last = [], 0, 0.0
    for _, c in G:
        m = np.flatnonzero(c(x[i:], y[i:], z[i:]))
        if not len(m):
            out += [np.nan] * (len(G) - len(out)); break
        i += m[0]; out.append(t[i] - last); last = t[i]
    h = json.load(open(D / f"{tag}_rescue_easy_s{s}.json"))["hits"]
    return out + [sum(out)], max([v for tt, v in h if tt < 138] or [0.0])


base, S, tags = sys.argv[1], range(int(sys.argv[2]), int(sys.argv[3]) + 1), sys.argv[4:]
B = {s: split(base, s) for s in S}
print("mean s (paired diff +- se, better n)".ljust(8)); print(" " * 6 + "".join(n.rjust(22) for n in [g[0] for g in G] + ["TOTAL"]) + "   worst hit, not there by the stop")
for tag in [base] + tags:
    X = {s: split(tag, s) for s in S}
    A = np.array([X[s][0] for s in S if X[s]]); d = np.array([np.array(X[s][0]) - B[s][0] for s in S if X[s] and B[s]])
    row = tag.ljust(6)
    for k in range(A.shape[1]):
        q = d[:, k][np.isfinite(d[:, k])]
        row += ("%.1f" % np.nanmean(A[:, k]) + ("" if tag == base else " (%+.1f±%.1f %d)" % (q.mean(), q.std(ddof=1) / len(q) ** .5, (q < 0).sum()))).rjust(22)
    print(row, "  %.2f" % max(X[s][1] for s in S if X[s]), [s for s in S if X[s] and not np.isfinite(X[s][0][-1])])
