"""Outbound split differences pooled over several seed ranges, each with its own base (analysis only).
    python docs/rebuild/tools/outpair.py <tag,tag,...> <base:first-last> [<base:first-last> ...]"""
import sys
from pathlib import Path
import numpy as np
src = (Path(__file__).parent / "outsplit.py").read_text(encoding="utf-8").split("base, S, tags")[0]
exec(src)
P = [(b, s) for a in sys.argv[2:] for b, r in [a.split(":")] for s in range(int(r.split("-")[0]), int(r.split("-")[1]) + 1)]
B = np.array([split(b, s)[0] for b, s in P]); n = len(P)
print("       " + "".join(g[0].rjust(14) for g in G) + "         TOTAL   median  max")
print("base   " + "".join("%14.1f" % v for v in np.nanmean(B, 0)), "  %.1f  %.1f" % (np.nanmedian(B[:, -1]), np.nanmax(B[:, -1])))
for t in sys.argv[1].split(","):
    X = [split(t, s) for _, s in P]; C = np.array([x[0] for x in X]); d = C - B
    print(t.ljust(7) + "".join(("%+.1f±%.1f" % (np.nanmean(d[:, k]), np.nanstd(d[:, k], ddof=1) / n ** .5)).rjust(14) for k in range(d.shape[1])),
          "  %.1f  %.1f" % (np.nanmedian(C[:, -1]), np.nanmax(C[:, -1])), " better %d/%d  worst hit %.2f  missing %d" % ((d[:, -1] < 0).sum(), n, max(x[1] for x in X), np.isnan(C[:, -1]).sum()))
