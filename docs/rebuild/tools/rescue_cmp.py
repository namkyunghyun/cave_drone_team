"""Time to the survivor, paired by seed, for flights stopped there (SLAM_STOP=rescue).
    python docs/rebuild/tools/rescue_cmp.py <base> <first seed> <last seed> <e0|e20> <tag> [...]"""
import json, statistics as st, sys
from pathlib import Path
D = Path(__file__).resolve().parents[3] / "runs" / "slam"
base, a, b, e = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), "_e20" if sys.argv[4] == "e20" else ""


def get(t, s):
    f = D / f"{t}_rescue_easy_s{s}{e}.json"
    return json.load(open(f)) if f.exists() else None


for t in sys.argv[5:]:
    L, no, miss, hit, X = [], [], 0, 0.0, []
    for s in range(a, b + 1):
        j, k = get(t, s), get(base, s)
        if j is None or k is None:
            miss += 1; continue
        hit = max([hit] + [h for _, h in j["hits"]])
        x, y = (j["rescued_at_s"] or {}).get("0"), (k["rescued_at_s"] or {}).get("0")
        if x is None or y is None:
            no.append(s); continue
        L.append((round(x - y, 1), s)); X.append(x)
    d = [v for v, _ in L]; L.sort()
    print(f"{t} {sys.argv[4]} n {len(d)} missing {miss} not rescued {no} mean {st.mean(X):.1f} max {max(X):.1f} | vs {base} {st.mean(d):+.1f} +- {st.stdev(d) / len(d) ** .5:.1f}, better {sum(v < 0 for v in d)}, hit {hit:.2f}", L[:4], L[-4:])
