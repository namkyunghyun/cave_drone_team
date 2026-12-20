"""Where the final check of a version stands: python docs/rebuild/tools/final_report.py <tag>
r32 also counts the r30 / r31 flights its rule does not touch; add the word only to leave them out.
Failures, lap times and hits, against v97 (w97), v96 (w95b / w96) and r22 on the same seeds."""
import csv, json, math, re, statistics as st, sys
from pathlib import Path
D = Path(__file__).resolve().parents[3] / "runs" / "slam"
tag = sys.argv[1]


def load(t):
    out = {}
    for p in D.glob(f"{t}_rescue_easy_s*.json"):
        m = re.fullmatch(rf"{t}_rescue_easy_s(\d+)(_e20)?", p.stem)
        if m:
            try: out[int(m[1]), 20 if m[2] else 0] = json.loads(p.read_text(encoding="utf-8"))
            except ValueError: pass                # being written
    return out


def fires(p):
    """Would r32's rule (a search place chosen a third time) have fired in this flight? None without its csv."""
    if not p.exists(): return None
    legs, leg = [], None
    with p.open() as f:
        for r in csv.DictReader(f):
            if r["phase"] != "explore" or r["kind"] != "search": leg = None; continue
            g = tuple(float(r[c]) for c in ("gx", "gy", "gz"))
            if leg is None or math.dist(g, leg) > 2.0:
                leg = g; legs.append(g)
                if sum(math.dist(q, g) <= 2.0 for q in legs) >= 3: return True
    return False


V, W, B = {**load("w95b"), **load("w96")}, load("w97"), load("r22")
T = load(tag)
if tag == "r32" and "only" not in sys.argv:        # r30 / r31 flights in which r32's rule stays quiet are r32's flights
    left = []
    for t in ("r31", "r30"):
        for k, j in load(t).items():
            c = D / f"{t}_rescue_easy_s{k[0]}{'_e20' if k[1] else ''}.csv"
            q = fires(c)
            if k in T:
                if q is False: print("  check", t, k, "same flight" if (j["lap_time_s"], j["worst_hit_ms"]) == (T[k]["lap_time_s"], T[k]["worst_hit_ms"]) else "DIFFERENT")
            elif q is False or (q is None and k[1] == 0): T[k] = j    # error 0 from the other PC comes without csv
            else: left.append((t, k))
    print("  not counted (rule fires, or no csv):", left)
print(tag, len(T), "flights, code", sorted({j["agent_sha256"] for j in T.values()}), "machines", sorted({j["os"] for j in T.values()}))
for e in (0, 20):
    X = {k: j for k, j in T.items() if k[1] == e}
    L = [j["lap_time_s"] for j in X.values() if j["success"]]
    if not L: continue
    print(f"error {e}: n {len(X)} FAIL {[k[0] for k, j in X.items() if not j['success']]} mean {st.mean(L):.1f} median {st.median(L):.1f} min {min(L):.1f} max {max(L):.1f}"
          f" | <=300 s {sum(x <= 300 for x in L)}, <280 s {sum(x < 280 for x in L)} | over 350 s {sorted(k[0] for k, j in X.items() if j['success'] and j['lap_time_s'] > 350)}"
          f" | worst hit {max(j['worst_hit_ms'][0] for j in X.values()):.2f}, >=1.5 {[k[0] for k, j in X.items() if j['worst_hit_ms'][0] >= 1.5]}")
    for n, O in (("v97", W), ("v96", V), ("r22", B)):
        q = [(j["lap_time_s"], O[k]["lap_time_s"]) for k, j in X.items() if k in O and j["success"] and O[k]["success"]]
        if len(q) > 1:
            d = [a - b for a, b in q]
            print(f"   same {len(q)} seeds: {n} {st.mean(b for _, b in q):.1f} -> {tag} {st.mean(a for a, _ in q):.1f} ({st.mean(d):+.1f} +- {st.stdev(d) / len(d) ** .5:.1f}, {sum(x < 0 for x in d)} better)")
