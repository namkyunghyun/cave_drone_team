"""Finished flights in which r32's rule would have fired (from the csv's goals); the others are the same flight with r32.
    python docs/rebuild/tools/fires_r32.py <tag> [...]"""
import csv, glob, json, math, os, sys
os.chdir(os.path.join(os.path.dirname(__file__), "..", "..", "..", "runs", "slam"))
for t in sys.argv[1:]:
    hit, n = [], 0
    for f in glob.glob(f"{t}_rescue_easy_s*.csv"):
        if not os.path.exists(f[:-4] + ".json"): continue
        n += 1; legs, leg = [], None
        for r in csv.DictReader(open(f)):
            if r["phase"] != "explore" or r["kind"] != "search": leg = None; continue
            g = tuple(float(r[c]) for c in ("gx", "gy", "gz"))
            if leg is None or math.dist(g, leg) > 2.0:
                leg = g; legs.append(g)
                if sum(math.dist(q, g) <= 2.0 for q in legs) >= 3:
                    hit.append((f[len(t) + 14:-4], float(r["t"]), json.load(open(f[:-4] + ".json"))["lap_time_s"])); break
    print(t, n, "flights, fires in", len(hit), hit)
