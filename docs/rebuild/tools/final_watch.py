"""Prints a line when the final check of <tag> meets something to act on: python final_watch.py <tag>
A failure, a hit >= 1.5 m/s, a lap over 400 s, slower than v97 on 12 or more of the same seeds, or every 25 flights."""
import json, re, statistics as st, sys, time
from pathlib import Path
D = Path(__file__).resolve().parents[3] / "runs" / "slam"
tag = sys.argv[1]; seen = {}; told = set()


def load(t, old):
    for p in D.glob(f"{t}_rescue_easy_s*.json"):
        if p.name in old or not re.fullmatch(rf"{t}_rescue_easy_s\d+(_e20)?", p.stem): continue
        try: old[p.name] = json.loads(p.read_text(encoding="utf-8"))
        except ValueError: pass
    return old


W = {k.split("_", 1)[1]: j for k, j in load("w97", {}).items()}
while True:
    n0 = len(seen); had = set(seen); load(tag, seen)
    for k in set(seen) - had:
        j = seen[k]; h = j["worst_hit_ms"][0]
        why = [w for w, c in (("FAIL", not j["success"]), ("HIT", h >= 1.5), ("OVER 400 s", (j["lap_time_s"] or 0) > 400)) if c]
        if why: print(*why, k, j["lap_time_s"], "hit", h, "rescued", j["rescued_at_s"], j["crash_cause"], flush=True)
    for e in (False, True):
        d = [j["lap_time_s"] - W[k.split("_", 1)[1]]["lap_time_s"] for k, j in seen.items() if j["success"] and k.split("_", 1)[1] in W and k.endswith("_e20.json") == e]
        if len(d) >= 12 and st.mean(d) > 0 and e not in told:
            told.add(e); print(f"SLOWER THAN v97, error {20 if e else 0}: {len(d)} seeds, mean {st.mean(d):+.1f} s", flush=True)
    if len(seen) // 25 > n0 // 25: print(len(seen), "flights done", flush=True)
    time.sleep(15)
