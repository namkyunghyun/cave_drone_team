"""Ends (= one notification) when the r32 queue needs a look: python wait_event.py <stop after n new flights>
Fail, hit >= 1.5 m/s, lap > 400 s, a run that died without a result, no new result for 40 min, or n flights.
Reported items are kept in wait_seen.txt, so the next call only tells new ones."""
import json, sys, time
from pathlib import Path
D = Path(__file__).resolve().parent
S = D / "wait_seen.txt"; n = int(sys.argv[1])
items = (D / "r32_queue.txt").read_text().split()
names = []
for it in items:
    t, r = it.split("="); a = r.split(":")
    names.append(f"{t}_{a[0]}_s{a[1]}" + ("_e20" if len(a) > 2 else ""))
seen = set(S.read_text().split()) if S.exists() else set()
last, new = time.time(), 0
while True:
    out = []
    for k in names:
        if k in seen: continue
        try: j = json.loads((D / f"{k}.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            e = D / f"{k}.err"
            if e.exists() and "Traceback" in e.read_text(errors="replace"):
                seen.add(k); out.append(f"DIED {k}")
            continue
        seen.add(k); new += 1; last = time.time(); h = j["worst_hit_ms"][0]
        why = [w for w, c in (("FAIL", not j["success"]), ("HIT", h >= 1.5), ("OVER400", (j["lap_time_s"] or 0) > 400)) if c]
        if why or k.startswith("r32sub"): out.append(" ".join(why + [k, str(j["lap_time_s"]), "hit", str(h), str(j["crash_cause"])]))
    S.write_text("\n".join(sorted(seen)))
    if len(seen) == len(names): out.append("ALL DONE")
    if time.time() - last > 2400: out.append("STALLED: no result for 40 min")
    if new >= n: out.append(f"{new} new flights")
    if out: print(*out, f"total {len(seen)}/{len(names)}", sep="\n"); break
    time.sleep(10)
