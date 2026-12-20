"""Only the flights of this queue (r32_queue.txt, tag r32): python pc2_stat.py"""
import json, statistics as st
R = {0: [], 20: []}
for it in open("r32_queue.txt").read().split():
    t, r = it.split("="); a = r.split(":"); e = 20 if len(a) > 2 else 0
    if t != "r32": continue
    try: j = json.load(open(f"r32_rescue_easy_s{a[1]}{'_e20' if e else ''}.json"))
    except (OSError, ValueError): continue
    R[e].append((int(a[1]), j["success"], j["lap_time_s"], j["worst_hit_ms"][0]))
for e, X in R.items():
    L = [x[2] for x in X if x[1]]
    if L: print(f"e{e} n {len(X)} FAIL {[x[0] for x in X if not x[1]]} mean {st.mean(L):.1f} med {st.median(L):.1f} max {max(L):.1f} <=300 {sum(v<=300 for v in L)} | >350 {[(x[0],x[2]) for x in X if x[1] and x[2]>350]} | hit max {max(x[3] for x in X):.2f} >=1.2 {[(x[0],x[3]) for x in X if x[3]>=1.2]}")
