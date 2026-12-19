"""Loss breakdown over every run with a csv: outbound excess length, outbound/return speed, search, home/landing."""
import csv, glob, os, json, math, statistics as st
os.chdir(r"C:\Users\nonel\cave_drone_team\runs\slam")
rows = []
for jf in glob.glob("w8[69]_rescue_easy_s*.json"):
    tg = jf[:-5]
    if not os.path.exists(tg + ".csv"):
        continue
    j = json.load(open(jf))
    if not j["success"]:
        continue
    R = list(csv.DictReader(open(tg + ".csv")))
    resc = list(j["rescued_at_s"].values())[0]
    acc = {}
    def add(k, v):
        acc[k] = acc.get(k, 0.0) + v
    prev = None
    for r in R:
        t, x, y, z = (float(r[k]) for k in ("t", "x", "y", "z"))
        if prev:
            dt = t - prev[0]
            L = math.hypot(math.hypot(x - prev[1], y - prev[2]), z - prev[3])
            ph, kd = prev[4], prev[5]
            if ph in ("enter", "explore"):
                add("out_t", dt); add("out_L", L)
                if kd == "search":
                    add("search_t", dt)
                if math.hypot(x - prev[1], y - prev[2]) / dt < 1.0:
                    add("out_slow_t", dt)
            elif ph == "back":
                add("back_t", dt); add("back_L", L)
            elif ph == "home":
                add("home_t", dt)
        prev = (t, x, y, z, r["phase"], r["kind"])
    rows.append((tg, j["lap_time_s"], "_e20" in tg, acc))
for e20 in (False, True):
    S = [r for r in rows if r[2] == e20]
    print("== e20" if e20 else "== e0", len(S), "runs")
    for k in ("out_t", "out_L", "out_slow_t", "search_t", "back_t", "back_L", "home_t"):
        v = [r[3].get(k, 0.0) for r in S]
        print("  %-11s med %6.1f  min %6.1f  max %6.1f" % (k, st.median(v), min(v), max(v)))
    v = [r[3]["out_L"] / r[3]["out_t"] for r in S]; print("  out speed  med %.2f" % st.median(v))
    v = [r[3]["back_L"] / r[3]["back_t"] for r in S]; print("  back speed med %.2f" % st.median(v))
    print("  slowest:")
    for r in sorted(S, key=lambda r: -r[1])[:6]:
        a = r[3]
        print("   %-34s %6.1f out %5.1f (%4.0f m, slow %4.1f, search %5.1f) back %5.1f (%4.0f m) home %4.1f"
              % (r[0], r[1], a["out_t"], a["out_L"], a.get("out_slow_t", 0), a.get("search_t", 0), a["back_t"], a["back_L"], a.get("home_t", 0)))
