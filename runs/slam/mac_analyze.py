# usage (in runs/slam): python mac_analyze.py <tag> [e20]  -> one row per run: where the time went
# (reads only our own flight logs <tag>_rescue_easy_s*.csv / .json; nothing from maps/)
import csv, glob, json, math, sys, statistics as S

tag = sys.argv[1]; e20 = len(sys.argv) > 2
rows = []
for f in sorted(glob.glob(f"{tag}_rescue_easy_s*.csv")):
    if f.endswith("_e20.csv") != e20:
        continue
    try:
        d = json.load(open(f[:-4] + ".json"))
    except Exception:
        continue
    R = list(csv.DictReader(open(f)))
    if not R:
        continue
    seed = f.split("_s")[-1].split("_")[0].split(".")[0]
    resc = (list(d.get("rescued_at_s", {}).values()) or [None])[0]
    ph_t = {}; xy = {}; zz = {}
    slow = vert = near1 = near1_far = tight = 0.0
    goals = 0; lastg = None; turn = 0.0; lasth = None
    for a, b in zip(R, R[1:]):
        ph = a["phase"]
        if ph == "explore" and a["kind"] in ("search", "target"):
            ph = "search"
        if ph == "home":
            ph = "land"
        ph_t[ph] = ph_t.get(ph, 0) + 0.1
        dx = math.hypot(float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"]))
        dz = abs(float(b["z"]) - float(a["z"]))
        xy[ph] = xy.get(ph, 0) + dx; zz[ph] = zz.get(ph, 0) + dz
        v = math.hypot(float(a["vx"]), float(a["vy"])); vz = abs(float(a["vz"]))
        nm = float(a["near_m"]) if a["near_m"] not in ("", "nan") else 9
        if ph in ("explore", "back"):
            slow += 0.1 * (v < 1.0)
            vert += 0.1 * (v < 1.0 and vz > 0.4)
            near1 += 0.1 * (nm < 1.0)
            tight += 0.1 * (nm < 1.0 and v > 1.8)
        g = (a["gx"], a["gy"], a["gz"])
        if ph in ("explore", "back") and g != lastg:
            goals += 1; lastg = g
        if v > 0.5:
            h = math.atan2(float(a["vy"]), float(a["vx"]))
            if lasth is not None:
                turn += abs(math.atan2(math.sin(h - lasth), math.cos(h - lasth)))
            lasth = h
    rows.append(dict(seed=seed, lap=d.get("lap_time_s"), ok=d.get("success"), resc=resc,
                     exp=ph_t.get("explore", 0), srch=ph_t.get("search", 0), back=ph_t.get("back", 0),
                     land=ph_t.get("land", 0), exy=xy.get("explore", 0), ez=zz.get("explore", 0),
                     bxy=xy.get("back", 0), bz=zz.get("back", 0), slow=slow, vert=vert, near1=near1,
                     goals=goals, turn=turn / math.pi, hit=d.get("worst_hit_ms", 0)))
rows.sort(key=lambda r: r["lap"] or 999)
keys = ["seed", "lap", "resc", "exp", "srch", "back", "land", "exy", "ez", "bxy", "bz", "slow", "vert", "near1", "goals", "turn", "hit"]
print(" ".join(f"{k:>6}" for k in keys))
for r in rows:
    print(" ".join(f"{r[k]:>6.1f}" if isinstance(r[k], float) else f"{str(r[k]):>6}" for k in keys))
# correlation of each column with lap
laps = [r["lap"] for r in rows]
print("\ncorrelation with lap / slope s per unit:")
for k in keys[2:]:
    xs = [r[k] or 0 for r in rows]
    if len(set(xs)) < 2:
        continue
    mx, my = S.mean(xs), S.mean(laps)
    cov = sum((x - mx) * (y - my) for x, y in zip(xs, laps))
    vx = sum((x - mx) ** 2 for x in xs); vy = sum((y - my) ** 2 for y in laps)
    print(f"{k:>6} r={cov / math.sqrt(vx * vy):5.2f} slope={cov / vx:6.2f}  median={S.median(xs):.1f}")
