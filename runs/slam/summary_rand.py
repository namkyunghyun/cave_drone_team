"""Summary of the v30 robustness runs: fixed survivor (random seeds, error 0 / 20) and fake survivors (g1-g11)."""
import json, glob, re, sys
ver = sys.argv[1] if len(sys.argv) > 1 else "v30"
fixed, fake = [], []
for f in sorted(glob.glob(f"{ver}_rescue_easy*.json")):
    d = json.load(open(f)); n = f[:-5]
    if "@" in n:
        g = d.get("fake"); s = re.search(r"_s(\d+)", n).group(1)
        import csv as _c                      # landing spot against the GPS-fixed base (the land goal in the log)
        rows = [r for r in _c.reader(open(n + ".csv")) if len(r) > 8 and r[8] == "land"]
        if rows:
            r = rows[-1]; d["fake_land_dxy"] = round(((float(r[2]) - float(r[5])) ** 2 + (float(r[3]) - float(r[6])) ** 2) ** 0.5, 2)
        so = d.get("sim_other", {})
        if "returned" in so:                  # the sim's own word on landing within the base circle (true position)
            ok = d.get("fake_rescue_s") is not None and 0 in so["returned"] and not d["crashed"]
        else:                                 # older runs: the land command needs GPS distance < 1.5 m; the log's
            # end point is odometry, which drifts ~2 m by the end (sim final_drift_m), so it is not the judge
            ok = d.get("fake_rescue_s") is not None and d.get("fake_lap_s") is not None and not d["crashed"]
        fake.append((g, s, ok, d.get("fake_rescue_s"), d.get("fake_lap_s"), d.get("fake_land_dxy"), d["collisions"][0], d["worst_hit_ms"][0]))
    else:
        m = re.search(r"_s(\d+)(?:_e(\d+))?$", n); s, e = m.group(1), m.group(2) or "0"
        r = d["rescued_at_s"].get("0") if d["rescued_at_s"] else None
        fixed.append((int(e), int(s), d["success"], r, d["lap_time_s"], d["collisions"][0], d["worst_hit_ms"][0]))
print("fixed survivor (error, seed, ok, rescue, lap, hits, worst)")
for r in sorted(fixed): print(" ", r)
for e in (0, 20):
    rs = [r for r in fixed if r[0] == e]
    laps = sorted(r[4] for r in rs if r[2])
    if rs: print(f"  error {e}: {sum(r[2] for r in rs)}/{len(rs)} ok, median lap {laps[len(laps)//2] if laps else None}")
print("fake survivor (goal, seed, ok, found, land cmd, land dxy, hits, worst)")
for r in sorted(fake, key=lambda r: int(r[0][1:])): print(" ", r)
print(f"  {sum(r[2] for r in fake)}/{len(fake)} ok")
