# usage (in runs/slam): python mac_cmp.py <tag> [base=m74] [csv_out]
# Same-seed comparison on the Mac. Base per seed: <base>_..json, else (e0 only) v72_..json (Mac v72 = v74 on e0
# except 13472 / 29070: Windows w72 vs w74 identical on the other 41). Prints per seed and the summary numbers.
import csv, glob, json, statistics as S, sys

tag = sys.argv[1]; base = sys.argv[2] if len(sys.argv) > 2 else "m74"
out = sys.argv[3] if len(sys.argv) > 3 else None
hit = lambda d: (max(d["worst_hit_ms"]) if isinstance(d.get("worst_hit_ms"), list) else d.get("worst_hit_ms")) or 0.0
rows = []
for f in sorted(glob.glob(f"{tag}_rescue_easy_s*.json")):
    key = f[len(tag):]
    seed = key.split("_s")[1].split("_")[0].replace(".json", "")
    e = 20 if "_e20" in key else 0
    d = json.load(open(f))
    b = None
    for bt in ([base] + (["v72"] if e == 0 and seed not in ("13472", "29070") else [])):
        try:
            b = json.load(open(bt + key)); btag = bt; break
        except Exception:
            pass
    rows.append(dict(seed=seed, e=e, ok=bool(d.get("success")), lap=d.get("lap_time_s") or 600.0, hit=hit(d),
                     batt=d.get("battery_pct", ""), base=(b.get("lap_time_s") if b else None),
                     base_ok=(bool(b.get("success")) if b else None), base_hit=(hit(b) if b else None),
                     base_tag=(btag if b else "")))
def pct(L, q):
    L = sorted(L); k = (len(L) - 1) * q; i = int(k); return L[i] + (L[min(i + 1, len(L) - 1)] - L[i]) * (k - i)
for e in (0, 20):
    R = [r for r in rows if r["e"] == e]
    if not R:
        continue
    print(f"\n== {tag} error {e}: {len(R)} runs")
    print(f"{'seed':>6} {'lap':>6} {'base':>6} {'diff':>6} {'hit':>5} {'bhit':>5} ok")
    for r in sorted(R, key=lambda r: (r["base"] or 0) - r["lap"]):
        d = r["lap"] - r["base"] if r["base"] else float("nan")
        print(f"{r['seed']:>6} {r['lap']:6.1f} {r['base'] or 0:6.1f} {d:+6.1f} {r['hit']:5.2f} {r['base_hit'] or 0:5.2f} {'ok' if r['ok'] else 'FAIL'} {r['base_tag']}")
    laps = [r["lap"] for r in R]; P = [r for r in R if r["base"]]
    diffs = [r["lap"] - r["base"] for r in P]
    print(f"fail {sum(not r['ok'] for r in R)}  mean {S.mean(laps):.1f}  med {S.median(laps):.1f}  min {min(laps):.1f}"
          f"  max {max(laps):.1f}  P90 {pct(laps, .9):.1f}  P95 {pct(laps, .95):.1f}  maxhit {max(r['hit'] for r in R):.2f}")
    print(f"<=290 {sum(l <= 290 for l in laps)}  <300 {sum(l < 300 for l in laps)}  >350 {sum(l > 350 for l in laps)}"
          f"  >400 {sum(l > 400 for l in laps)}  >450 {sum(l > 450 for l in laps)}  >500 {sum(l > 500 for l in laps)}")
    if P:
        bl = [r["base"] for r in P]
        print(f"paired {len(P)}: base mean {S.mean(bl):.1f} med {S.median(bl):.1f} max {max(bl):.1f} | diff mean {S.mean(diffs):+.1f}"
              f" med {S.median(diffs):+.1f} worst {max(diffs):+.1f} best {min(diffs):+.1f} improved {sum(x < 0 for x in diffs)}/{len(P)}")
if out:
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
