"""Flights mac97 may change: the 'rock closing in while we climb' hold (close_until) was possibly on while the floor was
within 0.8 m. Rebuilt from the csv on the safe side (rounded values, margins): flights
not listed must be the same flight with mac97. Compare a few with same_log.py.
usage: python runs/slam/floor_close.py <tag> [<tag> ...]     prints suite.py items"""
import csv, glob, math, os, sys
for tag in sys.argv[1:]:
    n, hit = 0, []
    for f in sorted(glob.glob(f"runs/slam/{tag}_rescue_easy_s*.csv")):
        n += 1
        vxy, prev, until, hist = 0.0, None, -1.0, []
        for r in csv.reader(open(f)):
            if r[0] == "t" or r[1] == "home":
                continue
            t, x, y, vz, near, rd = (float(r[i]) for i in (0, 2, 3, 11, 13, 19))
            if prev is not None and t > prev[0]:
                vxy = 0.7 * vxy + 0.3 * math.hypot(x - prev[1], y - prev[2]) / (t - prev[0])
            prev = (t, x, y)
            hist = [h for h in hist if h[0] >= t - 0.65] + [(t, near)]
            if near < 2.02 and vxy < 1.15 and max(h[1] for h in hist) - near > 0.27:
                until = t + 1.15
            if t < until and rd < 0.82 and vz <= 0.51 and r[1] in ("explore", "back"):
                s = os.path.basename(f)[len(tag) + len("_rescue_easy_s"):-4]
                hit.append(s.replace("_e", ":"))
                break
    print(tag, n, "logs,", len(hit), "may change:")
    print(*("w97=rescue_easy:" + s for s in hit))
