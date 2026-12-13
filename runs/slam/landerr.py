"""Where each flight of a version landed and how wrong our position and the GPS were there, from the .truth logs
(suite.py with SUITE_TRUTH=1; test tool only).   python3 runs/slam/landerr.py v62"""
import csv, glob, json, re, sys
import numpy as np
rows = []
for f in sorted(glob.glob(f"runs/slam/{sys.argv[1]}_rescue_easy_s*.json")):
    tr = [l.split() for l in open(f[:-5] + ".truth")]
    base = np.array(eval(re.search(r"base=(\[.*\])", " ".join(tr[-1]))[1]))[:2]
    R = [r for r in csv.DictReader(open(f[:-5] + ".csv")) if r["phase"] == "home"]
    if not R:
        print(f, "no home phase"); continue
    r = R[-1]
    at = min(tr, key=lambda l: abs(float(l[0]) - float(r["t"])))
    own = np.array([float(r["x"]), float(r["y"])]) - (np.array([float(at[2]), float(at[3])]) - base)
    t_land = next((float(l[0]) for l in tr if l[1] == "landing"), None)
    rows.append((np.hypot(*(np.array([float(tr[-1][2]), float(tr[-1][3])]) - base)), np.hypot(*own),
                 round(float(tr[-1][0]) - t_land, 1) if t_land else 0.0, json.load(open(f))["success"], f.split("easy_")[1][:-5]))
for r in sorted(rows, reverse=True)[:8]:
    print("landed %.2f m from base, own error %.2f m, landing %.1f s, %s %s" % r)
a = np.array([r[:3] for r in rows], float)
print(len(a), "flights | from base: median %.2f max %.2f | own position error: median %.2f max %.2f" % (
      np.median(a[:, 0]), a[:, 0].max(), np.median(a[:, 1]), a[:, 1].max()), "| landing over 1 s:", int((a[:, 2] > 1).sum()))
