"""Goal changes inside a box: t, our position, the new goal, kind, how long it was kept."""
import csv, sys, os
os.chdir(r"C:\Users\nonel\cave_drone_team\runs\slam")
tg = sys.argv[1]
x0, x1, y0, y1 = (float(a) for a in (sys.argv[2:6] if len(sys.argv) > 5 else (120, 175, -200, -150)))
R = list(csv.DictReader(open(tg + ".csv")))
last, t_last, rows = None, None, []
for r in R:
    if r["phase"] != "explore":
        continue
    x, y = float(r["x"]), float(r["y"])
    if not (x0 < x < x1 and y0 < y < y1):
        continue
    g = (r["gx"], r["gy"], r["gz"], r["kind"])
    if g != last:
        rows.append([float(r["t"]), x, y, float(r["z"]), g, 0.0])
        last = g
    rows[-1][5] = float(r["t"]) - rows[-1][0]
for t, x, y, z, g, d in rows:
    if d >= 1.0:
        print("%6.1f at (%6.1f %7.1f %5.1f) -> goal (%s %s %s) %-8s kept %5.1f s" % (t, x, y, z, g[0], g[1], g[2], g[3], d))
