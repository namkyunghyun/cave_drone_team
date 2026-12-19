"""Where the time goes: per phase, flown length, mean speed, and a lower bound at 3 m/s xy / 1.5 m/s z."""
import csv, glob, os, sys, json, math
os.chdir(r"C:\Users\nonel\cave_drone_team\runs\slam")
tags = sys.argv[1:] or ["w89_rescue_easy_s37723", "w89_rescue_easy_s1898", "w89_rescue_easy_s4479", "w89_rescue_easy_s50511",
                        "w86_rescue_easy_s0", "w86_rescue_easy_s61389", "w89_rescue_easy_s86301_e20"]
for tg in tags:
    if not os.path.exists(tg + ".csv"):
        print(tg, "no csv"); continue
    R = list(csv.DictReader(open(tg + ".csv")))
    j = json.load(open(tg + ".json"))
    resc = list(j["rescued_at_s"].values())[0]
    seg = {"out": [0, 0, 0, 0], "back": [0, 0, 0, 0]}  # time, xy len, z len, bound
    prev = None
    for r in R:
        t, x, y, z = (float(r[k]) for k in ("t", "x", "y", "z"))
        if prev:
            dt = t - prev[0]; dxy = math.hypot(x - prev[1], y - prev[2]); dz = abs(z - prev[3])
            s = seg["out" if t <= resc else "back"]
            s[0] += dt; s[1] += dxy; s[2] += dz; s[3] += max(dxy / 3.0, dz / 1.5)
        prev = (t, x, y, z)
    o, b = seg["out"], seg["back"]
    print("%-28s lap %5.1f | out %5.1f s, xy %5.0f m, z %4.0f m, v %.2f, floor %5.1f | back %5.1f s, xy %5.0f m, z %4.0f m, v %.2f, floor %5.1f"
          % (tg[4:], j["lap_time_s"], o[0], o[1], o[2], o[1] / o[0], o[3], b[0], b[1], b[2], b[1] / b[0], b[3]))
