"""mac89 (strategy H, information gain; on mac86 = final agent): small frontier openings cost more.

Why: mac86 e0 exploration flies 21 s (per flight) more route than the way home over the same cave: goals in
crevices, ceiling pockets and side nooks that close after a look. The size of a frontier opening (how many frontier
voxels lie within IG_R of it, a cluster-size proxy for what the LiDAR will see there, as in FUEL / TARE-style
exploration) tells a passage mouth (many) from a crevice (few). A frontier with fewer than IG_N such voxels costs
up to IG_W m more. Counted whenever the window shows it; kept for remembered ones beyond the window.
Survivor target and search goals are untouched (they are chosen before the frontier score).
    python runs/slam/patches/mac89_info_gain.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("HYST_M = 5.0 ",
    "IG_R, IG_N, IG_W = 3.0, 30, 10.0   # frontier voxels within IG_R m of a frontier below IG_N: up to IG_W m more\n"
    "HYST_M = 5.0 ")
rep("""        c = self._nearest_crumb(pos)
        idx = np.argwhere(win.cand)
        for p, h in zip(win.centres(idx), win.hfloor[tuple(idx.T)]):
            k = key(p)
            if k not in self.mem and k not in self.banned:
                self.mem[k] = {"p": p, "crumb": c, "fails": 0, "h": float(h)}
            elif k in self.mem:            # (a banned cell is in neither)
                self.mem[k]["h"] = float(h)""",
    """        c = self._nearest_crumb(pos)
        idx = np.argwhere(win.cand)
        cp = win.centres(idx)
        n_open = cKDTree(cp).query_ball_point(cp, IG_R, return_length=True) if len(cp) else []
        for p, h, n in zip(cp, win.hfloor[tuple(idx.T)], n_open):
            k = key(p)
            if k not in self.mem and k not in self.banned:
                self.mem[k] = {"p": p, "crumb": c, "fails": 0, "h": float(h), "n": int(n)}
            elif k in self.mem:            # (a banned cell is in neither)
                self.mem[k]["h"] = float(h)
                self.mem[k]["n"] = int(n)""")
rep("""                s = c + self._aim_dist(p, aim) + FLOOR_W * max(0.0, e["h"] - FLOOR_OK_M)""",
    """                s = c + self._aim_dist(p, aim) + FLOOR_W * max(0.0, e["h"] - FLOOR_OK_M)
                s += IG_W * max(0.0, 1.0 - e.get("n", IG_N) / IG_N)   # a crevice, not a passage mouth""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
