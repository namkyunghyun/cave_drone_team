"""r17 (rebuild branch): no climbing to the ceiling of a passage we fly through anyway (on top of r13).

Fork to shaft, 39 flights: 33.5 s out, 23.1 s on the same way home; 23 m more across and 9 m more up and down. The
survivor is higher up, height counts DZ_W times, so of one passage's frontiers the one under the ceiling scored best, and
the next one was low again. Now every frontier of a column that is passable over less than LEVEL_M gets the height of
the column's best voxel: the cheapest to reach wins. Taller columns (shafts) keep the pull upwards.
    python runs/slam/patches/r17_level_passages.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("DZ_W = 5.0 ", """LEVEL_M = 8.0             # m: in a column passable over less than this, height does not tell frontiers apart
DZ_W = 5.0 """)
rep("        for p, h, n in zip(cp, win.hfloor[tuple(idx.T)], n_open):\n", """        zi = np.arange(win.size[2])[None, None, :]
        lo = np.maximum.accumulate(np.where(win.pas, -1, zi), axis=2) + 1           # the passable run of each voxel
        hi = np.minimum.accumulate(np.where(win.pas, win.size[2], zi)[:, :, ::-1], axis=2)[:, :, ::-1] - 1
        z0 = (lo[tuple(idx.T)] - idx[:, 2]) * RES if len(idx) else []
        z1 = (hi[tuple(idx.T)] - idx[:, 2]) * RES if len(idx) else []
        for p, h, n, a, b in zip(cp, win.hfloor[tuple(idx.T)], n_open, z0, z1):
""")
rep("""                self.mem[k] = {"p": p, "crumb": c, "fails": 0, "h": float(h), "n": int(n)}
""", """                self.mem[k] = {"p": p, "crumb": c, "fails": 0, "h": float(h), "n": int(n),
                               "zr": (float(p[2] + a), float(p[2] + b))}
""")
rep("""                self.mem[k]["n"] = int(n)
""", """                self.mem[k]["n"] = int(n)
                z = float(self.mem[k]["p"][2])       # (the map grows: a shaft first looks like a low passage)
                self.mem[k]["zr"] = (min(z, float(p[2] + a)), max(z, float(p[2] + b)))
""")
rep("                s = c + self._aim_dist(p, aim) + ", """                q = p
                if e["zr"][1] - e["zr"][0] < LEVEL_M:
                    q = np.array([p[0], p[1], np.clip(aim[2], *e["zr"])])
                s = c + self._aim_dist(q, aim) + """)
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
