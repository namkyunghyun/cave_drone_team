"""r9 (rebuild branch): the error-20 search goes on into the unknown instead of back for leftovers (on top of r3).

r6 seed 86301 error 20 crossed the same hall for 100 s; 33449 for 50 s. Two causes:
1. Floor mapped after the detector had faced it was never marked as faced (each look was used once, on the cells known
   at that moment), so scraps stayed "unseen". Now a cell new to the list is checked against every look so far.
2. Floor beyond a passage mouth is not on the map and counted as nothing. Now a remembered frontier inside the ball
   counts as RATE_NEW unseen cells, per second to get there, and competes with the places on the map.
    python runs/slam/patches/r9_search_onward.py in.py out.py [debug]
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("RATE_H = 3.0 ", """RATE_NEW, RATE_KEEP = 150.0, 1.25   # a frontier in the ball counts as this many unseen cells; the chased one x this
RATE_H = 3.0 """)
rep("        self.seen_vox, self.looks_done = set(), 0 ", """        self.tried_vox = set()              # cells already checked against the looks up to looks_done
        self.seen_vox, self.looks_done = set(), 0 """)
rep("""        for x, y, z, yaw in self.looks[self.looks_done:]:
""", """        fresh = np.array([k not in self.tried_vox for k in keys], bool)   # new on the map: check the old looks too
        for n, (x, y, z, yaw) in enumerate(self.looks):
            old = n < self.looks_done
            if old and not fresh.any():
                continue
""")
rep("            c = np.flatnonzero(~done & (r < SEE_M)", "            c = np.flatnonzero(~done & (fresh | (not old)) & (r < SEE_M)")
rep("        self.looks_done = len(self.looks)\n", "        self.looks_done = len(self.looks)\n        self.tried_vox.update(keys)\n")
rep("""                            best, best_s, kind = ctr[k[j]], -float(rate[j]), "search"
""", """                            best, best_s, kind = ctr[k[j]], -float(rate[j]), "search"
                fk = self._onward(win, pos, obs.t, -best_s if best is not None else 0.0)
                if fk is not None:
                    best, best_s, kind, self.goal_key = self.mem[fk]["p"], -1.0, "frontier", fk
""")
rep("    def _faced(self, win, cells, idx):\n", '''    def _onward(self, win, pos, t, beat):
        """The frontier inside the search ball worth more per second than beat (what the map offers), or None."""
        key, top = None, beat
        for k, e in list(self.mem.items()):
            p = e["p"]
            if np.linalg.norm(p - pos) < NEAR_M:
                del self.mem[k]
                self.banned.add(k)
                continue
            i = win.index(p)
            if i is None or e["h"] > RATE_H or np.linalg.norm(p - self.target) > self._search_r():
                continue
            c = float(win.g[tuple(i)])
            if not np.isfinite(c):
                continue
            if k == self.goal_key:                   # same patience as any frontier we chase
                if self.chase[0] != k or c < self.chase[1] - 0.5:
                    self.chase = (k, c, t)
                elif t - self.chase[2] > GOAL_PATIENCE_S:
                    del self.mem[k]
                    self.banned.add(k)
                    continue
            r = RATE_NEW * min(1.0, e["n"] / IG_N) / (c / (T_VXY * WIN_G) + RATE_T0) * (RATE_KEEP if k == self.goal_key else 1.0)
            if r > top:
                key, top = k, r
        return key

    def _faced(self, win, cells, idx):
''')
if len(sys.argv) > 3:
    rep("                fk = self._onward(", """                if np.any(inball) and len(un) and len(k):
                    import sys as _s
                    print("RATE t %.1f un %d gain %d maxgain %d rate %.1f" % (obs.t, len(un), gain[j], gain.max(), rate[j]),
                          [(round(float(win.g[tuple(win.index(e["p"]))]), 1), e["n"], round(e["h"], 1)) for e in self.mem.values()
                           if win.index(e["p"]) is not None and np.linalg.norm(e["p"] - self.target) < R][:6], file=_s.stderr, flush=True)
                fk = self._onward(""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
