"""r22 (rebuild branch): a search place given up is really given up, and a last watchdog (on top of r12 + r3/r9).

r19 seed 132 error 20 failed: it hovered 448 s at one search place. r12 dropped the unseen cells within SKIP_M of the
place it gave up, but not the place itself; unseen cells 3-4.5 m away (RATE_R) kept it the best place, again and again.
r13 has the same hole. (The submission's search takes its places from the dropped cells: not affected.)
1. Places within SKIP_M of one given up are no longer chosen.
2. Watchdog: near the survivor and within STAY_M for STAY_S without a detection, whatever the goal: the goal and the
   place we are at are given up.
    python runs/slam/patches/r22_search_moves_on.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("HOLD_DZ_M, HOLD_SEARCH_S, SKIP_M = ", """STAY_M, STAY_S = 3.0, 20.0   # searching, and no further than this from one spot for this many s: give the goal up
HOLD_DZ_M, HOLD_SEARCH_S, SKIP_M = """)
rep("                    k = np.flatnonzero((win.hfloor[tuple(idx.T)] <= RATE_H) & np.all((idx + win.cmin) % 2 == 0, axis=1))\n",
    """                    k = np.flatnonzero((win.hfloor[tuple(idx.T)] <= RATE_H) & np.all((idx + win.cmin) % 2 == 0, axis=1))
                    if self.skips and len(k):        # (the cells round it are gone, but those further off still count)
                        k = k[cKDTree(np.array(self.skips)).query(ctr[k])[0] > SKIP_M]
""")
rep("        self.skips = []                     # search places", """        self.stay_p, self.stay_t = None, 0.0   # the watchdog's spot, and since when
        self.skips = []                     # search places""")
rep("        yaw_rate = 0.0\n        to_t = self.target - pos\n", """        if self.phase == "explore" and self.survivor is None and self._searching() \\
                and np.linalg.norm(self.target - pos) < self._search_r() + SEE_M:
            if self.stay_p is None or np.linalg.norm(pos - self.stay_p) > STAY_M:
                self.stay_p, self.stay_t = pos.copy(), obs.t
            elif obs.t - self.stay_t > STAY_S:
                self.skips.append(pos.copy())
                if self.goal is not None:
                    self.skips.append(np.asarray(self.goal, float).copy())
                if self.goal_key in self.mem:
                    del self.mem[self.goal_key]
                    self.banned.add(self.goal_key)
                self.stay_t, self.next_plan = obs.t, 0.0
        else:
            self.stay_p = None
        yaw_rate = 0.0
        to_t = self.target - pos
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
