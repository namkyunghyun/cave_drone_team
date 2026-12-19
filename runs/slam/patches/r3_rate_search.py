"""r3 (rebuild branch): search the ball by the floor seen per second (on top of an r2 "win"/"both" snapshot).

Was: the place off our track nearest by cost + distance to the given target, in hops of 2-3 m: 86301 error 20 came within
11 m of the survivor and turned back to 37 m (98 s). Now the next place is the one with the most floor not yet faced by
the detector within its reach, per second to get there and look (greedy max-coverage rate; the greedy set cover idea of
Chvatal 1979 and the coverage guidance of FALCON 2024, written anew). Seen = the detector's cone (5 m, 50 deg: margins)
with a free line on the map. With a stated error over 5 m the given point is no likelier than the rest of the ball:
no 10 s stop there. Only the stated maximum error is used.
Tried first on saved maps with random survivors and errors: docs/rebuild/tools/search_offline.py.
    python runs/slam/patches/r3_rate_search.py in.py out.py [edge]
edge (r6): the ball is 2 m wider than the stated error. 33449 error 20 had the survivor on the ball's edge, the floor
round it did not count as a place to search, and the drone turned back 5.8 m short of it.
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("SEARCH_SPIN = 1.2 ", """RATE_R, RATE_T0 = 4.5, 4.0   # search: unseen floor within this of a place, per (time to get there + this many s)
RATE_H = 3.0              # m: places to look from are at most this high over the floor
SEARCH_SPIN = 1.2 """)
rep("        self.target_done, self.look_t = False, None", "        self.target_done, self.look_t = self.terr > SEARCH_MIN_M, None") if \
    "        self.target_done, self.look_t = False, None" in src else \
    rep("self.target_done, self.look_t = False, None", "self.target_done, self.look_t = self.terr > SEARCH_MIN_M, None")
rep("        self.banned = set() ", """        self.seen_vox, self.looks_done = set(), 0   # voxels the detector has faced; looks already counted in
        self.banned = set() """)
i = src.index("                if np.any(inball):\n                    # near our track = looked at (fast)")
j = src.index("        # 2. remembered frontiers: cost to get there")
src = src[:i] + '''                if np.any(inball):
                    cells = ctr[inball]
                    un = cells[~self._faced(win, cells, idx[inball])]
                    k = np.flatnonzero((win.hfloor[tuple(idx.T)] <= RATE_H) & np.all((idx + win.cmin) % 2 == 0, axis=1))
                    if len(un) and len(k):
                        gain = cKDTree(un).query_ball_point(ctr[k], RATE_R, return_length=True)
                        rate = gain / (win.g[tuple(idx[k].T)] / (T_VXY * WIN_G) + RATE_T0)
                        j = int(np.argmax(rate))
                        if gain[j] > 0:
                            best, best_s, kind = ctr[k[j]], -float(rate[j]), "search"

''' + src[j:]
rep("    def _search_r(self):\n", '''    def _faced(self, win, cells, idx):
        """Which of the window's voxels (centres cells, indices idx) the detector has had in its cone, in free line."""
        keys = [tuple(k) for k in (idx + win.cmin).tolist()]
        done = np.array([k in self.seen_vox for k in keys], bool)
        for x, y, z, yaw in self.looks[self.looks_done:]:
            p = np.array([x, y, z])
            d = cells - p
            r = np.linalg.norm(d, axis=1)
            h = np.hypot(d[:, 0], d[:, 1]) + 1e-9
            c = np.flatnonzero(~done & (r < SEE_M) & ((d[:, 0] * np.cos(yaw) + d[:, 1] * np.sin(yaw)) / h > np.cos(np.radians(SEE_DEG)))
                               & (np.abs(d[:, 2]) < r * np.sin(np.radians(SEE_DEG))))
            if len(c) == 0:
                continue
            t = np.arange(0.1, 0.9, 0.08)[None, :, None]
            q = VoxelMap.cell(p + d[c][:, None, :] * t) - win.cmin
            inside = np.all((q >= 0) & (q < win.size), axis=2)
            q = np.clip(q, 0, win.size - 1)
            free = ~(win.occ[tuple(q.reshape(-1, 3).T)].reshape(inside.shape) & inside).any(axis=1)
            done[c[free]] = True
        self.looks_done = len(self.looks)
        self.seen_vox.update(k for k, s in zip(keys, done) if s)
        return done

    def _search_r(self):
''')
if len(sys.argv) > 3:                      # r6: the ball reaches EDGE_M past the stated error
    rep("SEARCH_SPIN = 1.2 ", """EDGE_M = 2.0              # m: search this far past the stated error (our odometry is metres off by then, too)
SEARCH_SPIN = 1.2 """)
    rep("        return max(SEARCH_MIN_M, self.terr)\n", "        return max(SEARCH_MIN_M, self.terr + EDGE_M if self.terr > 0.0 else 0.0)\n")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
