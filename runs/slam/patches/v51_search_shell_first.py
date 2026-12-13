"""Patch (v51, on v48): search the sphere of radius terr round the given position first, then the ball inside.
The simulator moves the given position by exactly target_error_m in a random direction (the guide: the seed
changes the error's direction); the guide's table calls it the largest error, so the inside is still searched when
the sphere runs out. The given position itself (step 1, dwell LOOK_S) waits until the sphere has no open place.
usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''            if np.any(near):
                j = np.flatnonzero(near)[np.argmin(sc[near])]
                best, best_s, kind = ctr[j], -1.0, "target"
''', '''            if self.survivor is None and self.terr > 0.0:   # the sphere the error puts the survivor on, first
                ring = np.abs(np.linalg.norm(ctr - self.target, axis=1) - self.terr) <= SHELL_M
                got = self._open_place(win, idx, ctr, ring & (win.hfloor[tuple(idx.T)] <= SEARCH_LOW_M))
                if got is not None:
                    best, best_s, kind = got[0], got[1], "search"
            if best is None and np.any(near):
                j = np.flatnonzero(near)[np.argmin(sc[near])]
                best, best_s, kind = ctr[j], -1.0, "target"
''')
rep('''                inball = (np.linalg.norm(ctr - self.target, axis=1) <= R) & (win.hfloor[tuple(idx.T)] <= SEARCH_LOW_M)
                if np.any(inball):
                    # near our track = looked at (fast); when that runs out: only what the detector's cone saw
                    # (we passed 2 m from the survivor facing away and searched on elsewhere)
                    open_ = cKDTree(np.array(self.crumbs)).query(ctr[inball])[0] > SEARCH_LOOK_M \\
                        if self.crumbs else np.ones(int(inball.sum()), bool)
                    if not np.any(open_):
                        open_ = ~self._seen(ctr[inball])
                    if np.any(open_):
                        c2 = ctr[inball][open_]
                        sc2 = win.g[tuple(idx[inball][open_].T)] + np.linalg.norm(c2 - self.target, axis=1)
                        j = int(np.argmin(sc2))
                        best, best_s, kind = c2[j], float(sc2[j]), "search"
''', '''                inball = (np.linalg.norm(ctr - self.target, axis=1) <= R) & (win.hfloor[tuple(idx.T)] <= SEARCH_LOW_M)
                got = self._open_place(win, idx, ctr, inball)
                if got is not None:
                    best, best_s, kind = got[0], got[1], "search"
''')
rep('''    def _seen(self, c):
''', '''    def _open_place(self, win, idx, ctr, mask):
        """Of the reached places in mask not looked at yet, the one with the least cost + distance to the given
        position, as (place, score), else None. Near our track = looked at (fast); when that runs out: only what
        the detector's cone saw (we passed 2 m from the survivor facing away and searched on elsewhere)."""
        if not np.any(mask):
            return None
        open_ = cKDTree(np.array(self.crumbs)).query(ctr[mask])[0] > SEARCH_LOOK_M \\
            if self.crumbs else np.ones(int(mask.sum()), bool)
        if not np.any(open_):
            open_ = ~self._seen(ctr[mask])
        if not np.any(open_):
            return None
        c2 = ctr[mask][open_]
        sc2 = win.g[tuple(idx[mask][open_].T)] + np.linalg.norm(c2 - self.target, axis=1)
        j = int(np.argmin(sc2))
        return c2[j], float(sc2[j])

    def _seen(self, c):
''')
rep('''                and np.linalg.norm(to_t) < self._search_r():
            yaw_rate = SEARCH_SPIN''', '''                and np.linalg.norm(to_t) < self._search_r() + (SHELL_M if self.terr > 0.0 else 0.0):
            yaw_rate = SEARCH_SPIN''')
rep('''SEARCH_SPIN = 0.6 ''', '''SHELL_M = 3.0             # search first within this of the sphere of radius terr round the given position
SEARCH_SPIN = 0.6 ''')
open(sys.argv[2], 'wb').write(s.encode())
