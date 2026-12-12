"""Patch: a search place counts as looked at only if the detector's cone has had it in view (within SEE_M, within
SEE_DEG of the nose), not just because we flew within 4 m of it (v46). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.dwell = {}                     # dwell cell -> s spent exploring there
''', '''        self.dwell = {}                     # dwell cell -> s spent exploring there
        self.looks, self.look_next = [], 0.0   # (x, y, z, yaw) near the search ball, every LOOK_DT s
''')
rep('''            self.dwell[dk] = self.dwell.get(dk, 0.0) + dt
''', '''            self.dwell[dk] = self.dwell.get(dk, 0.0) + dt
            if self._searching() and obs.t >= self.look_next \\
                    and np.linalg.norm(pos - self.target) < self._search_r() + SEE_M:
                self.looks.append((*pos, obs.yaw))
                self.look_next = obs.t + LOOK_DT
''')
rep('''                if np.any(inball) and self.crumbs:
                    dseen = cKDTree(np.array(self.crumbs)).query(ctr[inball])[0]
                    open_ = dseen > SEARCH_LOOK_M
''', '''                if np.any(inball):
                    open_ = ~self._seen(ctr[inball])
''')
rep('''    def _search_r(self):
''', '''    def _seen(self, c):
        """Which of the places c the detector has had in view (horizontal cone, no line-of-sight test)."""
        out = np.zeros(len(c), bool)
        if not self.looks:
            return out
        S = np.array(self.looks)
        fwd = np.c_[np.cos(S[:, 3]), np.sin(S[:, 3])]
        cos_lim = np.cos(np.radians(SEE_DEG))
        for k in range(0, len(c), 2000):
            d = c[k:k + 2000, None, :] - S[None, :, :3]
            dist = np.linalg.norm(d, axis=2)
            h = d[:, :, :2] / (np.linalg.norm(d[:, :, :2], axis=2, keepdims=True) + 1e-9)
            out[k:k + 2000] = np.any((dist < SEE_M) & ((h * fwd[None]).sum(2) > cos_lim), axis=1)
        return out

    def _search_r(self):
''')
rep('''SEARCH_LOOK_M = 4.0 ''', '''SEE_M, SEE_DEG = 5.0, 50.0   # a search place is looked at once the detector (6 m, +-60 deg) had it this near, this
LOOK_DT = 0.3                # far off the nose (margin); our pose is noted every LOOK_DT s near the search ball
SEARCH_LOOK_M = 4.0 ''')
open(sys.argv[2], 'wb').write(s.encode())
