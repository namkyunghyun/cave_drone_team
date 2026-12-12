"""Patch: stuck on the way home, mark a ball where we were heading as impassable and plan the whole-map path
home again from here, up to AVOID_N times (v44). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.hpath, self.hprog, self.htried = None, 0, False   # whole-map return path, our segment on it
''', '''        self.hpath, self.hprog, self.htried = None, 0, False   # whole-map return path, our segment on it
        self.avoid, self.last_carrot = [], None   # places the return got stuck heading into; last carrot
''')
rep('''                    self.hpath = None            # whole-map path did not work out: the breadcrumbs
''', '''                    self.hpath = None            # whole-map path did not work out: the breadcrumbs
                    if len(self.avoid) < AVOID_N and self.last_carrot is not None:
                        # ... or first a new whole-map path round the place we were heading into
                        u = self.last_carrot - pos
                        self.avoid.append(pos + u / max(np.linalg.norm(u), 1e-6) * AVOID_R)
                        self.htried = False
''')
rep('''        pas[[0, -1], :, :] = pas[:, [0, -1], :] = pas[:, :, [0, -1]] = False
        idx = lambda p: VoxelMap.cell(p) - cmin
''', '''        pas[[0, -1], :, :] = pas[:, [0, -1], :] = pas[:, :, [0, -1]] = False
        for a in self.avoid:                   # where the return got stuck: closed
            ac = VoxelMap.cell(a) - cmin
            r = int(np.ceil(AVOID_R / RES))
            lo, hi = np.maximum(ac - r, 0), np.minimum(ac + r + 1, size)
            g = np.mgrid[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]].reshape(3, -1).T
            g = g[np.linalg.norm((g - ac) * RES, axis=1) <= AVOID_R]
            pas[tuple(g.T)] = False
        idx = lambda p: VoxelMap.cell(p) - cmin
''')
rep('''        self.prev_vzc = float(v[2])
''', '''        self.prev_vzc = float(v[2])
        self.last_carrot = None if carrot is None else np.array(carrot, float)
''')
rep('''GPS_HOLD = 1.0
''', '''GPS_HOLD = 1.0
AVOID_R, AVOID_N = 1.5, 4   # stuck on the way home: a ball this big this far ahead (toward the carrot) is closed and
                          # the whole-map path planned again, at most AVOID_N times (a ledge the map shows 0.5 m low
                          # held us 50-230 s; the way round it was in the map)
''')
open(sys.argv[2], 'wb').write(s.encode())
