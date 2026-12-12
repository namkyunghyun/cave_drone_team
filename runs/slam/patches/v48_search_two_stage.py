"""Patch on v46: search places near our track first (as v45: within SEARCH_LOOK_M of where we flew = looked at);
only when that runs out with no survivor, the detector-cone test of v46 (v48). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                if np.any(inball):
                    open_ = ~self._seen(ctr[inball])
''', '''                if np.any(inball):
                    # near our track = looked at (fast); when that runs out: only what the detector's cone saw
                    # (we passed 2 m from the survivor facing away and searched on elsewhere)
                    open_ = cKDTree(np.array(self.crumbs)).query(ctr[inball])[0] > SEARCH_LOOK_M \\
                        if self.crumbs else np.ones(int(inball.sum()), bool)
                    if not np.any(open_):
                        open_ = ~self._seen(ctr[inball])
''')
open(sys.argv[2], 'wb').write(s.encode())
