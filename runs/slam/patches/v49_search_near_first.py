"""Patch: search places are scored by the cost to get there plus SEARCH_HINT_W x their distance to the given
position (was 1). The error is up to terr; in the ball there is more room far from the centre than near it, and
going back to the centre between far places cost s6/e20 50 s. usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                        sc2 = win.g[tuple(idx[inball][open_].T)] + np.linalg.norm(c2 - self.target, axis=1)
''', '''                        sc2 = win.g[tuple(idx[inball][open_].T)] + SEARCH_HINT_W * np.linalg.norm(c2 - self.target, axis=1)
''')
rep('''SEARCH_SPIN = 0.6 ''', '''SEARCH_HINT_W = 0.0        # search places: cost to get there + this x distance to the given position
SEARCH_SPIN = 0.6 ''')
open(sys.argv[2], 'wb').write(s.encode())
