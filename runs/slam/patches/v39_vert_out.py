"""Patch: a remembered frontier out of the window only in height is not scored by the track estimate (v39).
usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                if not np.isfinite(c):
                    # outside the window, or the goal we chase''',
    '''                if np.isnan(c) and k != self.goal_key and np.all(np.abs(p[:2] - pos[:2]) < WIN_XY - 1.0):
                    continue                         # above or below the window only: the window searched this column,
                    # a way up shows there; the track estimate (crumb right below + straight up) was far too cheap
                if not np.isfinite(c):
                    # outside the window, or the goal we chase''')
open(sys.argv[2], 'wb').write(s.encode())
