"""v67a: a frontier the window has already failed to reach from inside gets no track estimate once outside it. Two
groups of unreachable ceiling pockets 40 m apart (x 101 and 140, y -155, z 10-12) took turns being the cheap one just
beyond the window: v66 e0 s13077 flew back and forth between them for 100 s. usage: python v67a_no_est_failed.py in out"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                if not np.isfinite(c):
                    # outside the window''', '''                if not np.isfinite(c) and e["fails"] and k != self.goal_key:
                    continue                         # no way there seen from inside the window: no estimate either
                if not np.isfinite(c):
                    # outside the window''')
open(sys.argv[2], 'w').write(s)
