"""v65b: in a stall (v64) frontiers further from the survivor than our best so far cost more too, not only those near
our track: the east corridor goes on to x 440, and its next frontier was always new (v60s e0 s30436).
usage: python v65b_stall_far.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                    if self.stall_s > STALL_S and \\
                            np.linalg.norm(np.array(self.stall_trail) - p, axis=1).min() < DWELL_R:
''', '''                    if self.stall_s > STALL_S and (
                            np.hypot(*(p - self.target)[:2]) > self.near_d + STALL_FAR_M
                            or np.linalg.norm(np.array(self.stall_trail) - p, axis=1).min() < DWELL_R):
''')
rep('MEM_FAILS = 3 ', 'STALL_FAR_M = 15.0        # ... and so do frontiers this much further from the survivor than we have been\nMEM_FAILS = 3 ')
open(sys.argv[2], 'w').write(s)
