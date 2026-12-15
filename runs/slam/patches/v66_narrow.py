"""v66 = v65 with both rules kept to where they are needed. The stall clock measures distance across, so climbing the
room at (150, -180), 60 m from the survivor, counted as a dead end (v65 error 20: s53133 437 s, s6 405 s): now only
with more than STALL_MIN_M to go (the east corridor is 240 m away). The lower hover only for the survivor itself, not
for search places (it changed error-20 searches for nothing). usage: python v66_narrow.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('STALL_FAR_M = 15.0 ', '''STALL_MIN_M = 100.0       # only with this much to go (across): nearer, the way may be up, which is no stall
STALL_FAR_M = 15.0 ''')
rep('if self.stall_s > STALL_S and (', 'if self.stall_s > STALL_S and self.near_d > STALL_MIN_M and (')
rep('self.goal_kind in ("target", "search") and self.goal is not None', 'self.goal_kind == "target" and self.goal is not None')
open(sys.argv[2], 'w').write(s)
