"""mac97 = v96 + with the floor within 0.8 m, the 'rock closing in while we climb' hold (v70b) no longer stops a climb.

usage: python runs/slam/patches/mac97_floor_near_climb.py <in.py> <out.py>     (works on v86, mac95, mac96, v96)

Seed 62373, error 20 (same on Windows and the Mac): flying low at 2 m/s towards a rising floor, the closing rock was
the floor itself. The hold kept the climb at 0 for 1 s and we hit the slope at 1.82 m/s (2.0 breaks the drone). v86 has it.
Tried too: floor within 1.2 m and faster than 1 m/s: 0.68 instead of 0.31 m/s there, and twice as many flights change.
runs/slam/floor_close.py lists the logged flights this can change."""
import sys
s = open(sys.argv[1], encoding="utf-8").read()


def sub(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a)
    s = s.replace(a, b)


sub('        if self.phase != "home" and obs.t < self.close_until:\n',
    '        if self.phase != "home" and obs.t < self.close_until and rd >= CLOSE_FLOOR_M:\n')
sub("CLOSE_VXY = 1.0 ", """CLOSE_FLOOR_M = 0.8       # ... but not with the floor this near: the closing rock is a rising floor, climb over it
CLOSE_VXY = 1.0 """)
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(s)
