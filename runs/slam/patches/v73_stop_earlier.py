"""v73: stop the climb under closing rock from 1.7 m instead of 1.3 m (on top of v72).

v72 87333 and seed 2 in the (133, -150) shaft: the nearest return went 1.37 -> 0.71 m and 1.5 -> 0.87 m within 0.2 s,
past the 1.3 m stop line in one step, and the suction pulled us in at 1.66 and 1.38 m/s.
    python runs/slam/patches/v73_stop_earlier.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("CLOSE_STOP_M = 1.3 ", "CLOSE_STOP_M = 1.7 ")
open(sys.argv[2], "w", encoding="utf-8").write(src)
