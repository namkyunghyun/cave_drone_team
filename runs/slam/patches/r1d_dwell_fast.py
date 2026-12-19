"""r1d (rebuild branch): leave a room that keeps making frontiers sooner: dwell penalty after 25 s (not 60) at 1.0 m
per s (not 0.5) (on top of w89).

Loss analysis: the five runs that stayed longest in the shaft room (x 120-175, y -200..-150) are all error 20
(61389 152 s, 8559 96, 43651 95, 5999 93, 19735 83). With a 20 m error the height gap to the given target counts
only beyond 20 m, and the given target is exactly 20 m off in a random direction (height -18..+18 m in seeds 0-11),
so the target cannot tell up from down; at the shaft's foot the drone swapped between frontiers round the floor
every 2 s for ~110 s (61389) while the way on was 18 m up. The dwell rule, already there, turned it round only after
60 s plus. Frontiers within DWELL_R of where we have spent time are the ones it penalizes; the search ball round the
target stays exempt as before.
    python runs/slam/patches/r1d_dwell_fast.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("DWELL_S = 60.0 ", "DWELL_S = 25.0 ")
rep("DWELL_W = 0.5 ", "DWELL_W = 1.0 ")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
