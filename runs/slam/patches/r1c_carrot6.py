"""r1c (rebuild branch): carrot 6 m ahead on the path instead of 4 (on top of w89).

Loss analysis: 6.0 s outbound per run is lost with the command already at full speed (the drone lags it: after
bends it re-accelerates), and the flown line wiggles. A farther carrot looks through gentle bends sooner. Outbound
only (the way home keeps CARROT_BACK_M = 4). It is still pulled in (6, 3, 1.5 m) until the straight line to it stays in passable space, and all
braking zones are unchanged.
    python runs/slam/patches/r1c_carrot6.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("CARROT_M = 4.0 ", "CARROT_M = 6.0 ")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
