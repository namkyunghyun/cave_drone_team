"""w87a: replan every 1.0 s instead of 2.0 s (on top of v86 = mac86).

Idea: a goal that has gone stale (the frontier was seen, a better one appeared) is dropped 1 s sooner, so less flying
toward used-up frontiers (61389 error 0 lost ~20 s in the first room chasing ceiling frontiers).
Rejected: 51 flights, 0 failures, but hits 1.74 m/s (13472) and 1.73 m/s (seed 5 error 20; the faster goal switch
turns the drone at speed) and error 0 13077 515.5 s (w86 310.6). See docs/slam_개발기록/w87_후보_기각.md.
    python runs/slam/patches/w87a_replan_1s.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("REPLAN_S = 2.0", "REPLAN_S = 1.0")

open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)