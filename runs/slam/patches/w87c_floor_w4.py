"""w87c: high frontiers (more than 3 m above the floor below them) cost 4.0 instead of 2.0 per metre (on top of v86).

Idea: v86 climbs early in the first room and chases ceiling frontiers the LiDAR cannot see (61389 error 0 +20 s);
weigh them down harder. Rejected: professor seeds 0-9 error 0, 0 failures, mean +3.0 s against w86, 4/10 better.
    python runs/slam/patches/w87c_floor_w4.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("FLOOR_W = 2.0 ", "FLOOR_W = 4.0 ")

open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)