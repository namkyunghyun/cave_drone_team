"""w87b: high frontiers (more than 3 m above the floor below them) cost 1.0 instead of 2.0 per metre (on top of v86).

Idea: the opposite direction to w87c, as a pair; made but not flown (w87c came out worse and the queue went to mac89).
    python runs/slam/patches/w87b_floor_w1.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("FLOOR_W = 2.0 ", "FLOOR_W = 1.0 ")

open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)