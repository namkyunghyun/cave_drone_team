"""w87d: half the keep-to-the-middle weight, in the window (CENTRE_W 1.0 -> 0.5) and in the whole-map return plan
(GLOBAL_CENTRE_W 2.0 -> 1.0) (on top of v86).

Idea: straighter, shorter paths. Made but not flown: it brings paths nearer to rock, against the rule of not
cutting safety margins; left as a record only.
    python runs/slam/patches/w87d_centre_half.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("CENTRE_W = 1.0 ", "CENTRE_W = 0.5 ")
rep("GLOBAL_CENTRE_W = 2.0 ", "GLOBAL_CENTRE_W = 1.0 ")

open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)