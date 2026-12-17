"""v74: turn the detector round at 1.2 rad/s instead of 0.6 inside the search ball (on top of v72).

v72 58188 (error 20): we flew within 0.8 m of the survivor and were within 3 m for 2.5 s, but at 0.6 rad/s the
detector (+-60 deg) turned only 86 deg meanwhile and never faced it: 126 s more search (485 s). Only the search ball
uses this (of the 43 error-0 flights only 13472 searched).
    python runs/slam/patches/v74_spin_faster.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("SEARCH_SPIN = 0.6 ", "SEARCH_SPIN = 1.2 ")
open(sys.argv[2], "w", encoding="utf-8").write(src)
