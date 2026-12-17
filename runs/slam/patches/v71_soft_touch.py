"""v71: press down onto the base at 0.4 m/s instead of 0.6 (on top of v70).

Turbulence over the floor sometimes doubled the -0.6 m/s descent to -1.2 m/s right above the floor: landing hits were
1.0-1.3 m/s, once 1.95 m/s (v68c 21572), against a 2.0 m/s frame limit.
    python runs/slam/patches/v71_soft_touch.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("TOUCH_VZ, TOUCH_R = 0.6, 1.5", "TOUCH_VZ, TOUCH_R = 0.4, 1.5")
open(sys.argv[2], "w", encoding="utf-8").write(src)
