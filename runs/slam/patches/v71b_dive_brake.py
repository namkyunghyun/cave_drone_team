"""v71b: while pressing down onto the base, brake upward when we fall DIVE_DV faster than asked (on top of v70b).

Wall turbulence (up to 1.5 m/s^2 std within 1.2 m of rock, the floor included) sped the -0.6 m/s (and -0.4) touch-down
to -1.35 m/s in the last half metre: landing hits up to 1.29-1.38 m/s in the landing test, once 1.95 m/s in a flight.
Asking for less descent does not help (0.4 m/s: max 1.38); fighting the gust does.
    python runs/slam/patches/v71b_dive_brake.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("TOUCH_VZ, TOUCH_R = 0.6, 1.5",
    "DIVE_DV, DIVE_UP = 0.3, 0.3    # touching down: falling this much faster than asked, ask this much up instead\n"
    "TOUCH_VZ, TOUCH_R = 0.6, 1.5")
rep("            v[2] = -HOLD_VZ if self.pressed else -TOUCH_VZ ",
    "            v[2] = -HOLD_VZ if self.pressed else (DIVE_UP if vz_now < -TOUCH_VZ - DIVE_DV else -TOUCH_VZ) ")
open(sys.argv[2], "w", encoding="utf-8").write(src)
