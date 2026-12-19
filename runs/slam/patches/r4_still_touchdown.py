"""r4 (rebuild branch): resting on the floor, ask for no sideways speed.

Landing takes 5.3-23.6 s (40 flights): the hull touches, but the pull to the base's centre (and the push off the floor's
own returns) slides it on, the "slow on the floor" ticks never add up, and the ground effect lifts it again. Pressed
onto the floor inside TOUCH_R there is nothing to correct (the rule is 3 m): press straight down and let friction stop it.
    python runs/slam/patches/r4_still_touchdown.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
old = "        if self.phase == \"home\" and self.touch:\n"
assert src.count(old) == 1
src = src.replace(old, old + """            if self.pressed:
                v[:2] = 0.0                  # friction stops us; steering here slides us on
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
