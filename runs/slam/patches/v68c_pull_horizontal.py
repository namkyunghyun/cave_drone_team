"""v68c: apply the v68a carrot-pull speed-up to the horizontal command only (on top of team1_v68a.py).

v68a scaled all three axes, so a small climb toward a frontier above (0.3 m/s) became 1.2 m/s and the drone
rose into the ceiling: new seed 39645 broke its frame at 2.03 m/s (117.6 s).
    python runs/slam/patches/v68c_pull_horizontal.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
old = "                v = v * self.pull\n"
new = "                v[:2] = v[:2] * self.pull   # horizontal only: a 4x climb flew us into the ceiling\n"
assert src.count(old) == 1
src = src.replace(old, new)
open(sys.argv[2], "w", encoding="utf-8").write(src)
