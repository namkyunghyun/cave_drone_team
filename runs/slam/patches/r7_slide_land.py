"""r7 (rebuild branch): on the floor for SLIDE_N ticks in a row near the base's centre: land, even if still sliding a bit.

Long landings (up to 23.6 s) sit on the floor for over a second sliding at 0.4-0.5 m/s, never under LAND_V = 0.3 twice
in a row, until the ground effect lifts them off again. SLIDE_N ticks on the floor is no bounce; from within SLIDE_R of
the base a slide at SLIDE_V stays well inside the 3 m circle (checked with land_test.py).
    python runs/slam/patches/r7_slide_land.py in.py out.py [SLIDE_V SLIDE_R]
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("DIVE_DV, DIVE_UP = ", "SLIDE_N, SLIDE_V, SLIDE_R = 5, 0.6, 1.0   # or on the floor this many ticks, slower than this (m/s), this near the base (m)\nDIVE_DV, DIVE_UP = ")
rep("        self.touch, self.pressed, self.contact = False, False, 0", "        self.rest = 0                       # ticks on the floor in a row, sliding or not\n        self.touch, self.pressed, self.contact = False, False, 0")
rep("            if self.contact >= CONTACT_N or ", "            self.rest = self.rest + 1 if self.pressed else 0\n            if self.contact >= CONTACT_N or (self.rest >= SLIDE_N and self.vxy < SLIDE_V and dxy < SLIDE_R) or ")
if len(sys.argv) > 4:                      # stricter: 0.6 m/s within 1.0 m put 1 of 210 landings outside the 3 m circle
    rep("SLIDE_N, SLIDE_V, SLIDE_R = 5, 0.6, 1.0", f"SLIDE_N, SLIDE_V, SLIDE_R = 5, {float(sys.argv[3])}, {float(sys.argv[4])}")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
