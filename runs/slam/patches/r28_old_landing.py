"""r28 (rebuild branch): takes the r7/r21 slide rule out again; the landing is the submission's (mac89) once more.

r23 failed 2 of 80 flights through that rule. Going around (r24) and landing only at rest (r25) were no safer.
    python runs/slam/patches/r28_old_landing.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep([l for l in src.split("\n") if l.startswith("SLIDE_N, ")][0] + "\n", "")
rep("            self.rest = self.rest + 1 if self.pressed else 0\n", "")
rep("        self.rest = 0                       # ticks on the floor in a row, sliding or not\n", "")
rep("(self.rest >= SLIDE_N and self.vxy < SLIDE_V and dxy < SLIDE_R) or ", "")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
