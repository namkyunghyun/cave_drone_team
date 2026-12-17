"""v75: with a target error, the height left to the survivor still counts once (on top of v74).

_aim_dist takes the stated error (20 m) off the height difference too, so in the vertical chamber (150, -180) under the
survivor (~19 m up) the height left was 0 and frontiers at its floor (z 2-6) scored like those up the shaft (z 9-13):
the goal swapped down and up for 50-93 s (w72/w74 error 20: 70215, 47209, 6, 65736, 46284; median of all flights 28 s).
v52 gave the height back 5x and lost 2 runs to a target biased upward; this adds it 1x, only the part within the
error (error 0: unchanged, the flights are identical).
    python runs/slam/patches/v75_z_hint.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("SEARCH_SPIN = 1.2 ", "Z_HINT = 1.0              # with a target error: the height within that error still counts this much (vertical chamber)\nSEARCH_SPIN = 1.2 ")
rep("""        dz = max(0.0, abs(float(d[2])) - self.terr)
        return float(np.hypot(dxy, DZ_W * dz))""",
    """        dz = max(0.0, abs(float(d[2])) - self.terr)
        return float(np.hypot(dxy, DZ_W * dz)) + Z_HINT * min(abs(float(d[2])), self.terr)""")
open(sys.argv[2], "w", encoding="utf-8").write(src)
