"""mac84: the closing-rock climb hold (v70/v70b) only when we are nearly hovering sideways (on top of v74).

Why: v72/v74 exploration spends ~16 s a flight with the climb held (0.5 m/s, or stopped within 1.3 m) by v70b, and
76 % of that time we fly sideways faster than 1 m/s: the nearest rock closing in is a wall we pass, not rock above.
All 13 hard climb hits behind v70 (docs v68_v70 4.) had less than 1 m/s sideways: the LiDAR-blind rock above.
Now the hold is armed only while the measured ground speed is below CLOSE_VXY. A hold already armed runs its 1 s.
    python runs/slam/patches/mac84_close_slow_only.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("CLOSE_STOP_M = 1.3 ",
    "CLOSE_VXY = 1.0          # ... armed only below this ground speed (faster, the closing rock is a wall we pass)\n"
    "CLOSE_STOP_M = 1.3 ")
rep("""        if self.phase != "home" and v[2] > CLOSE_CLIMB_V and near < CLOSE_M \\
                and self.near_hist[0][0] <= obs.t - 0.45 and self.near_hist[0][1] - near > CLOSE_DR:""",
    """        if self.phase != "home" and v[2] > CLOSE_CLIMB_V and near < CLOSE_M and self.vxy < CLOSE_VXY \\
                and self.near_hist[0][0] <= obs.t - 0.45 and self.near_hist[0][1] - near > CLOSE_DR:""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
