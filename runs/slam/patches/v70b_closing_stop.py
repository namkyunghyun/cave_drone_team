"""v70b: on top of v70, stop climbing while the slow-climb hold is on and the nearest rock is within CLOSE_STOP_M.

v70 22699: held at 0.5 m/s, the ceiling suction still sped us from 0.6 to 1.1 m/s over the last metre (1.46 m/s hit).
    python runs/slam/patches/v70b_closing_stop.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("CLOSE_M, CLOSE_DR, CLOSE_CLIMB_V, CLOSE_HOLD_S = 2.0, 0.3, 0.5, 1.0   # rock closing in while we climb: slow\n",
    "CLOSE_M, CLOSE_DR, CLOSE_CLIMB_V, CLOSE_HOLD_S = 2.0, 0.3, 0.5, 1.0   # rock closing in while we climb: slow\n"
    "CLOSE_STOP_M = 1.3        # ... and with it this close, stop climbing (0.5 m/s was still sucked up to 1.1)\n")
rep("            v[2] = min(v[2], CLOSE_CLIMB_V)   # climbing into rock the LiDAR cannot see above: hard hits\n",
    "            v[2] = min(v[2], CLOSE_CLIMB_V if near >= CLOSE_STOP_M else 0.0)   # climbing into rock the LiDAR cannot see above: hard hits\n")
open(sys.argv[2], "w", encoding="utf-8").write(src)
