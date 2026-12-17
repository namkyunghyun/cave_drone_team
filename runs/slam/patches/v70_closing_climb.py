"""v70: climb at most CLOSE_CLIMB_V for CLOSE_HOLD_S once the nearest rock is within CLOSE_M and came CLOSE_DR m
closer in the last 0.5 s while we climb (on top of v68d).

Every hard hit (1.44-2.14 m/s over v66-v69b, 73 flights each; v68a/v68c/v69b broke the frame) was a 1.2 m/s climb
under rock the LiDAR cannot see straight above: the nearest return then shrinks from 2 m to 0.5 m within a second
while the map still shows nothing above, so neither the mapped-ceiling rule nor the suction check (needs 1.6 m/s)
fires in time. Measured on the logs this fires 0.3-1.5 s before all 13 hard hits, about 3 s/flight of slower climb.
    python runs/slam/patches/v70_closing_climb.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("VZ_BLIND = 0.3 ",
    "CLOSE_M, CLOSE_DR, CLOSE_CLIMB_V, CLOSE_HOLD_S = 2.0, 0.3, 0.5, 1.0   # rock closing in while we climb: slow\n"
    "VZ_BLIND = 0.3 ")
rep("        self.prev_z = None\n",
    "        self.prev_z = None\n"
    "        self.near_hist, self.close_until = [], -1.0   # (t, nearest rock) for the last 0.5 s; slow climb until\n")
rep('        if v[2] > VZ_BLIND and self.phase != "home":\n',
    '        self.near_hist = [h for h in self.near_hist if h[0] >= obs.t - 0.55] + [(obs.t, near)]\n'
    '        if self.phase != "home" and v[2] > CLOSE_CLIMB_V and near < CLOSE_M \\\n'
    '                and self.near_hist[0][0] <= obs.t - 0.45 and self.near_hist[0][1] - near > CLOSE_DR:\n'
    '            self.close_until = obs.t + CLOSE_HOLD_S\n'
    '        if self.phase != "home" and obs.t < self.close_until:\n'
    '            v[2] = min(v[2], CLOSE_CLIMB_V)   # climbing into rock the LiDAR cannot see above: hard hits\n'
    '        if v[2] > VZ_BLIND and self.phase != "home":\n')
open(sys.argv[2], "w", encoding="utf-8").write(src)
