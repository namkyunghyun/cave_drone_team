"""v76: no flip-flop up and down a vertical chamber (on top of v74).

w74/w75 error 20 70215, 47209, 6, 65736, 46284: 50-118 s in the vertical chamber (150, -180) (median of all flights
28 s). The given coordinate lay at the chamber's height (z 5-10), so frontiers at its floor and up the shaft scored
alike; each time we reached one up the shaft the next above was not seen yet (blind cone above) and one at the floor
won, then going down we saw the shaft again: the goal swapped every few s. Now a new frontier goal more than FLIP_DZ
the other way from where we have been going (FLIP_DZ in the last FLIP_T s) costs FLIP_W more.
    python runs/slam/patches/v76_no_flip.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("SEARCH_SPIN = 1.2 ",
    "FLIP_T, FLIP_DZ, FLIP_W = 6.0, 2.0, 10.0   # gone this far up (down) in this many s: a new goal this far below\n"
    "                          # (above) us costs this much more (no flip-flop in a vertical chamber)\n"
    "SEARCH_SPIN = 1.2 ")
rep("""        self.zhist, self.lean = [], None    # floor heights under us (height fix); last lean direction""", """        self.zhist, self.lean = [], None    # floor heights under us (height fix); last lean direction
        self.ztrack = []                    # (t, z) at each replan: which way we have been going""")
rep("""        # 2. remembered frontiers: cost to get there + straight distance to the survivor
        if best is None and self.mem:""", """        # 2. remembered frontiers: cost to get there + straight distance to the survivor
        self.ztrack = [h for h in self.ztrack if obs.t - h[0] <= FLIP_T] + [(obs.t, float(pos[2]))]
        went = pos[2] - self.ztrack[0][1]
        if best is None and self.mem:""")
rep("""                if k != self.goal_key:               # new goals: not one right beside us (the chased one is exempt)
                    s += GOAL_NEAR_W * max(0.0, GOAL_MIN_M - float(np.linalg.norm(p - pos)))""",
    """                if k != self.goal_key:               # new goals: not one right beside us (the chased one is exempt)
                    s += GOAL_NEAR_W * max(0.0, GOAL_MIN_M - float(np.linalg.norm(p - pos)))
                    if abs(went) > FLIP_DZ and (p[2] - pos[2]) * went < 0 and abs(p[2] - pos[2]) > FLIP_DZ:
                        s += FLIP_W                  # back the way we have been going""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
