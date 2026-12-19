"""r8 (rebuild branch): never wait for ever beside the survivor.

r5b seed 11 (error 0) hovered 440 s and failed, r2c seed 11 hovered 115 s at the same spot: the "target" goal may be up
to 3 m from a point 1 m above the target (so up to 4 m from the target), but the LOOK_S clock only ran within 3 m of the
target. It stood 3.44 m away, rock between, the clock never started. mac89 and the submission have the same gap.
Now standing at the goal itself runs a clock: HOLD_S with nothing detected = search on; with the survivor detected but
further than a rescue, only places within rescue distance count as reached. Flights that do not stop are unchanged.
    python runs/slam/patches/r8_no_endless_wait.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("SEARCH_MIN_M = 5.0 ", """HOLD_M, HOLD_S = 1.0, 4.0   # this near the place beside the survivor for this many s and no rescue: go on
SEARCH_MIN_M = 5.0 """)
rep("        self.survivor = None ", """        self.hold_t, self.too_far = None, False   # standing beside the survivor since; seen, but out of reach from there
        self.survivor = None """)
rep("                near = dt < 2.0\n", """                near = dt < 2.0
                if self.too_far:
                    near &= np.linalg.norm(ctr - self.survivor, axis=1) < RESCUED_M - 0.3
""")
rep("        yaw_rate = 0.0\n        to_t = self.target - pos\n", """        if self.phase == "explore" and self.goal_kind == "target" and self.goal is not None \\
                and np.linalg.norm(np.asarray(self.goal) - pos) < HOLD_M:
            self.hold_t = obs.t if self.hold_t is None else self.hold_t
            if obs.t - self.hold_t > HOLD_S:
                if self.survivor is None:
                    self.target_done = True
                else:
                    self.too_far = True
                self.hold_t, self.next_plan = None, 0.0
        else:
            self.hold_t = None
        yaw_rate = 0.0
        to_t = self.target - pos
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
