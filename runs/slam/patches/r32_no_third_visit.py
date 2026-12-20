"""r32 (rebuild branch): a search place chosen for the third time is given up after that visit (on top of r31).

r30/r31 seed 61 error 20 (441 s): the way on in the south and a few cells in the north beat each other in turn,
depending on where we were (y -218 <-> -223, five times), and later it went round the same places for 90 s.
r31's "no way there" did not touch it. A leg = the goal becomes a search place more than REVISIT_M from the last one.
    python runs/slam/patches/r32_no_third_visit.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("STAY_M, STAY_S = ", "REVISIT_M, REVISIT_N = 2.0, 3   # a search place (within this) chosen this many times over: given up after that\nSTAY_M, STAY_S = ")
rep("        self.search_t = None                # when", "        self.legs, self.leg = [], None      # search places chosen so far; the one we are on the way to\n        self.search_t = None                # when")
rep("        self.goal, self.goal_kind = best, kind\n", """        if kind != "search" or best is None:
            self.leg = None
        elif self.leg is None or np.linalg.norm(best - self.leg) > REVISIT_M:
            self.leg = np.asarray(best, float).copy()
            self.legs.append(self.leg)
            if sum(np.linalg.norm(q - self.leg) <= REVISIT_M for q in self.legs) >= REVISIT_N:
                self.skips.append(self.leg)          # going round in circles
        self.goal, self.goal_kind = best, kind
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
