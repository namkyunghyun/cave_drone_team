"""r12 (rebuild branch): the search can neither hover for ever nor shuttle (on top of r8; the "onward" part needs r9).

Seeds 50-79 error 20: mac89 failed twice. Seed 58 = the endless wait r8 fixes. Seed 50 hovered 430 s over a "search"
place 2.4 m below that the open-altitude rule does not let us go down to: r8 watched only the "target" goal, and in 3D.
r9 seed 61 shuttled 350 s between two ends of the hall and was rescued at 541 s.
1. The hold clock runs for "target" and "search" goals, by distance across (HOLD_M) and up to HOLD_DZ_M in height.
   A "search" place held HOLD_SEARCH_S (more than a full turn) without a detection: its cells are dropped.
2. onward: a frontier counts by how far it is from every place we already looked from: one that is still there after we
   stood beside it is a crevice, not a passage. After ONWARD_S of searching, frontiers no longer compete at all.
    python runs/slam/patches/r12_search_never_stuck.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("HOLD_M, HOLD_S = 1.0, 4.0 ", """HOLD_DZ_M, HOLD_SEARCH_S, SKIP_M = 3.5, 7.0, 3.0   # ... this far above/below it, too; a search place: this long, then
#                           the cells this near it are dropped from the search
HOLD_M, HOLD_S = 1.0, 4.0 """)
rep("        self.hold_t, self.too_far = None, False ", """        self.skips = []                     # search places held without a detection
        self.hold_t, self.too_far = None, False """)
i = src.index('        if self.phase == "explore" and self.goal_kind == "target" and self.goal is not None \\\n'
              '                and np.linalg.norm(np.asarray(self.goal) - pos) < HOLD_M:')
j = src.index("        yaw_rate = 0.0\n        to_t = self.target - pos\n", i)
src = src[:i] + '''        off = np.abs(np.asarray(self.goal) - pos) if self.goal is not None else np.full(3, np.inf)
        if self.phase == "explore" and self.goal_kind in ("target", "search") \\
                and np.hypot(off[0], off[1]) < HOLD_M and off[2] < HOLD_DZ_M:
            self.hold_t = obs.t if self.hold_t is None else self.hold_t
            if obs.t - self.hold_t > (HOLD_S if self.goal_kind == "target" else HOLD_SEARCH_S):
                if self.goal_kind == "search":
                    self.skips.append(np.asarray(self.goal, float).copy())
                elif self.survivor is None:
                    self.target_done = True
                else:
                    self.too_far = True
                self.hold_t, self.next_plan = None, 0.0
        else:
            self.hold_t = None
''' + src[j:]
rep("                if np.any(inball):\n", """                if self.skips:
                    inball &= cKDTree(np.array(self.skips)).query(ctr)[0] > SKIP_M
                if np.any(inball):
""")
rep("        self.goal, self.goal_kind = best, kind\n", """        if best is None:
            self.skips = []                      # nowhere left to go: look at the dropped places again
        self.goal, self.goal_kind = best, kind
""")
if "def _onward" in src:
    rep("RATE_NEW, RATE_KEEP = 150.0, 1.25 ", """ONWARD_S = 60.0           # s of searching after which frontiers no longer compete with the places on the map
RATE_NEW, RATE_KEEP = 150.0, 1.25 """)
    rep("        key, top = None, beat\n", """        self.search_t = t if self.search_t is None else self.search_t
        if t - self.search_t > ONWARD_S:
            return None
        key, top = None, beat
        looked = cKDTree(np.array(self.looks)[:, :3]) if self.looks else None
""")
    rep("        self.hold_t, self.too_far = None, False ", """        self.search_t = None                # when the search began
        self.hold_t, self.too_far = None, False """)
    rep("            r = RATE_NEW * min(1.0, e[\"n\"] / IG_N) /", """            new = 1.0 if looked is None else float(np.clip((looked.query(p)[0] - NEAR_M) / (SEE_M - NEAR_M), 0.0, 1.0))
            r = new * RATE_NEW * min(1.0, e["n"] / IG_N) /""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
