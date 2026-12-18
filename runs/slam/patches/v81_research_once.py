"""v81: the search ball looked at without a detection: look again once instead of leaving it (on top of v74).

With a stated error the survivor is inside the search ball. Both search stages (away from our track, then not faced by
the detector) can run out without a detection: w79 seed 4 error 20 passed close above the survivor at 193-200 s
(depression 31-48 deg) and saw nothing, w76 70215 the same at 198-204 s; the search then fell back to frontiers and
never came back (failure at 600 s; 335.7 s). Now the first time both stages run out, the detector's look record is
cleared and stage two starts over (once per flight).
    python runs/slam/patches/v81_research_once.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("""                    if not np.any(open_):
                        open_ = ~self._seen(ctr[inball])""", """                    if not np.any(open_):
                        open_ = ~self._seen(ctr[inball])
                    if not np.any(open_) and not self.relooked:   # all looked at, nothing: look again, once
                        self.relooked, self.looks = True, []
                        open_ = np.ones(int(inball.sum()), bool)""")
rep("""        self.looks, self.look_next = [], 0.0   # (x, y, z, yaw) near the search ball, every LOOK_DT s""", """        self.looks, self.look_next = [], 0.0   # (x, y, z, yaw) near the search ball, every LOOK_DT s
        self.relooked = False                  # the search ball was looked over once already without a detection""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
