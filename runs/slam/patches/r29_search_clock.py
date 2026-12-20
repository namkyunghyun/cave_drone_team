"""r29 (rebuild branch): the ONWARD_S clock starts with the search, not at take-off.

With a stated error _searching() is true all flight long, so r12's clock started on the first plan (t = 4 s) and the
60 s were over long before the search ball: openings never competed with the places on the map from r12 to r22 (r27
with RATE_NEW 150 and 250 flew 21 seeds exactly like r26). It now starts when the map first offers a place to search.
    python runs/slam/patches/r29_search_clock.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("        self.search_t = t if self.search_t is None else self.search_t\n", """        if self.search_t is None and beat <= 0.0:
            return None                              # nothing on the map to search yet: the search has not begun
        self.search_t = t if self.search_t is None else self.search_t
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
