"""r31 (rebuild branch): an opening the window found no way to is not picked again from outside the window (on r30).

r30 seed 61 error 20 (441 s, r22 307 s) flew y -218 <-> -223 five times: near, the opening lay inside the window and
was not reached (left out); from further off it was outside, the track estimate made it good again (r27).
As in the frontier score: each time it is well inside and not reached counts, MEM_FAILS times forgets it; after the
first one the track estimate is no longer used for it.
    python runs/slam/patches/r31_no_way_there.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("""                if e["crumb"] is None or not len(gdist):
                    continue
""", """                if e["crumb"] is None or not len(gdist) or e["fails"] > 0:
                    continue
""")
rep("""                c = float(gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]]))
            if not np.isfinite(c):
                continue
""", """                c = float(gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]]))
            if not np.isfinite(c):
                if win.inner(p, 3):                  # well inside the window and not reached: no way there
                    e["fails"] += 1
                    if e["fails"] >= MEM_FAILS:
                        del self.mem[k]
                        self.banned.add(k)
                continue
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
