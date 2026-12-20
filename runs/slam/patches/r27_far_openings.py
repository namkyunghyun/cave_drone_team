"""r27 (rebuild branch): openings in the search ball still count once they are outside the planning window.

Error-20 seeds 145 and 156 turned back from the far end of the hall for a few unseen cells. 20 m further the way on
was outside the window, _onward left it out altogether, and they mopped up the hall for 25 s before they went on.
Now such an opening costs what the breadcrumb track says, as in the frontier score outside the search.
    python runs/slam/patches/r27_far_openings.py in.py out.py [RATE_NEW]
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("""            if i is None or e["h"] > RATE_H or np.linalg.norm(p - self.target) > self._search_r():
                continue
            c = float(win.g[tuple(i)])
""", """            if e["h"] > RATE_H or np.linalg.norm(p - self.target) > self._search_r():
                continue
            if i is not None and win.inner(p, 1):
                c = float(win.g[tuple(i)])
            else:                                    # outside the window: along the track
                if gdist is None:
                    here = self._nearest_crumb(pos)
                    gdist = self._graph(here)[0] if here is not None else []
                if e["crumb"] is None or not len(gdist):
                    continue
                c = float(gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]]))
""")
rep("        key, top = None, beat\n", "        key, top, gdist = None, beat, None\n")
if len(sys.argv) > 3:
    rep("RATE_NEW, RATE_KEEP = 150.0,", f"RATE_NEW, RATE_KEEP = {float(sys.argv[3])},")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
