"""v79: v78, and the planning window's paths (exploring) cost the same way.
    python runs/slam/patches/v79_time_cost_window.py in.py out.py   (in = v78)
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("""        cost = (1.0 + CENTRE_W / np.maximum(self.clear, 1.0)).reshape(-1) * RES   # a little toward the middle""",
    """        cost = ((1.0 + CENTRE_W / np.maximum(self.clear, 1.0))      # a little toward the middle, and the time
                * np.where(self.clear < TIGHT_CLEAR_V, TIGHT_X, 1.0)).reshape(-1) * RES   # it takes next to rock""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
