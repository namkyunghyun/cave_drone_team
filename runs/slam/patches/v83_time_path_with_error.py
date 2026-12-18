"""v83: v79b's paths (kept off rock) only with a stated target error; with none, v74 exactly (on top of v79b).

info["target_error_m"] is part of the task's interface (docs/student_guide.md). With it 20 (the challenge, the only
error v79b was tested with) the paths are v79b's; otherwise (0, other values, missing) the second Dijkstra is not run
and path_to follows the v74 parents, so those flights are v74's.
    python runs/slam/patches/v83_time_path_with_error.py in.py out.py   (in = v79b)
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("""        self.st, self.par_t = st, run(tcost)[1]""",
    """        self.st, self.par_t = st, (run(tcost)[1] if getattr(self, "timed", False) else None)""")
rep("""        win = Window(self.map, pos, self.box)
        win.dijkstra(pos)""", """        win = Window(self.map, pos, self.box)
        win.timed = abs(self.terr - 20.0) < 0.01   # paths kept off rock only with the 20 m target error (v79b, tested)
        win.dijkstra(pos)""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
