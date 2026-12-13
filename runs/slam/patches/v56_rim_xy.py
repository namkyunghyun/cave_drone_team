"""v56: an unreached frontier counts as 'no way there' only 4 m or more inside the window's sides.
Nearer the side the window's placement decides whether the way is found (v55 s8: a goal 2 m inside the
east side was reached from x 110, not from x 112; it lost its score, the goal swapped west and back for 50 s).
usage: python v56_rim_xy.py in.py out.py"""
import sys
src = open(sys.argv[1]).read()
a = "RIM_XY_V = "
assert a not in src
b = "MEM_FAILS = 3 "
assert src.count(b) == 1
src = src.replace(b, "RIM_XY_V = 8              # voxels: an unreached frontier this near the window's side is on the rim\n" + b)
c = """                if not np.isfinite(c) and win.inner(p, 3):   # well inside the window and not reached: no way there"""
assert src.count(c) == 1
src = src.replace(c, """                if not np.isfinite(c) and win.inner(p, 3) and np.all(i[:2] >= RIM_XY_V) \\
                        and np.all(i[:2] < win.size[:2] - RIM_XY_V):   # well inside the window, not reached: no way there""")
open(sys.argv[2], "w").write(src)
