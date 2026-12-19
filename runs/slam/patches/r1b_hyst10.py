"""r1b (rebuild branch): keep the frontier goal unless another scores 10 m better, not 5 (on top of w89).

Loss analysis: outbound flies ~389 m along the final route where the way home is ~357 m, plus ~33 m off it; goal
swaps make zigzags. A stickier goal should cut the swaps; the patience rules still drop a goal that stops paying.
    python runs/slam/patches/r1b_hyst10.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("HYST_M = 5.0 ", "HYST_M = 10.0")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
