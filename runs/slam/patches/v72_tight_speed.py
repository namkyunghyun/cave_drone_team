"""v72: with rock within TIGHT_M, fly at most TIGHT_V horizontally (on top of v71b; not while landing).

v70b seed 4 (error 20): on the way back at 2.86 m/s through the gap at (121, -123) with rock 0.9 m away, a ledge showed
up 1.1 m ahead within one sweep; we hit it, stuck under it, and the ceiling suction plus wall turbulence (more than the
flight controller's 4 m/s^2) dragged us up into the rock at 2.48 m/s. v66 and v68d flew the same gap at 2.88 m/s and
were lucky. About 5 s/flight from the logs.
    python runs/slam/patches/v72_tight_speed.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("YELLOW_M = 1.2 ",
    "TIGHT_M, TIGHT_V = 1.0, 2.0   # rock this close: at most this fast horizontally (a ledge can show up 1 m ahead)\n"
    "YELLOW_M = 1.2 ")
rep("        v, fwd, near = self._limit(obs, v)\n",
    "        v, fwd, near = self._limit(obs, v)\n"
    "        sxy = float(np.hypot(v[0], v[1]))\n"
    "        if self.phase != \"home\" and near < TIGHT_M and sxy > TIGHT_V:\n"
    "            v[:2] = v[:2] * (TIGHT_V / sxy)\n")
open(sys.argv[2], "w", encoding="utf-8").write(src)
