"""v78: the way home costs what it takes to fly it (on top of v74).

w74 error 0: ~12 s a flight on the way home (23 s exploring) are flown under 2.8 m/s with rock within 1 m, at a median
1.55 m/s (TIGHT_M caps 2 m/s, the yellow zone the closing speed). The straightened legs kept only 2 voxels (rock
surface ~0.75 m) and the whole-map cost made a voxel next to rock only 1.3x a mid-passage one, so the path hugged the
inside of bends. Now voxels with less than TIGHT_CLEAR_V clearance cost TIGHT_X more (the time ratio there) and the
straightened legs keep TIGHT_CLEAR_V unless the raw path has less. Speed limits untouched.
    python runs/slam/patches/v78_time_cost_home.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("SMOOTH_CLEAR_V = 2.0 ", "TIGHT_CLEAR_V, TIGHT_X = 3.0, 1.8   # clearance (voxels) below which we fly slowly (rock within ~1.2 m): cost x\n"
    "SMOOTH_CLEAR_V = 3.0 ")
rep("""                * (1.0 + TRACK_W * np.maximum(0.0, dtrack - TRACK_FAR_M))) * RES""",
    """                * (1.0 + TRACK_W * np.maximum(0.0, dtrack - TRACK_FAR_M))
                * np.where(clear.reshape(-1)[flat] < TIGHT_CLEAR_V, TIGHT_X, 1.0)) * RES""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
