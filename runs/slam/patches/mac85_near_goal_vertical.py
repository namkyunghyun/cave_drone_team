"""mac85: the near-goal penalty (GOAL_MIN_M) counts height twice (on top of v74).

Why: in the vertical shaft (150, -175) exploration takes ~11 s longer than the way home through it (v72 mac,
43 flights e0, median 31.7 vs 19.7 s). The LiDAR sees only ~33 deg up, so the frontiers are rings at the walls just
above us; new goals nearer than GOAL_MIN_M (6 m, 3-D) cost 10 per m more, so the pick is a frontier across the shaft,
not the one just above: we zigzag wall to wall, and each time at a wall the climb holds stop us. The penalty is there
to keep the speed across (no brake-and-go); a goal mostly above is climbed at VZ_MAX anyway. Now its distance is
hypot(horizontal, NEAR_DZ_K * height): a frontier 3 m above is "6 m away".
    python runs/slam/patches/mac85_near_goal_vertical.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("REPLAN_NEAR_M = 4.0 ",
    "NEAR_DZ_K = 2.0           # ... height counts this much more in that distance (up a shaft: the frontier just above)\n"
    "REPLAN_NEAR_M = 4.0 ")
rep("""                    s += GOAL_NEAR_W * max(0.0, GOAL_MIN_M - float(np.linalg.norm(p - pos)))""",
    """                    dn = float(np.hypot(np.linalg.norm((p - pos)[:2]), NEAR_DZ_K * (p - pos)[2]))
                    s += GOAL_NEAR_W * max(0.0, GOAL_MIN_M - dn)""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
