"""r19 (rebuild branch): turning costs time, so it counts in the choice of the next frontier (on top of r13).

Fork to shaft, 39 flights: 23 m more across and 9 m more up and down than on the way home, 19 goal switches. The score
took the way to a frontier as if we stood still: one behind us cost the same as one ahead. Now a frontier costs up to
2 x TURN_W metres more the further it is off our direction of flight (3D), in proportion to our speed. Frontiers only:
the survivor, the search and the way home are unchanged. (r17, the same height score within a passage, was 9 s slower.)
    python runs/slam/patches/r19_turn_cost.py in.py out.py <TURN_W>
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("DZ_W = 5.0 ", f"""TURN_W = {float(sys.argv[3])}              # m: a frontier square to our flight direction costs this much more, one behind us twice it
DZ_W = 5.0 """)
rep("        if self.prev_xy is not None:\n", """        if self.prev_pos is not None:
            self.vel = 0.7 * self.vel + 0.3 * (pos - self.prev_pos) / dt
        self.prev_pos = pos.copy()
        if self.prev_xy is not None:
""")
rep("        self.hold_t, self.too_far = None, False ", """        self.prev_pos, self.vel = None, np.zeros(3)   # for the turn cost
        self.hold_t, self.too_far = None, False """)
rep("                s = c + self._aim_dist(p, aim) + ", """                turn = (p - pos) / (np.linalg.norm(p - pos) + 1e-9)
                turn = TURN_W / T_VXY * max(0.0, float(np.linalg.norm(self.vel) - self.vel @ turn))
                s = c + turn + self._aim_dist(p, aim) + """)
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
