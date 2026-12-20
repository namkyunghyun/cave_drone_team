"""r26 (rebuild branch): the survivor is somewhere in the ball of the stated error, so aim at all of it.

_aim_dist took the whole stated error off the distance across and off the height, each on its own. With 20 m the floor
of the shaft's room (19 m below the survivor) counted as level with it: nothing pulled us up, and error-20 flights
spent 15.2 s below 10 m there against 8.4 s with error 0 (40 seeds). Now: the mean distance to points spread evenly
over the ball (no more is assumed than "at most this far off"). With error 0, or the survivor seen, nothing changes.
    python runs/slam/patches/r26_ball_aim.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("EDGE_M = 2.0  ", """BALL_N = 64               # points spread evenly over the ball of the stated error, for the frontier score
EDGE_M = 2.0  """)
rep('''        """Distance left to the survivor for the frontier score: only what lies beyond the stated error counts,
        across and up separately, and height DZ_W times."""
        d = np.asarray(p) - aim
        dxy = max(0.0, float(np.hypot(d[0], d[1])) - self.terr)
        dz = max(0.0, abs(float(d[2])) - self.terr)
        return float(np.hypot(dxy, (1.0 + (DZ_W - 1.0) * self._nearness(dxy)) * dz))
''', '''        """Distance left to the survivor for the frontier score, height DZ_W times: the mean over the ball of the
        stated error (it can be anywhere in there), or from the survivor itself once seen."""
        d = np.asarray(p) - aim
        if self.terr > 0.0 and self.survivor is None:
            d = d - self.terr * BALL
        d = np.atleast_2d(d)
        dxy = np.hypot(d[:, 0], d[:, 1])
        near = np.clip((DZ_FAR_M - dxy) / (DZ_FAR_M - DZ_NEAR_M), 0.0, 1.0)      # height counts near the survivor
        return float(np.hypot(dxy, (1.0 + (DZ_W - 1.0) * near) * d[:, 2]).mean())
''')
rep('''    def _nearness(self, dxy):
        """1 near the survivor (across), 0 far from it."""
        return float(np.clip((DZ_FAR_M - dxy) / (DZ_FAR_M - DZ_NEAR_M), 0.0, 1.0))

''', "")
i = src.index("\nclass ")
src = src[:i] + '''
def _ball(n):
    """n points spread evenly over the unit ball (a golden-angle spiral)."""
    k = np.arange(n) + 0.5
    r, z, a = (((k * 0.6180339887) % 1.0) ** (1 / 3)), 1 - 2 * k / n, k * np.pi * (3 - 5 ** 0.5)
    s = np.sqrt(1 - z * z)
    return np.c_[r * s * np.cos(a), r * s * np.sin(a), r * z]


BALL = _ball(BALL_N)

''' + src[i:]
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
