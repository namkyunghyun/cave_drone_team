"""Patch (v52, on v48): the frontier score's distance to the survivor takes the stated error off the 3D distance
(to the ball of radius terr round the given position) and splits what is left across and up in the same ratio.
Before, terr came off across and up separately: with terr 20 a survivor 18 m above counted as level, the height
weight DZ_W was lost and error-20 runs searched the low frontiers of the chamber at (150, -178) for 11-58 s
(error 0: 6-16 s). With terr 0 nothing changes. usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        """Distance left to the survivor for the frontier score: only what lies beyond the stated error counts,
        across and up separately, and height DZ_W times."""
        d = np.asarray(p) - aim
        dxy = max(0.0, float(np.hypot(d[0], d[1])) - self.terr)
        dz = max(0.0, abs(float(d[2])) - self.terr)
        return float(np.hypot(dxy, DZ_W * dz))
''', '''        """Distance left to the survivor for the frontier score: the distance to the ball of the stated error,
        split across and up in the ratio of the whole, and height DZ_W times. (Taking terr off each part alone
        made a survivor 18 m up count as level when terr is 20.)"""
        d = np.asarray(p, float) - aim
        n = float(np.linalg.norm(d))
        k = max(0.0, 1.0 - self.terr / n) if n > 0.0 else 0.0
        return k * float(np.hypot(np.hypot(d[0], d[1]), DZ_W * d[2]))
''')
open(sys.argv[2], 'wb').write(s.encode())
