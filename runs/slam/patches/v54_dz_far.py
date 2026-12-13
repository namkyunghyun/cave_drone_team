"""Patch (v54, on v53): the height weight DZ_W in the frontier score fades with the distance across to the
survivor: full within DZ_NEAR_M, 1 beyond DZ_FAR_M. Far off, a frontier 8 m up near the entrance looked as
good as the floor penalty for it (s76313 climbed to the entrance ceiling and back twice, 20 s); near the survivor
the stacked levels still need the full weight (the chamber at (150, -178) is 60 m from it). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        d = np.asarray(p) - aim
        dxy = max(0.0, float(np.hypot(d[0], d[1])) - self.terr)
        dz = max(0.0, abs(float(d[2])) - self.terr)
        return float(np.hypot(dxy, DZ_W * dz))
''', '''        d = np.asarray(p) - aim
        h = float(np.hypot(d[0], d[1]))
        dxy = max(0.0, h - self.terr)
        dz = max(0.0, abs(float(d[2])) - self.terr)
        w = 1.0 + (DZ_W - 1.0) * float(np.clip((DZ_FAR_M - h) / (DZ_FAR_M - DZ_NEAR_M), 0.0, 1.0))
        return float(np.hypot(dxy, w * dz))
''')
rep('''DZ_W = 5.0 ''', '''DZ_NEAR_M, DZ_FAR_M = 80.0, 160.0   # DZ_W in full within this far across from the survivor, 1 beyond that
DZ_W = 5.0 ''')
open(sys.argv[2], 'wb').write(s.encode())
