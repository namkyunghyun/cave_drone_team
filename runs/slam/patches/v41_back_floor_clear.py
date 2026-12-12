"""Patch: on the way home the carrot stays at least 1 m over the floor the range finder sees (v41). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        else:
            carrot = self._carrot(pos)
''', '''        else:
            carrot = self._carrot(pos)
            rd0 = obs.range_down
            if self.phase == "back" and carrot is not None and rd0 is not None and np.isfinite(rd0) and rd0 < BACK_FLOOR_M:
                # crumbs can sit a metre low (height fix off over a ledge): following them pinned us to the ledge
                carrot = np.array(carrot, float)
                carrot[2] = max(carrot[2], pos[2] - rd0 + BACK_FLOOR_M)
''')
rep('''GPS_HOLD = 1.0
''', '''GPS_HOLD = 1.0
BACK_FLOOR_M = 1.0        # way home: the carrot stays this far over the floor seen below
''')
open(sys.argv[2], 'wb').write(s.encode())
