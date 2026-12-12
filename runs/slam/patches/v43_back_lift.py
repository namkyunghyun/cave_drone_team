"""Patch: stuck on the way home, the carrot goes LIFT_M higher per stuck spell (up to LIFT_MAX) till we make
progress again (v43). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.best_d, self.best_t = np.inf, 0.0
''', '''        self.best_d, self.best_t = np.inf, 0.0
        self.lift = 0.0           # m added to the carrot height on the way home after being stuck
''')
rep('''                if self.phase == "back":
                    self.back_skip = 0
''', '''                if self.phase == "back":
                    self.back_skip = 0
                    self.lift = 0.0
''')
rep('''                    self.back_skip += 2
''', '''                    self.back_skip += 2
                    self.lift = min(self.lift + LIFT_M, LIFT_MAX)
''')
rep('''        else:
            carrot = self._carrot(pos)
''', '''        else:
            carrot = self._carrot(pos)
            if self.phase == "back" and self.lift > 0 and carrot is not None:
                carrot = np.array(carrot, float)
                carrot[2] += self.lift
''')
rep('''GPS_HOLD = 1.0
''', '''GPS_HOLD = 1.0
LIFT_M, LIFT_MAX = 1.0, 2.0   # stuck on the way home: carrot this much higher per stuck spell, at most LIFT_MAX
                          # (the whole-map path crossed a ledge 0.5 m above its edge: the map is 0.5 m voxels and
                          # off by that; we pushed into the ledge face for 50-230 s)
''')
open(sys.argv[2], 'wb').write(s.encode())
