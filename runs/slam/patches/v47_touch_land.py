"""Patch: over the base, come down ourselves at TOUCH_VZ to TOUCH_ALT and only then give the land command (v47).
The simulator's own landing drops at 0.5 m/s and ignores us; touching down faster than 0.6 m/s does not count as
landed, and the drone slid 2-3 m out of the base circle. usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.best_d, self.best_t = np.inf, 0.0
''', '''        self.best_d, self.best_t = np.inf, 0.0
        self.touch_t = None       # time the final descent over the base began
''')
rep('''            if (dxy < LAND_R and self.vxy < LAND_V and low) or (obs.t - self.best_t > HOME_STUCK and dxy < HOME_GIVE_UP_M)                     or obs.t - self.best_t > 3 * HOME_STUCK:
                return Command(land=True)
''', '''            if self.touch_t is None and dxy < LAND_R and self.vxy < LAND_V and low:
                self.touch_t = obs.t                 # over the base, slow and low: down the last bit ourselves
            if (self.touch_t is not None and ((alt is not None and alt < TOUCH_ALT) or obs.t - self.touch_t > TOUCH_S)) \\
                    or (obs.t - self.best_t > HOME_STUCK and dxy < HOME_GIVE_UP_M) or obs.t - self.best_t > 3 * HOME_STUCK:
                return Command(land=True)
''')
rep('''        yaw_rate = 0.0
''', '''        if self.touch_t is not None:
            v[2] = -TOUCH_VZ                     # final descent: no floor rule (it holds us at 0.6 m)
        yaw_rate = 0.0
''')
rep('''LAND_V = 0.3 ''', '''TOUCH_VZ, TOUCH_ALT, TOUCH_S = 0.25, 0.25, 6.0   # final descent: m/s down till this high, then land (or after TOUCH_S)
LAND_V = 0.3 ''')
open(sys.argv[2], 'wb').write(s.encode())
