"""v57: over the base, come down the last bit ourselves, slowly, and give the land command only just above the floor.
Why (v56 e0 s5, simulator code read only): the simulator's landing asks its flight controller for 0.5 m/s down; the
P term gives 1.5 m/s^2, the floor's ground effect gives up to 1.47 m/s^2 up, and the integral only builds on errors
under 0.3 m/s. Landed from 0.8 m (above the ground effect) the integral holds nothing against it and the drone can
hang 0.2 m over the floor; the landing does not hold position, and floor turbulence pushed it 3 m off in 12 s.
Coming down at TOUCH_VZ (error under 0.3 m/s) the integral takes up the ground effect on the way; the landing then
starts with it. Like v47 (rejected: tested before the cause was known), slower and the land command waits
for TOUCH_ALT. usage: python v57_soft_touch.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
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
                self.touch_t = obs.t                 # over the base, slow and low: the last bit down ourselves
            if (self.touch_t is not None and ((alt is not None and alt < TOUCH_ALT) or obs.t - self.touch_t > TOUCH_S)) \\
                    or (obs.t - self.best_t > HOME_STUCK and dxy < HOME_GIVE_UP_M) or obs.t - self.best_t > 3 * HOME_STUCK:
                return Command(land=True)
''')
rep('''            want = LAND_ALT if dxy < LAND_NEAR_M else HOME_ALT
''', '''            want = LAND_ALT if dxy < LAND_NEAR_M else HOME_ALT
            if self.touch_t is not None:
                want = -1.0                          # carrot below the floor: KP brings it to TOUCH_VZ below
''')
rep('''        yaw_rate = 0.0
''', '''        if self.touch_t is not None:
            v[2] = -TOUCH_VZ                     # final descent at a steady, slow rate
        yaw_rate = 0.0
''')
rep('''LAND_V = 0.3 ''', '''TOUCH_VZ, TOUCH_ALT, TOUCH_S = 0.2, 0.3, 8.0   # final descent: m/s down till range-down under this, then land
LAND_V = 0.3 ''')
open(sys.argv[2], 'w').write(s)
