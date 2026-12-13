"""v58: press down onto the base ourselves and give the land command only when the hull touches the floor.
Once given, the landing cannot be steered or called off: hanging over the floor (ground effect) it drifts off with the
turbulence (v56 e0 s5, v57 e0 s13472). Pressing down ourselves we still hold position and can climb and try again.
Contact: the rangefinder reads nothing under 0.1 m, and it sits 0.09 m over the hull's underside.
From v53. usage: python v58_contact_land.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.best_d, self.best_t = np.inf, 0.0
''', '''        self.best_d, self.best_t = np.inf, 0.0
        self.touch = False        # pressing down onto the base
''')
rep('''            if (dxy < LAND_R and self.vxy < LAND_V and low) or (obs.t''', '''            if dxy < LAND_R and self.vxy < LAND_V and low:
                self.touch = True
            elif dxy > TOUCH_R:
                self.touch = False                   # pushed off: up again, and once more
            if (self.touch and alt is None) or (obs.t''')
rep('''        yaw_rate = 0.0
''', '''        if self.phase == "home" and self.touch:
            v[2] = -TOUCH_VZ                         # past the floor rules above, against the ground effect
        yaw_rate = 0.0
''')
rep('''LAND_V = 0.3 ''', '''TOUCH_VZ, TOUCH_R = 0.6, 1.5   # press down at this speed; give up the attempt this far (m) from the base
LAND_V = 0.3 ''')
open(sys.argv[2], 'w').write(s)
