"""v59 = v58 + wait until the contact holds (a bounce got the land command in the air: 10 of 100 landings).
v58: press down onto the base ourselves and give the land command only when the hull touches the floor.
Once given, the landing cannot be steered or called off: hanging over the floor (ground effect) it drifts off with the
turbulence (v56 e0 s5, v57 e0 s13472). Pressing down ourselves we still hold position and can climb and try again.
Contact: the rangefinder reads nothing under 0.1 m, and it sits 0.09 m over the hull's underside.
From v53. usage: python v59_contact_hold.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.best_d, self.best_t = np.inf, 0.0
''', '''        self.best_d, self.best_t = np.inf, 0.0
        self.touch, self.contact = False, 0   # pressing down onto the base; ticks on the floor in a row
''')
rep('''            if (dxy < LAND_R and self.vxy < LAND_V and low) or (obs.t''', '''            if dxy < LAND_R and self.vxy < LAND_V and low:
                self.touch = True
            elif dxy > TOUCH_R:
                self.touch = False                   # pushed off: up again, and once more
            self.contact = self.contact + 1 if self.touch and alt is None else 0
            if self.contact >= CONTACT_N or (obs.t''')
rep('''        yaw_rate = 0.0
''', '''        if self.phase == "home" and self.touch:
            v[2] = -HOLD_VZ if self.contact else -TOUCH_VZ                         # past the floor rules above, against the ground effect
        yaw_rate = 0.0
''')
rep('''LAND_V = 0.3 ''', '''HOLD_VZ, CONTACT_N = 1.0, 2    # on the floor press harder, and land once it held this many ticks (no bounce)
TOUCH_VZ, TOUCH_R = 0.6, 1.5   # press down at this speed; give up the attempt this far (m) from the base
LAND_V = 0.3 ''')
rep('''Search        near the survivor''', '''Landing       press down onto the base under our own control; the land command (irrevocable, no position hold) only
              once the hull rests on the floor, else ground effect and turbulence carry the drone off the base.
Search        near the survivor''')
open(sys.argv[2], 'w').write(s)
