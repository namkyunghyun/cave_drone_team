"""v61 = v59 + the contact counts only while we do not slide, and must hold longer. The rangefinder also reads nothing
a few cm over the floor: v60 e0 s66585 (v59's landing code) gave the land command sliding at 0.5 m/s, floated up
and drifted out of the circle; 10 of 84 flights did not settle at once.
usage: python v61_settled.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('HOLD_VZ, CONTACT_N = 1.0, 2 ', 'HOLD_VZ, CONTACT_N = 1.0, 4 ')
rep('self.contact = self.contact + 1 if self.touch and alt is None else 0',
    'self.pressed = self.touch and alt is None\n'
    '            self.contact = self.contact + 1 if self.pressed and self.vxy < LAND_V else 0')
rep('v[2] = -HOLD_VZ if self.contact else -TOUCH_VZ', 'v[2] = -HOLD_VZ if self.pressed else -TOUCH_VZ')
rep('self.touch, self.contact = False, 0 ', 'self.touch, self.pressed, self.contact = False, False, 0 ')
open(sys.argv[2], 'w').write(s)
