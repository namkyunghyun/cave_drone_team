"""Patch: no low flight under a column with no rock mapped above (v35). usage: in.py out.py

Sim rule: inside the cave there must be rock within 30 m above and below, or after 1 s the run ends "out of course".
Under the tall shaft (150, -178) that ceiling is ~31.5 m over the floor: v30/v34 with a survivor on the floor there
(test f5) went down to 1.5 m over the floor to reach it and were ended 0.2 s after finding it (v12 seed 3 too).
The LiDAR never sees straight up, so 'no rock mapped within OPEN_H m above' is only a maybe -- it is all we have.
There we do not go down below OPEN_ALT over the floor; a survivor lying on the floor is still within the 3 m.
"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''CEIL_DOWN = 0.4 ''', '''OPEN_ALT, OPEN_H = 2.2, 20.0   # v35: no rock mapped within OPEN_H m straight above: do not go down below OPEN_ALT m
                          # over the floor (the course ends where rock is not within 30 m above; seen at 1.5 m)
CEIL_DOWN = 0.4 ''')
rep('''        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]''',
'''        if self.phase in ("explore", "back") and rd < OPEN_ALT and v[2] < 0.3 and not rock_above \\
                and not any(self.map.value(pos + [0, 0, h]) >= OCC_T for h in np.arange(1.0, OPEN_H + 0.1, 0.5)):
            v[2] = max(v[2], 0.3 if rd < OPEN_ALT - 0.4 else 0.0)   # open above: stay up (v35)
        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]''')
s = s.replace('(v34) asked down and not going down = stuck to the ceiling: full speed down for a second.',
              '(v34) asked down and not going down = stuck to the ceiling: full speed down for a second;\n'
              '(v35) with no rock mapped straight above, no lower than OPEN_ALT over the floor (course rule).')
open(sys.argv[2], 'wb').write(s.encode())
