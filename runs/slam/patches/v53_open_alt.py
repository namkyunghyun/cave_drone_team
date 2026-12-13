"""Patch (v53, on v48): under no mapped rock within OPEN_H above, hold 3.5 m over the floor (was 2.2) and climb
to it at 0.6 m/s (was 0.3). The course rule: rock within 30 m above and below, else out of course after 1 s.
v52 s1/e20 flew at 3 m/s 1.2-1.9 m over the floor of the tall shaft at (148, -172) and was out of course;
2.2 m left no margin there and 0.3 m/s did not lift us in time. usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''OPEN_ALT, OPEN_H = 2.2, 20.0''', '''OPEN_ALT, OPEN_H = 3.5, 20.0''')
rep('''            v[2] = max(v[2], 0.3 if rd < OPEN_ALT - 0.4 else 0.0)   # open above: stay up''',
    '''            v[2] = max(v[2], OPEN_VZ if rd < OPEN_ALT - 0.4 else 0.0)   # open above: stay up''')
rep('''CEIL_DOWN = 0.4 ''', '''OPEN_VZ = 0.6             # m/s up to OPEN_ALT
CEIL_DOWN = 0.4 ''')
open(sys.argv[2], 'wb').write(s.encode())
