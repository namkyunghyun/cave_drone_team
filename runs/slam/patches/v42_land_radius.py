"""Patch: land only within LAND_R of the base by our GPS estimate (was HOME_R 1.5 m) (v42). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''            if (dxy < HOME_R and self.vxy < LAND_V and low)''', '''            if (dxy < LAND_R and self.vxy < LAND_V and low)''')
rep('''LAND_V = 0.3 ''', '''LAND_R = 0.7              # m: land this close to the base by our GPS estimate (the GPS is off by ~1 m, up to 2.5;
                          # the rule is 3 m: from 1.5 m a 2 m GPS error landed us outside)
LAND_V = 0.3 ''')
open(sys.argv[2], 'wb').write(s.encode())
