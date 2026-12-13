"""v62 = v61 (CONTACT_N 2) + land on our own position (odometry + scan matching), not on the GPS. The GPS error wanders
by 1 m per axis: centred perfectly on it, e^-4.5 = 1.1 % of landings are more than 3 m off. Over 155 flights GPS minus
our own estimate had a std of 0.75 m per axis, about what the GPS error alone gives. A GPS further off than it can
be wrong still takes over: our estimate is lost then.
usage: python v62_land_on_own_fix.py in.py out.py   (in = v61)"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('HOLD_VZ, CONTACT_N = 1.0, 4 ', 'HOLD_VZ, CONTACT_N = 1.0, 2 ')
rep('Localisation  odometry; GPS outside the cave for the landing. On',
    'Localisation  odometry; outside the cave the GPS, whose error is larger, only nudges it for the landing. On')
rep('LAND_V = 0.3 ', '''GPS_K, GPS_ERR_M = 0.2, 2.5    # landing: trust our own position, corrected by this much of the GPS difference, or all
                               # of it beyond GPS_ERR_M (the GPS error wanders by 1 m per axis, ours is smaller)
LAND_V = 0.3 ''')
rep('''            gp = self.P + (self.gps_off if self.gps_off is not None else 0.0)
''', '''            off = self.gps_off.copy() if self.gps_off is not None else np.zeros(3)
            off[:2] *= max(GPS_K, 1 - GPS_ERR_M / max(float(np.linalg.norm(off[:2])), 0.1))
            gp = self.P + off
''')
rep(' - (self.gps_off if self.gps_off is not None else 0)\n', ' - off\n')
open(sys.argv[2], 'w').write(s)
