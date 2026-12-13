"""v63 = v62 + down at the airframe's 1.5 m/s (up stays 1.2: the ceiling's suction adds up to 0.45 m/s, and 2 m/s
into rock is a crash). About 23 s a flight are flown down at the 1.2 limit, 12 of them in the shaft on the way home.
usage: python v63_down_fast.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('VZ_MAX = 1.2              # m/s up or down\n', 'VZ_MAX = 1.2              # m/s up (the suction of a ceiling adds to it)\nVZ_DOWN = 1.5             # m/s down, the airframe\'s limit\n')
rep('v[2] = np.clip(v[2], -VZ_MAX, VZ_MAX)', 'v[2] = np.clip(v[2], -VZ_DOWN, VZ_MAX)')
open(sys.argv[2], 'w').write(s)
