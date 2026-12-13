"""Patch (v55): the cruise cap is the airframe's horizontal one, not a 3D one. The simulator caps across at
max_speed_xy and up/down at max_speed_z separately; capping |v| (3D) at VMAX cut the speed across whenever we
climbed or sank (11 s per run exploring, 5 s home). Braking for rock ahead stays on the 3D speed along the line
of flight; corners are taken at the speed across they allow. usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''            vlim = max(0.3, min(VMAX, np.sqrt(2 * BRAKE_A * max(0.0, fwd - BRAKE_MARGIN))))
            if sp > vlim:
                v = v * (vlim / sp)
''', '''            vlim = max(0.3, np.sqrt(2 * BRAKE_A * max(0.0, fwd - BRAKE_MARGIN)))
            if sp > vlim:
                v = v * (vlim / sp)
            h = float(np.hypot(v[0], v[1]))
            if h > VMAX:                         # the airframe's cap is across only (up/down has its own)
                v = np.r_[v[:2] * (VMAX / h), v[2]]
''')
rep('''        lim = np.sqrt(v_c ** 2 + 2 * BRAKE_A * dist)
        sp = np.linalg.norm(v)
        return v * (lim / sp) if sp > lim else v
''', '''        lim = np.sqrt(v_c ** 2 + 2 * BRAKE_A * dist)
        sp = float(np.hypot(v[0], v[1]))         # the bend is across: up/down is not slowed for it
        return np.r_[v[:2] * (lim / sp), v[2]] if sp > lim else v
''')
open(sys.argv[2], 'wb').write(s.encode())
