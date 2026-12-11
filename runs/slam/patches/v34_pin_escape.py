"""Patch: get off a ceiling we are stuck to (v34). usage: in.py out.py

The guide: within 0.8 m of the ceiling the drone is sucked up with up to 35% of g and a weak down command does not
get it off; if we do not move the way we asked, treat it as stuck. The suction escape (-VZ_MAX) fired only while
rising faster than asked -- once pinned (vz 0) the ceiling rule kept asking CEIL_DOWN = 0.4 m/s, which the suction
cancels: v30 seed 425 hung 11.4 s under the first chamber's roof at 23 s (35 s pinned over the run).
"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''CEIL_DOWN = 0.4 ''', '''PIN_S, PIN_HOLD_S = 0.8, 1.0   # v34: asked down this long (s) without going down = stuck to the ceiling: full
                          # VZ_MAX down, held PIN_HOLD_S (out of the 0.8 m suction band). Lag alone stays under 0.8 s
CEIL_DOWN = 0.4 ''')
rep('''        self.prev_z = None
''', '''        self.prev_z = None
        self.prev_vzc, self.pin_s, self.unpin_t = 0.0, 0.0, -1.0   # v34: last vz asked, time asked down without going
''')
rep('''        if self.phase != "home" and vz_now > SUCK_VZ and vz_now > v[2] + 0.4:
            v[2] = -VZ_MAX                   # rising faster than asked: the ceiling is sucking us up, get out
''', '''        self.pin_s = self.pin_s + dt if self.prev_vzc < -0.25 and vz_now > -0.1 else 0.0
        if self.pin_s >= PIN_S:
            self.unpin_t = obs.t + PIN_HOLD_S
        if self.phase != "home" and vz_now > SUCK_VZ and vz_now > v[2] + 0.4:
            v[2] = -VZ_MAX                   # rising faster than asked: the ceiling is sucking us up, get out
        elif self.phase != "home" and obs.t < self.unpin_t and rd > FLOOR_UP_M + 0.4:
            v[2] = -VZ_MAX                   # asked down and not going down: stuck to the ceiling (guide), get off
''')
rep('''        self.prev_z = pos[2]
        return Command(vel=v, yaw_rate=yaw_rate)''', '''        self.prev_z = pos[2]
        self.prev_vzc = float(v[2])
        return Command(vel=v, yaw_rate=yaw_rate)''')
open(sys.argv[2], 'wb').write(s.encode())
