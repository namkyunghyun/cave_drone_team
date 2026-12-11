"""Patch: climb no faster than the mapped rock above allows (v37). usage: in.py out.py

Every hit over 1.3 m/s in v30-v36 was the same: a climb at VZ_MAX (1.2 m/s) into the roof, the ceiling's suction
(within 0.8 m, up to 35% g) adding to it -- 1.45, 1.51, 1.56, 1.60, 1.68 and in v36 f6 2.01 m/s, a broken frame.
In each the roof was mapped 2-2.5 m above 2 s before; the ceiling rule acts only at 1.25 m, too late at 1.2 m/s.
Now rock mapped within CLIMB_H m above (column +-0.5 m) caps the climb at CLIMB_K * (gap - CLIMB_GAP0), at least
VZ_BLIND: 1.2 m/s from 2.6 m, 0.6 at 2.0, 0.3 at 1.5. Only the speed: nothing stops a climb that v24 lost time on.
"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''CEIL_DOWN = 0.4 ''', '''CLIMB_H, CLIMB_K, CLIMB_GAP0 = 3.0, 1.2, 1.6   # v37: rock mapped within CLIMB_H m above caps the climb at
                          # CLIMB_K * (gap - CLIMB_GAP0) m/s, never under VZ_BLIND (every hard hit was a VZ_MAX climb)
CEIL_DOWN = 0.4 ''')
rep('''        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]''',
'''        if v[2] > VZ_BLIND and self.phase != "home":
            gap = self._roof_gap(pos)
            if gap < CLIMB_H:
                v[2] = min(v[2], max(VZ_BLIND, CLIMB_K * (gap - CLIMB_GAP0)))   # v37: slow before the roof
        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]''')
rep('''    def _limit(self, obs, v):''', '''    def _roof_gap(self, pos):
        """Height of the lowest rock mapped above us within CLIMB_H (column +-0.5 m), else inf (v37)."""
        for h in np.arange(0.5, CLIMB_H + 0.01, 0.25):
            for dx, dy in ((0, 0), (0.5, 0), (-0.5, 0), (0, 0.5), (0, -0.5)):
                if self.map.value(pos + [dx, dy, h]) >= OCC_T:
                    return float(h)
        return np.inf

    def _limit(self, obs, v):''')
s = s.replace('(v35) with no rock mapped straight above, no lower than OPEN_ALT over the floor (course rule).',
              '(v35) with no rock mapped straight above, no lower than OPEN_ALT over the floor (course rule);\n'
              '(v37) a climb slows down for rock mapped above (every hard hit was a full-speed climb into the roof).')
open(sys.argv[2], 'wb').write(s.encode())
