"""Patch: blind climb leans toward open space (v32). usage: python v32_lean_climb.py <in.py> <out.py>"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''VZ_BLIND = 0.3 ''', '''LEAN_V, LEAN_CLEAR_M = 0.6, 2.0   # v32: a climb held to VZ_BLIND (nothing above mapped free) drifts LEAN_V m/s toward
                          # the side most open for LEAN_CLEAR_M: the LiDAR sees +-45 deg, so from 1 m aside it maps
                          # 1 m up -- the climb ahead comes into view and goes at VZ_MAX instead of VZ_BLIND
VZ_BLIND = 0.3 ''')
rep('''        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]
            if any(a > FREE_T for a in above):
                v[2] = VZ_BLIND
''', '''        if v[2] > VZ_BLIND and self.phase != "home":
            above = [self.map.value(pos + [0, 0, h]) for h in (0.75, 1.25)]
            if any(a > FREE_T for a in above):
                if v[2] >= 2 * VZ_BLIND and np.hypot(v[0], v[1]) < LEAN_V:
                    v[:2] += LEAN_V * self._lean_dir(pos)
                v[2] = VZ_BLIND
            else:
                self.lean = None
''')
rep('''    def _aim_dist(self, p, aim):''', '''    def _lean_dir(self, pos):
        """Unit xy direction with free map out to LEAN_CLEAR_M at our height and 0.5 m up (the last one while it
        stays so), else zero."""
        def clear(d):
            for r in np.arange(0.5, LEAN_CLEAR_M + 0.01, 0.5):
                for h in (0.0, 0.5):
                    if self.map.value(pos + [d[0] * r, d[1] * r, h]) > FREE_T:
                        return False
            return True
        last = getattr(self, "lean", None)
        if last is not None and clear(last):
            return last
        for a in np.arange(8) * np.pi / 4:
            d = np.array([np.cos(a), np.sin(a)])
            if clear(d):
                self.lean = d
                return d
        self.lean = None
        return np.zeros(2)

    def _aim_dist(self, p, aim):''')
s = s.replace('(v31) height to the survivor weighs extra only where it is steeper than a passage climbs.',
              '(v31) height to the survivor weighs extra only where it is steeper than a passage climbs;\n(v32) a climb that cannot see above leans toward open space so the LiDAR maps the way up.')
open(sys.argv[2], 'wb').write(s.encode())
