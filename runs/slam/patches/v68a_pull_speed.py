"""v68: a carrot pulled in because the straight line to the far one would cut rock (a bend, or a wall within ~1.3 m:
passable space needs 0.75 m clearance) set the speed too, through KP * distance: 3.0 -> 1.6 -> 0.8 m/s with no rock
ahead. In v67 e0 flights 13 s per flight went that way. Now the pulled carrot gives the direction only; the speed is
as for the full carrot, up to PULL_MAX times (bends, rock ahead and walls have their own limits).
usage: python v68a_pull_speed.py in.py out.py [PULL_MAX]"""
import sys
s = open(sys.argv[1]).read()
pm = sys.argv[3] if len(sys.argv) > 3 else "4.0"
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('CARROT_M = 4.0 ', f'PULL_MAX = {pm}            # a carrot pulled in only for the line of sight keeps up to this much of the speed\nCARROT_M = 4.0 ')
rep('''        for left in (full, full / 2, full / 4):
            c, rest = walk(left)
            if self.win is None or self._chord_free(pos, c):
                break
''', '''        for left in (full, full / 2, full / 4):
            c, rest = walk(left)
            if self.win is None or self._chord_free(pos, c):
                break
        self.pull = min(PULL_MAX, full / left) if rest == 0 else 1.0   # (at the path's end: stop there)
''')
rep('''            v = np.clip(KP * (carrot - pos), -self.vmax, self.vmax)
''', '''            v = KP * (carrot - pos)
            if self.phase in ("explore", "back") and carrot is not None and self.pull > 1.0:
                v = v * self.pull
            v = np.clip(v, -self.vmax, self.vmax)
''')
rep('''        self.corner = None
''', '''        self.corner = None
        self.pull = 1.0
''')
rep('''        """The point CARROT_M along the path from where we are on it (projection onto the nearest segment)."""
''', '''        """The point CARROT_M along the path from where we are on it (projection onto the nearest segment)."""
        self.pull = 1.0
''')
open(sys.argv[2], 'w').write(s)
