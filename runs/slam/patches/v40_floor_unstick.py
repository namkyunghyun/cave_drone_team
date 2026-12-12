"""Patch: stuck on the way home with the floor right below, the climb looks only 0.75 m up for rock, as the ceiling
push already does (v40). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''            if not any(self.map.value(pos + [0, 0, h]) >= OCC_T for h in (0.5, 0.75, 1.0, 1.25, 1.5, 1.75)):''',
    '''            # stuck on the way home: as for the ceiling push, only 0.75 m (the map there can hold the walls twice,
            # seen before and after the height fix: a floor 1 m "above" pinned us to a ledge for 40-50 s)
            up = look if self.phase == "back" and self.back_skip >= BACK_LOOK_SKIP else (0.5, 0.75, 1.0, 1.25, 1.5, 1.75)
            if not any(self.map.value(pos + [0, 0, h]) >= OCC_T for h in up):''')
open(sys.argv[2], 'wb').write(s.encode())
