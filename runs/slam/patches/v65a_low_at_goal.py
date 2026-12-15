"""v65a: beside the survivor (or a search place) hold 2.2 m over the floor under an open top, not 3.5 m. With the
ceiling not mapped yet, 3.5 m kept us hovering over the survivor out of rescue range for good (v60s e0 s4, 350 s).
A bug of v53 on. usage: python v65a_low_at_goal.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
j = s.index('\n', s.index('OPEN_VZ = ')) + 1
s = s[:j] + 'OPEN_ALT_GOAL = 2.2       # ... this high beside the survivor: from OPEN_ALT the rescue (3 m) is out of reach\n' + s[j:]
rep('''        if self.phase in ("explore", "back") and rd < OPEN_ALT and v[2]''', '''        at_goal = self.phase == "explore" and self.goal_kind in ("target", "search") and self.goal is not None \\
            and np.hypot(*(np.asarray(self.goal) - pos)[:2]) < 4.0
        open_alt = OPEN_ALT_GOAL if at_goal else OPEN_ALT
        if self.phase in ("explore", "back") and rd < open_alt and v[2]''')
rep('OPEN_VZ if rd < OPEN_ALT - 0.4', 'OPEN_VZ if rd < open_alt - 0.4')
open(sys.argv[2], 'w').write(s)
