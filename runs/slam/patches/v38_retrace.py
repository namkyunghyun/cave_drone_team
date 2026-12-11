"""Patch: a return stuck on the map's way flies back along our own track (v38). usage: in.py out.py

v37 error-20 seed 94104 hung 520 s at (25.8, -3.7, 4) in the first chamber on the way home: the window's map path
to the next crumb ran low under a ledge the hitbox would not pass (rock 0.7 m ahead), and on every replan the map
found the same way again. Getting stuck only raised back_skip, which counts only when the window reaches no crumb
at all -- so nothing changed (v23 seed 2 hung at the same ledge). Now, stuck BACK_RETRACE times in a row, we fly the
breadcrumbs themselves, where we did fly on the way in, until RETRACE_M m of track is behind us.
"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''HOME_TAIL = 5 ''', '''BACK_RETRACE, RETRACE_M = 4, 12.0   # v38: back_skip this high (stuck twice running): fly our own breadcrumbs, not
                          # the map's way, for RETRACE_M m of track (the map's way had us under a ledge for 520 s)
HOME_TAIL = 5 ''')
rep('''        self.home_gd = None                 # breadcrumb-graph distance of every crumb to the first one
''', '''        self.home_gd = None                 # breadcrumb-graph distance of every crumb to the first one
        self.retrace_to = None              # v38: fly the crumbs until the track left is below this
''')
rep('''        gd, par = self._graph(0)
        self.home_gd = gd
        best, best_s, bc = None, np.inf, None''', '''        gd, par = self._graph(0)
        self.home_gd = gd
        def chain_from(c):
            out = []
            while c >= 0:
                out.append(c)
                c = par[c]
            return out
        if self.back_skip >= BACK_RETRACE and self.retrace_to is None:
            self.retrace_to = gd[here] - RETRACE_M
        if self.retrace_to is not None:
            if gd[here] > self.retrace_to:      # v38: retrace our own track (crumbs we flew through)
                self.goal_kind = "crumbs"
                ch = chain_from(here)               # still stuck on the crumbs: one more skipped each time
                k = min(1 + max(0, self.back_skip - BACK_RETRACE) // 2, len(ch) - 1)
                self.path = np.vstack([pos] + [self.crumbs[c] for c in ch[k:k + HOME_TAIL + 1]])
                return
            self.retrace_to = None
        best, best_s, bc = None, np.inf, None''')
rep('''            if sc < best_s:
                best, best_s, bc = j, sc, c
        def chain_from(c):
            out = []
            while c >= 0:
                out.append(c)
                c = par[c]
            return out
''', '''            if sc < best_s:
                best, best_s, bc = j, sc, c
''')
s = s.replace('(v35) with no rock mapped straight above, no lower than OPEN_ALT over the floor (course rule).',
              '(v35) with no rock mapped straight above, no lower than OPEN_ALT over the floor (course rule);\n'
              '(v38) a return stuck on the map\'s way twice running flies our own breadcrumbs for a while.')
open(sys.argv[2], 'wb').write(s.encode())
