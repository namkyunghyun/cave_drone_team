"""v60 = v59 + a frontier behind us costs the time to turn round. At 3 m/s, stopping and getting back to speed the
other way (3 m/s^2) loses about 2 s, 6 m of flight; the score counted the distance only, and goals flipped back and
forth at four junctions (v53: 0-1 flips in the 305-307 s runs, 2-7 in many others).
usage: python v60_turn_cost.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''MEM_FAILS = 3 ''', '''TURN_W = 1.0              # m of score per m/s of our speed away from a frontier: x 2 x VMAX for a full turn round
MEM_FAILS = 3 ''')
rep('''        self.prev_xy, self.vxy = None, 9.9 ''', '''        self.vel = np.zeros(2)               # measured ground velocity, smoothed
        self.prev_xy, self.vxy = None, 9.9 ''')
rep('''        self.prev_xy = pos[:2].copy()
''', '''            self.vel = 0.7 * self.vel + 0.3 * (pos[:2] - self.prev_xy) / dt
        self.prev_xy = pos[:2].copy()
''')
rep('''                if np.linalg.norm(p - self.target) > self._search_r() + DWELL_R:''', '''                to = (p - pos)[:2]                   # turning round: brake and speed up again
                s += TURN_W * (float(np.linalg.norm(self.vel)) - float(self.vel @ to) / max(float(np.linalg.norm(to)), 0.1))
                if np.linalg.norm(p - self.target) > self._search_r() + DWELL_R:''')
open(sys.argv[2], 'w').write(s)
