"""v64 = v62 + a way out of a dead end: when we have not come STALL_M nearer the survivor (across) for STALL_S, every
frontier near where we have flown since costs STALL_W more per second. The dwell cost counts 10 m balls one by one:
in the 75 m east corridor (x 105-180, y 0) it never added up, and v62 e0 s93585 looked at leftovers there for 300 s.
In 57 error-0 flights of v59/v62 the clock ran past 30 s in three; that one, 92326 and 85698 (50 and 33 s).
usage: python v64_stall.py in.py out.py"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('MEM_FAILS = 3 ', '''STALL_M, STALL_S = 5.0, 30.0   # not this much nearer the survivor for this many s: a dead end; from then on the
STALL_W = 1.0             # frontiers within DWELL_R of our track since cost this much more per s, all alike
MEM_FAILS = 3 ''')
rep('''        self.dwell = {} ''', '''        self.near_d, self.near_at = np.inf, 0.0   # nearest to the survivor so far (across), and when
        self.stall_trail, self.stall_s = [], 0.0   # places since then, and for how long
        self.dwell = {} ''')
rep('''            self.dwell[dk] = self.dwell.get(dk, 0.0) + dt
''', '''            self.dwell[dk] = self.dwell.get(dk, 0.0) + dt
            d = float(np.hypot(*(self.target - pos)[:2]))
            if d < self.near_d - STALL_M:
                self.near_d, self.near_at, self.stall_trail = d, obs.t, []
            self.stall_s = obs.t - self.near_at
            if not self.stall_trail or np.linalg.norm(pos - self.stall_trail[-1]) > DWELL_CELL:
                self.stall_trail.append(pos.copy())
''')
rep('''                    s += DWELL_W * max(0.0, near_t - DWELL_S)
''', '''                    s += DWELL_W * max(0.0, near_t - DWELL_S)
                    if self.stall_s > STALL_S and \\
                            np.linalg.norm(np.array(self.stall_trail) - p, axis=1).min() < DWELL_R:
                        s += STALL_W * (self.stall_s - STALL_S)
''')
open(sys.argv[2], 'w').write(s)
