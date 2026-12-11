"""Patch: track estimates of frontiers beyond the window on the window's cost scale (v33). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                    c = gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]])''',
    '''                    c = EST_K * (gdist[e["crumb"]] + np.linalg.norm(p - self.crumbs[e["crumb"]]))''')
rep('''MEM_FAILS = ''', '''EST_K = 1.5               # v33: track estimates (straight metres) x this = the window's cost of the same way: its
                          # 6-neighbour steps run 1.3-1.5x a straight line and the middle-keeping weight 1.2-1.5x
                          # more. Unscaled, a frontier crossing the window edge got ~1.6x cheaper and won: goals
                          # swapped every replan across a chamber (seed 2) and up and down a shaft (85600, error 20)
MEM_FAILS = ''')
open(sys.argv[2], 'wb').write(s.encode())
