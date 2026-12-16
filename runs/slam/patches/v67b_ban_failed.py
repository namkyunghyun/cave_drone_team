"""v67b: a frontier forgotten after MEM_FAILS unreached replans is banned, so the window does not add it again with a
clean slate (v66 e0 s13077: the same pockets came back each pass). usage: python v67b_ban_failed.py in out"""
import sys
s = open(sys.argv[1]).read()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''                    if e["fails"] >= MEM_FAILS:
                        del self.mem[k]
''', '''                    if e["fails"] >= MEM_FAILS:
                        del self.mem[k]
                        self.banned.add(k)
''')
open(sys.argv[2], 'w').write(s)
