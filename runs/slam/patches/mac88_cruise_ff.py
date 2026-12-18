"""mac88: cruise at the airframe speed when the carrot is the full lookahead ahead (on top of mac86).

Why: the velocity command is KP * (carrot - position). With the carrot CARROT_M (4 m) along the path, a slightly bent
path puts it ~3.7 m away in a straight line: KP * 3.7 = 2.96 m/s, and less on bends. mac86 e0 logs: 2.9 s a flight
cruising below 3 m/s only because of this gain (no safety limit active: rock > 1.2 m, nothing ahead within 2.5 m).
Now, when the carrot is the full lookahead along the path (not pulled in for the line of sight, not at the path's
end) and we already ask more than FF_MIN across, the horizontal command is scaled up to VMAX, by at most FF_MAX.
Every limit after it (corner braking, rock ahead, 2 m/s within 1 m, yellow closing speed, red push, climb rules)
still applies. Vertical untouched.
    python runs/slam/patches/mac88_cruise_ff.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("PULL_MAX = 2.0 ",
    "FF_MIN, FF_MAX = 2.0, 1.25   # carrot the full lookahead ahead and asking more than FF_MIN m/s across: up to\n"
    "                          # VMAX, at most FF_MAX times (the gain alone gives ~2.9 on a slightly bent path)\n"
    "PULL_MAX = 2.0 ")
rep("""        self.pull = min(PULL_MAX, full / left) if rest == 0 else 1.0   # (at the path's end: stop there)""",
    """        self.pull = min(PULL_MAX, full / left) if rest == 0 else 1.0   # (at the path's end: stop there)
        self.cruise = rest == 0 and left == full""")
rep("""                v[:2] = v[:2] * self.pull   # horizontal only: a 4x climb flew us into the ceiling""",
    """                v[:2] = v[:2] * self.pull   # horizontal only: a 4x climb flew us into the ceiling
            sxy0 = float(np.hypot(v[0], v[1]))
            if self.phase in ("explore", "back") and getattr(self, "cruise", False) and self.pull <= 1.0 \\
                    and FF_MIN < sxy0 < VMAX:
                v[:2] = v[:2] * min(FF_MAX, VMAX / sxy0)""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
