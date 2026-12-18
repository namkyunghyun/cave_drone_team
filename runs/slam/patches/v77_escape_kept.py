"""v77: a ceiling escape (sucked up, or stuck to the ceiling) is not overridden by the open-above rule (on top of v74).

Both escapes ask VZ_MAX down; a few lines later "open above: stay up" (no rock mapped within OPEN_H above, under
OPEN_ALT over the floor) raised it to 0 or +OPEN_VZ again, and right under the ceiling the map often shows no rock
above (the LiDAR's blind cone). Safety fix, separate from the lap-time experiments.
    python runs/slam/patches/v77_escape_kept.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("""        if self.phase != "home" and vz_now > SUCK_VZ and vz_now > v[2] + 0.4:
            v[2] = -VZ_MAX                   # rising faster than asked: the ceiling is sucking us up, get out
        elif self.phase != "home" and obs.t < self.unpin_t and rd > FLOOR_UP_M + 0.4:
            v[2] = -VZ_MAX                   # asked down and not going down: stuck to the ceiling (guide), get off
""", """        escape = False
        if self.phase != "home" and vz_now > SUCK_VZ and vz_now > v[2] + 0.4:
            v[2], escape = -VZ_MAX, True     # rising faster than asked: the ceiling is sucking us up, get out
        elif self.phase != "home" and obs.t < self.unpin_t and rd > FLOOR_UP_M + 0.4:
            v[2], escape = -VZ_MAX, True     # asked down and not going down: stuck to the ceiling (guide), get off
""")
rep("""        if self.phase in ("explore", "back") and rd < open_alt and v[2] < 0.3 and not rock_above \\""",
    """        if self.phase in ("explore", "back") and rd < open_alt and v[2] < 0.3 and not rock_above and not escape \\""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
