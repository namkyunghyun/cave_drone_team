"""mac96 = mac95 + a way out of hovering beside the survivor's place (seed 87294, error 0: 420 s in place, no rescue).

usage: python runs/slam/patches/mac96_hover_timeout.py <in.py> <out.py>     (works on mac86 and mac95)

Our position had drifted: the survivor was about 4 m from where we hovered, off to the side of the given place we kept
the nose on, so the detector never saw it. We hovered 3.3-3.6 m from the given place and the 10 s clock (LOOK_S), which
only starts within 3 m, never ran. Now a second clock runs from 4 m across, and after HOLD_S the search starts.
(Tried: going down to 1 m over the floor instead. 10 s there saw nothing either.)
In the 151 other mac86/mfin/mac89/mac95 logs on the Mac the longest such wait is 17.3 s, so none of them changes.
runs/slam/hold_time.py lists the waits."""
import sys
s = open(sys.argv[1], encoding="utf-8").read()


def sub(a, b):
    global s
    assert s.count(a) == 1, (s.count(a), a)
    s = s.replace(a, b)


sub("SEARCH_MIN_M = 5.0 ", """HOLD_S = 20.0             # s beside the target's place (4 m across) with no detection: the same (drift kept us 3.4 m off)
SEARCH_MIN_M = 5.0 """)
sub("        self.target_done, self.look_t = False, None", "        self.hold_t = None                  # since when beside the target's place\n        self.target_done, self.look_t = False, None")
sub("        open_alt = OPEN_ALT_GOAL if at_goal else OPEN_ALT\n", """        open_alt = OPEN_ALT_GOAL if at_goal else OPEN_ALT
        self.hold_t = None if not at_goal else obs.t if self.hold_t is None else self.hold_t
        if at_goal and self.survivor is None and obs.t - self.hold_t > HOLD_S:
            self.target_done = True
            self.next_plan = 0.0
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(s)
