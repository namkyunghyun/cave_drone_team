"""r24 (rebuild branch): a touchdown that slides is flown again, not pressed on (on top of r22).

r23 seeds 148 (error 0) and 147 (error 20) ended 3.3 and 4.9 m from the base. Both touched the floor drifting faster
than LAND_V, so no land command; pressing at HOLD_VZ tilted the drone, it skidded, and once past TOUCH_R the climb
command of 0.3-0.5 m/s did not lift it off again. The landing code is the same in every version; near misses of
2-3 m exist in r0, r9 and r13.
Pressed for GO_N ticks without landing, or on the floor with the attempt given up: climb at GO_V, no sideways command
until clear of the floor, up to GO_ALT, then the normal approach again.
    python runs/slam/patches/r24_go_around.py in.py out.py [GO_N]
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
GO_N = int(sys.argv[3]) if len(sys.argv) > 3 else 5


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


rep("TOUCH_VZ, TOUCH_R = ", f"""GO_N, GO_V, GO_ALT, GO_S = {GO_N}, 1.2, 1.0, 3.0   # floor ticks without landing: climb (m/s) to this height (m), at most this long (s)
TOUCH_VZ, TOUCH_R = """)
rep("        self.rest = 0                       # ticks", """        self.go_t = None                    # going around since
        self.rest = 0                       # ticks""")
rep("            want = LAND_ALT if dxy < LAND_NEAR_M else HOME_ALT\n", """            if self.go_t is None and (self.rest >= GO_N or (alt is None and not self.touch)):
                self.go_t = obs.t
            if self.go_t is not None and ((alt is not None and alt > GO_ALT) or obs.t - self.go_t > GO_S):
                self.go_t = None
            if self.go_t is not None:
                self.touch, self.pressed, self.contact, self.rest = False, False, 0, 0
            want = LAND_ALT if dxy < LAND_NEAR_M else HOME_ALT
""")
rep("        off = np.abs(np.asarray(self.goal) - pos) if self.goal is not None else np.full(3, np.inf)\n", """        if self.phase == "home" and self.go_t is not None:
            v[2] = GO_V
            if rd > 1e3 or rd < 0.4:             # still on or at the floor: a sideways command only tilts us into a skid
                v[:2] = 0.0
        off = np.abs(np.asarray(self.goal) - pos) if self.goal is not None else np.full(3, np.inf)
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
