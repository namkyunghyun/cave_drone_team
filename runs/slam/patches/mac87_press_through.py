"""mac87: touching down, held up just over the ground: press through (on top of mac84).

Why: mac84 e0 (46 flights) spends 10.3 s from the base to the landing (best ~5.5 s); 3.4 s of it (max 13.3) we hang
0.15-0.35 m over the ground asking -0.6 m/s and not coming down (ground effect 0.15 g within 0.6 m + wall turbulence).
Now, touching down, under FLOAT_M over the ground and not sinking (> -0.15 m/s) for FLOAT_S: ask -HOLD_VZ (1.0), the
press used once on the ground. The v71b brake (falling faster than asked + 0.3: ask up) stays in force.
    python runs/slam/patches/mac87_press_through.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("DIVE_DV, DIVE_UP = 0.3, 0.3 ",
    "FLOAT_M, FLOAT_S = 0.35, 0.5    # touching down: this close over the ground and not sinking this long: press harder\n"
    "DIVE_DV, DIVE_UP = 0.3, 0.3 ")
rep("""        self.prev_vzc, self.pin_s, self.unpin_t = 0.0, 0.0, -1.0""",
    """        self.float_s = 0.0                  # s hanging just over the ground while touching down
        self.prev_vzc, self.pin_s, self.unpin_t = 0.0, 0.0, -1.0""")
rep("""            v[2] = -HOLD_VZ if self.pressed else (DIVE_UP if vz_now < -TOUCH_VZ - DIVE_DV else -TOUCH_VZ)""",
    """            self.float_s = self.float_s + dt if (not self.pressed and rd < FLOAT_M and vz_now > -0.15) else 0.0
            down = HOLD_VZ if self.pressed or self.float_s >= FLOAT_S else TOUCH_VZ
            v[2] = -HOLD_VZ if self.pressed else (DIVE_UP if vz_now < -TOUCH_VZ - DIVE_DV else -down)""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
