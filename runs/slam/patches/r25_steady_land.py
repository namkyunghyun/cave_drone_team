"""r25 (rebuild branch): land only when really at rest on the floor (on top of r22; takes the r7/r21 slide rule out).

The land command cannot be taken back. Given while the drone slides or bounces, it floats for 3-10 s and drifts: r23
failed twice that way (slide rule), and the old rule came to 2.2-2.9 m from the base three times in 783 full flights.
Of 1362 test landings with the old rule 6.1 % floated, 1.1 % longer than 3 s; of those whose measured speed at the
command was below 0.25 m/s across and 0.05 m/s vertically 2.3 % and 0.4 %. The tilt told nothing.
    python runs/slam/patches/r25_steady_land.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


line = [l for l in src.split("\n") if l.startswith("SLIDE_N, ")][0]
rep(line, "STEADY_V, STEADY_VZ = 0.25, 0.05   # m/s: ... and only if the measured speed across and vertically is below this")
rep("            self.rest = self.rest + 1 if self.pressed else 0\n", "            steady = np.hypot(obs.vel[0], obs.vel[1]) < STEADY_V and abs(obs.vel[2]) < STEADY_VZ\n")
rep("        self.rest = 0                       # ticks on the floor in a row, sliding or not\n", "")
rep("if self.contact >= CONTACT_N or (self.rest >= SLIDE_N and self.vxy < SLIDE_V and dxy < SLIDE_R) or ", "if (self.contact >= CONTACT_N and steady) or ")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
