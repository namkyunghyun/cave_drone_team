"""r10 (rebuild branch): fewer climbs to dead ends, faster slanted climbs (on top of r9).

Splits of 34 error-0 flights: first room median 27 s / best 21, fork to shaft 32 / 25, shaft 21 / 18.
far    height counts DZ_W times in the distance to the survivor only when it is near across (full within DZ_NEAR_M, once
       beyond DZ_FAR_M, linear between): 270 m away a 5 m higher crevice scored like 5 m of way, and the drone went up to
       the ceiling and back down.
far200 the same between 150 and 200 m: with 90-180 the first room gained 5.6 s, but the fork (140 m across) lost 5 s.
floor  far + high frontiers far from the survivor cost more (they are mostly ceiling).
slant  the 0.3 m/s blind climb looked only straight above. When we move across at SLANT_V or more, what counts is the
       space we are about to fly through: mapped free there = climb at the normal speed. All rules after it
       (ceiling, suction, closing rock, pin) still apply.
    python runs/slam/patches/r10_height_and_climb.py in.py out.py far|far200|floor|slant [...]
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()
opts = sys.argv[3:]


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


if "far" in opts or "floor" in opts or "far200" in opts:
    rep("DZ_W = 5.0 ", ("""DZ_NEAR_M, DZ_FAR_M = 90.0, 180.0   # m across: DZ_W counts in full nearer than the first, not at all past the second
DZ_W = 5.0 """).replace("90.0, 180.0", "150.0, 200.0" if "far200" in opts else "90.0, 180.0"))
    rep("        return float(np.hypot(dxy, DZ_W * dz))\n", """        return float(np.hypot(dxy, (1.0 + (DZ_W - 1.0) * self._nearness(dxy)) * dz))

    def _nearness(self, dxy):
        \"\"\"1 near the survivor (across), 0 far from it.\"\"\"
        return float(np.clip((DZ_FAR_M - dxy) / (DZ_FAR_M - DZ_NEAR_M), 0.0, 1.0))
""")
if "floor" in opts:
    rep("FLOOR_W = 2.0 ", """FLOOR_W_FAR = 5.0         # ... and this much far from the survivor
FLOOR_W = 2.0 """)
    rep("FLOOR_W * max(0.0, e[\"h\"] - FLOOR_OK_M)", """(FLOOR_W_FAR + (FLOOR_W - FLOOR_W_FAR) * self._nearness(
                    float(np.hypot(*(p - aim)[:2])))) * max(0.0, e["h"] - FLOOR_OK_M)""")
if "slant" in opts:
    rep("VZ_BLIND = 0.3 ", """SLANT_V = 1.5             # m/s across from which the way ahead and up is checked instead of straight above
VZ_BLIND = 0.3 """)
    rep("            if any(a > FREE_T for a in above):\n", """            if any(a > FREE_T for a in above) and not (self.vxy >= SLANT_V and np.hypot(v[0], v[1]) >= SLANT_V and all(
                    self.map.value(pos + v * s + [0, 0, h]) <= FREE_T for s in (0.3, 0.6, 0.9) for h in (0.0, 0.5))):
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
