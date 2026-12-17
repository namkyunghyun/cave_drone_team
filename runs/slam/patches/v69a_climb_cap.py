"""v69a: climb at most CLIMB_NEAR_V while the map has rock 1-2 m above us or just beside that (on top of v67).

All the hard hits (1.6-2.14 m/s, two of them frame-breaking in v68a/v68c, 1.85 m/s in v67 seed 0) were full-speed
1.2 m/s climbs in the two shafts (100, -90) and (133, -151) into rock about 1 m above and 0.5 m to the side: the
old ceiling rule looks only straight up within 1.25 m, and the ceiling suction (0.8 m) then pulls us in.
    python runs/slam/patches/v69a_climb_cap.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("VZ_BLIND = 0.3 ",
    "CLIMB_NEAR_V = 0.5        # m/s up at most with rock mapped 1-2 m above (straight or 0.5 m aside)\n"
    "VZ_BLIND = 0.3 ")
rep('        if v[2] > VZ_BLIND and self.phase != "home":\n',
    '        if v[2] > CLIMB_NEAR_V and self.phase != "home" and any(\n'
    '                self.map.value(pos + [dx, dy, h]) >= OCC_T\n'
    '                for h in (1.0, 1.5, 2.0) for dx in (-0.5, 0.0, 0.5) for dy in (-0.5, 0.0, 0.5)):\n'
    '            v[2] = CLIMB_NEAR_V              # full-speed climbs into rock just above-aside broke the frame\n'
    '        if v[2] > VZ_BLIND and self.phase != "home":\n')
open(sys.argv[2], "w", encoding="utf-8").write(src)
