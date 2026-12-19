"""r1a (rebuild branch): climb and descend at the airframe's 1.5 m/s where the map shows room, else 1.2 (on top of w89).

Loss analysis (65 error-0 runs, w86/w89): 8.7 s per run outbound and 3.5 s home are lost to vertical flight below
the 1.5 m/s limit. Up: only when the map has seen free space 0.5-3 m straight above (not the LiDAR's blind cone:
there the 0.3 m/s blind climb and the closing-rock rules below still apply). Down: only with the floor more than
3 m below by the range finder. All later vertical rules (ceiling, suction, pin, floor, open-above, closing rock)
still override this cap.
    python runs/slam/patches/r1a_fast_vertical.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("""VZ_MAX = 1.2              # m/s up or down
""", """VZ_MAX = 1.2              # m/s up or down
VZ_FAST, FAST_CLEAR_M = 1.5, 3.0   # ... up to the airframe's 1.5 with this much mapped free above / floor below
""")
rep("""        v[2] = np.clip(v[2], -VZ_MAX, VZ_MAX)
""", """        rd0 = obs.range_down if obs.range_down is not None and np.isfinite(obs.range_down) else np.inf
        up_free = self.phase != "home" and all(self.map.value(pos + [0, 0, h]) <= FREE_T
                                               for h in np.arange(0.5, FAST_CLEAR_M + 0.01, 0.5))
        v[2] = np.clip(v[2], -(VZ_FAST if rd0 > FAST_CLEAR_M and self.phase != "home" else VZ_MAX),
                       VZ_FAST if up_free else VZ_MAX)
""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
