"""Patch: on the way home the map is frozen and the live scan is matched to it every replan; the horizontal
offset found corrects the odometry (v45). usage: in.py out.py"""
import sys
s = open(sys.argv[1], 'rb').read().decode()
def rep(a, b):
    global s
    assert s.count(a) == 1, a
    s = s.replace(a, b)
rep('''        self.zc = 0.0                       # height fix added to the odometry z (see ZFIX_*)
''', '''        self.zc = 0.0                       # height fix added to the odometry z (see ZFIX_*)
        self.dxy = np.zeros(2)              # horizontal fix added to the odometry on the way home (see MATCH_*)
''')
rep('''        self.P = obs.pos + np.array([0.0, 0.0, self.zc])
''', '''        self.P = obs.pos + np.array([self.dxy[0], self.dxy[1], self.zc])
''')
rep('''    def _map_update(self, obs):
        if obs.lidar_ranges is None or len(obs.lidar_ranges) == 0:
            return
''', '''    def _scan(self, obs):
        """This sweep's returns in the map frame (dust near the floor left out), or None."""
        if obs.lidar_ranges is None or len(obs.lidar_ranges) == 0:
            return None
        R = body_rotation(obs.roll, obs.pitch, obs.yaw)
        origin = self.P + R @ np.asarray(obs.lidar_mount if obs.lidar_mount is not None else self.mount, float)
        r = np.asarray(obs.lidar_ranges, float)
        ok = np.isfinite(r) & (r < MATCH_RANGE_M)
        if obs.range_down is not None and np.isfinite(obs.range_down) and obs.range_down < 1.0:
            ok &= r > DUST_M
        return origin + (np.asarray(obs.lidar_dirs) @ R.T)[ok] * r[ok, None]

    def _match(self, obs, win):
        """Shift (x, y) that lays this sweep best onto the frozen map's rock: least mean distance (the window's
        clearance field, capped) over a grid of shifts; ties go to the smaller shift. The odometry drifts metres
        by the way home; flying a map we drew metres off pinned us against walls the map put across the way."""
        pts = self._scan(obs)
        if pts is None or len(pts) < MATCH_MIN_PTS:
            return
        sh = np.arange(-MATCH_SPAN_M, MATCH_SPAN_M + 1e-6, MATCH_STEP_M)
        best, best_c, c0 = None, np.inf, None
        for dx in sh:
            for dy in sh:
                i = VoxelMap.cell(pts + [dx, dy, 0.0]) - win.cmin
                inb = np.all((i >= 0) & (i < win.size), axis=1)
                if inb.mean() < 0.8:
                    continue
                c = float(np.minimum(win.clear[tuple(i[inb].T)], MATCH_CAP_V).mean()) + MATCH_REG * np.hypot(dx, dy)
                if abs(dx) < 1e-9 and abs(dy) < 1e-9:
                    c0 = c
                if c < best_c:
                    best, best_c = np.array([dx, dy]), c
        if best is None or c0 is None or c0 - best_c < MATCH_GAIN_V:
            return
        step = MATCH_K * best
        n = np.linalg.norm(step)
        if n > MATCH_MAX_M:
            step *= MATCH_MAX_M / n
        self.dxy = self.dxy + step

    def _map_update(self, obs):
        if obs.lidar_ranges is None or len(obs.lidar_ranges) == 0:
            return
        if self.phase in ("back", "home"):
            return                           # frozen on the way home: the scan is matched to it instead
''')
rep('''        self.win = win
''', '''        self.win = win
        if self.phase == "back":
            self._match(obs, win)
''')
rep('''GPS_HOLD = 1.0
''', '''GPS_HOLD = 1.0
MATCH_RANGE_M = 15.0      # scan matching on the way home: returns used (nearer than this) ...
MATCH_MIN_PTS = 200       # ... at least this many
MATCH_SPAN_M, MATCH_STEP_M = 1.5, 0.25   # shifts tried each replan
MATCH_CAP_V = 4.0         # clearance (voxels) counted at most per return
MATCH_REG = 0.02          # voxels per m of shift: ties go to the smaller one
MATCH_GAIN_V = 0.05       # apply only if this much better than no shift (voxels)
MATCH_K, MATCH_MAX_M = 0.5, 0.5   # apply this share of the shift found, at most this many m per replan
''')
open(sys.argv[2], 'wb').write(s.encode())
