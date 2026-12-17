"""viz: more for the viewers in debug() (read only; the flight does not change). On top of any snapshot.

viewer_team1/ reads two extra keys; the standard viewer ignores them:
  hud   every tick: our position, phase, the command, LiDAR distances, survivor and base
  plan  after each replan: the window's rock voxels (global cell indices) and the remembered frontiers
    python runs/slam/patches/viz_debug.py in.py out.py
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("        self.prev_z = pos[2]\n        self.prev_vzc = float(v[2])\n        return Command(vel=v, yaw_rate=yaw_rate)\n",
    "        self.hud = (v.copy(), fwd, near, rd, carrot, obs.t)   # for debug() only\n"
    "        self.prev_z = pos[2]\n        self.prev_vzc = float(v[2])\n        return Command(vel=v, yaw_rate=yaw_rate)\n")

rep('''        if len(self.dbg_pts):
            out["points"] = np.asarray(self.dbg_pts).tolist()
        return out
''', '''        if len(self.dbg_pts):
            out["points"] = np.asarray(self.dbg_pts).tolist()
        hud = getattr(self, "hud", None)
        if hud is not None:
            v, fwd, near, rd, carrot, t = hud
            r = lambda a: None if a is None else np.round(np.asarray(a, float), 2).tolist()
            f = lambda x: None if not np.isfinite(x) else round(float(x), 2)
            out["hud"] = {"t": round(float(t), 1), "phase": self.phase, "kind": self.goal_kind,
                          "pos": r(self.P), "v": r(v), "fwd": f(fwd), "near": f(near), "rd": f(rd),
                          "carrot": r(carrot), "target": r(self.target), "terr": self.terr,
                          "survivor": r(self.survivor), "base": r(self.base), "mem": len(self.mem)}
        if self.win is not None and self.plan_t != getattr(self, "viz_plan_t", None):
            self.viz_plan_t = self.plan_t       # one packet per replan (never read by the flight)
            w = self.win
            out["plan"] = {"t": round(float(self.plan_t), 1), "lo": w.cmin.tolist(),
                           "hi": (w.cmin + w.size - 1).tolist(),
                           "vox": (np.argwhere(w.occ) + w.cmin).reshape(-1).tolist(),
                           "front": [np.round(e["p"], 1).tolist() for e in self.mem.values()]}
        return out
''')
open(sys.argv[2], "w", encoding="utf-8").write(src)
