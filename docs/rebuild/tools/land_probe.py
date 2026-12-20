"""land_test.py, also printing the last 4 ticks before the land command:
STATE seed dist_m took_s [(vx, vy, vz, roll, pitch, vxy, contact, rest, range_down), ...]

Landing test (test harness only): take off, fly out to a point near the base on GPS, then let the agent's own
home/landing code bring it down. Reports where the drone really touched down (the simulator's true position is
read here, by the harness, to score the landing; the agent never sees it).

    python runs/slam/land_test.py <agent.py> <seed0> <n> [NAME=value ...]   (overrides module constants)

Each seed runs in its own process (one process kept growing by ~40 MB a simulator).
"""
import importlib.util, subprocess, sys
from pathlib import Path
sys.path.insert(0, ".")
import numpy as np
from cavesim.config import SimConfig
from cavesim.sim import Simulator

spec = importlib.util.spec_from_file_location("agent_mod", sys.argv[1])
T = importlib.util.module_from_spec(spec); spec.loader.exec_module(T)
seed0, n = int(sys.argv[2]), int(sys.argv[3])
for kv in sys.argv[4:]:
    k, v = kv.split("="); setattr(T, k, type(getattr(T, k))(float(v)))

class A(T.Agent):
    def step(s, obs):
        if s.phase != "home":
            s.phase = "explore_skip"
            out = s.away + [0, 0, 0]
            if obs.gps is not None and np.linalg.norm((np.asarray(obs.gps) - out)[:2]) < 1.5 or obs.t > 15:
                s.phase, s.gps_since = "home", obs.t - 5
                s.best_d, s.best_t = np.inf, obs.t
            else:
                g = np.asarray(obs.gps) if obs.gps is not None else obs.pos
                return T.Command(vel=np.clip(0.8 * (out - g), -2.5, 2.5))
        cmd = super().step(obs)
        s.hist = (getattr(s, "hist", []) + [(*np.round(obs.vel, 2).tolist(), round(float(obs.roll), 3), round(float(obs.pitch), 3), round(s.vxy, 2), s.contact, getattr(s, "rest", 0), round(float(min(obs.range_down or 9, 9)), 2))])[-4:]
        if cmd.land and not hasattr(s, "at_land"):
            s.at_land = s.hist
        return cmd

if n > 1:                                   # one child process per seed, then the summary
    res, hits = [], []
    for seed in range(seed0, seed0 + n):
        out = subprocess.run([sys.executable, __file__, sys.argv[1], str(seed), "1", *sys.argv[4:]],
                             capture_output=True, text=True).stdout
        for l in out.splitlines():
            if l.startswith("STATE"): print(l, flush=True)
        line = [l for l in out.splitlines() if l.startswith("seed ")][-1]
        print(line, flush=True)
        w = line.split()
        res.append((seed, w[2], float(w[3]), float(w[w.index("took") + 1]) if w[w.index("took") + 1] != "None" else None,
                    float(w[-1]) if w[-1] != "None" else None))
        hits.append(float(w[w.index("hit") + 1]) if "hit" in w else 0.0)
    dx = np.array([r[2] for r in res])
    print(f"SUMMARY {' '.join(sys.argv[4:]) or 'default'}: n={len(res)} outside3m={int((dx > 3).sum())} "
          f"max={dx.max():.2f} mean={dx.mean():.2f} long_landings={sum(1 for r in res if r[3] and r[3] > 4)} "
          f"hit_max={max(hits):.2f} hits>=1.0={sum(h >= 1.0 for h in hits)} crashed={sum(r[1] == 'crashed' for r in res)} "
          f"home_s mean={np.mean([r[4] for r in res if r[4]]):.2f} max={max(r[4] for r in res if r[4]):.1f}")
    sys.exit()
res = []
for seed in range(seed0, seed0 + n):
    rng = np.random.default_rng(seed + 1000)
    a = rng.uniform(0, 2 * np.pi)
    box = {}
    def make(*args):
        ag = A(*args); ag.away = np.array([8 * np.cos(a), 8 * np.sin(a), 2.5]); box["ag"] = ag; return ag
    sim = Simulator("maps/rescue_easy", 1, make, cfg=SimConfig(mission_time_s=80), lidar="lite", seed=seed)
    t_land = t_home = None
    try:
        while sim.step():
            d = sim.drones[0]
            if t_home is None and getattr(box.get("ag"), "phase", "") == "home":
                t_home = sim.t
            if d.status == "landing" and t_land is None:
                t_land = sim.t
            if d.status in ("landed", "crashed"):
                break
        d = sim.drones[0]
        dxy = float(np.linalg.norm((d.true_pos() - sim.base)[:2]))
        res.append((seed, d.status, dxy, (sim.t - t_land) if t_land else None))
        took = None if res[-1][3] is None else round(res[-1][3], 1)
        print("STATE", seed, round(dxy, 2), took, getattr(box.get("ag"), "at_land", None))
        print(f"seed {seed}: {d.status} {dxy:.2f} m from base, hit {max(d.hits, default=0.0):.2f} landing took {took} home_s {None if t_home is None else round(sim.t - t_home, 1)}", flush=True)
    finally:
        sim.close()
