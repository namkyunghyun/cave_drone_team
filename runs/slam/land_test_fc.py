"""Landing test, with the flight controller state at the land command (I0 = vertical integral, fl0 = floor gap,
drift = true xy drift during the landing; test tool only). Results: runs/slam/land_results/lt_*.txt.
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
        return super().step(obs)

if n > 1:                                   # one child process per seed, then the summary
    res = []
    for seed in range(seed0, seed0 + n):
        out = subprocess.run([sys.executable, __file__, sys.argv[1], str(seed), "1", *sys.argv[4:]],
                             capture_output=True, text=True).stdout
        line = [l for l in out.splitlines() if l.startswith("seed ")][-1]
        print(line, flush=True)
        w = line.split()
        res.append((seed, w[2], float(w[3]), float(w[-1]) if w[-1] != "None" else None))
    dx = np.array([r[2] for r in res])
    print(f"SUMMARY {' '.join(sys.argv[4:]) or 'default'}: n={len(res)} outside3m={int((dx > 3).sum())} "
          f"max={dx.max():.2f} mean={dx.mean():.2f} long_landings={sum(1 for r in res if r[3] and r[3] > 4)}")
    sys.exit()
res = []
for seed in range(seed0, seed0 + n):
    rng = np.random.default_rng(seed + 1000)
    a = rng.uniform(0, 2 * np.pi)
    def make(*args):
        ag = A(*args); ag.away = np.array([8 * np.cos(a), 8 * np.sin(a), 2.5]); return ag
    sim = Simulator("maps/rescue_easy", 1, make, cfg=SimConfig(mission_time_s=80), lidar="lite", seed=seed)
    t_land = None; I0 = fl0 = 0.0
    try:
        while sim.step():
            d = sim.drones[0]
            if d.status == "landing" and t_land is None:
                t_land = sim.t; I0 = float(d.fc.vel.i[2]); fl0 = float(getattr(d, "floor_gap", -1)); p0 = d.true_pos().copy()
            if d.status in ("landed", "crashed"):
                break
        d = sim.drones[0]
        dxy = float(np.linalg.norm((d.true_pos() - sim.base)[:2]))
        res.append((seed, d.status, dxy, (sim.t - t_land) if t_land else None))
        took = None if res[-1][3] is None else round(res[-1][3], 1)
        dr = float(np.linalg.norm((d.true_pos() - p0)[:2])) if t_land else -1
        print(f"seed {seed}: {d.status} {dxy:.2f} m from base I0={I0:.2f} fl0={fl0:.2f} drift={dr:.2f} end={sim.t:.1f} landing took {took}", flush=True)
    finally:
        sim.close()
