# Diagnostic copy of runs/slam/run_slam.py (test tool only, never the agent): also logs the simulator's true state
# (position, velocity, floor gap, air disturbance, command) to $TRUTH_OUT within $TRUTH_WIN="t0,t1". Run from the repo
# root with PYTHONPATH=. ; used to find the v56 e0 s5 landing failure (ground effect + floor turbulence).
import json, os, sys, time
from pathlib import Path
import numpy as np
if os.environ.get("SLAM_AGENT"):
    import importlib.util
    _spec = importlib.util.spec_from_file_location("team1_alt", os.environ["SLAM_AGENT"])
    T = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(T)
else:
    import agents.team1 as T
from cavesim.config import SimConfig
from cavesim.sim import run_mission
import cavesim.sim as S
TR = open(os.environ["TRUTH_OUT"], "w")
TW = [float(x) for x in os.environ.get("TRUTH_WIN", "300,330").split(",")]
_ot = S.Simulator.apply_thrust
_last = [-1.0]
def _apply(self, d, dt):
    if TW[0] <= self.t <= TW[1] and self.t - _last[0] >= 0.099:
        _last[0] = self.t
        p, v = d.true_pos(), d.true_vel()
        TR.write(f"{self.t:.1f} {d.status} {p[0]:.2f} {p[1]:.2f} {p[2]:.2f} {v[0]:.2f} {v[1]:.2f} {v[2]:.2f} "
                 f"cl={getattr(d,'clearance',-1):.2f} fl={getattr(d,'floor_gap',-1):.2f} acc={np.round(getattr(d,'aero_acc',np.zeros(3)),2).tolist()} "
                 f"cmd={np.round(np.asarray(d.cmd.vel,float),2).tolist() if d.cmd is not None and d.cmd.vel is not None else None} base={np.round(self.base,2).tolist()}\n")
    return _ot(self, d, dt)
S.Simulator.apply_thrust = _apply

# Test harness only (not the agent): note the mission time of every new hit, to tell where hits happen.
HITS = []
_orig = S.Simulator.check_contacts
def _logged(self, d, v_before):
    n = len(d.hits)
    _orig(self, d, v_before)
    if len(d.hits) > n:
        HITS.append((round(self.t, 1), round(d.hits[-1], 2)))
S.Simulator.check_contacts = _logged

seed, secs = int(sys.argv[1]), float(sys.argv[2])
MAP, _, FAKE_KEY = os.environ.get("SLAM_MAP", "rescue_easy").partition("@")
# places drones of earlier runs flew through (odometry frame, from runs/slam/*.csv logs), spread over the cave
FAKE = {"g1": (66.3, -1.8, 3.6), "g2": (100.3, -55.1, 5.0), "g3": (124.0, -122.6, 8.0), "g4": (105.0, -151.5, 7.0),
        "g5": (150.3, -177.7, 15.7), "g6": (151.4, -232.1, 22.4), "g7": (53.1, 0.7, 9.7), "g8": (138.9, -151.5, 7.3),
        # seen free by the LiDAR but never flown to in any run (v26-v30 maps, >= 11 m from every track)
        "g9": (106.0, 2.0, 2.0), "g10": (144.2, -172.8, 27.5), "g11": (45.0, 7.8, 1.5),
        # survivors lie on the floor (2026-12-07): the g places dropped to the floor below them (+0.3 m), the floor
        # being the median over 25 v30 maps of the first rock voxel under the point. f5/f8/f9 are pit floors.
        "f1": (66.3, -1.8, 1.3), "f2": (100.3, -55.1, 1.3), "f3": (124.0, -122.6, 2.8), "f4": (105.0, -151.5, 5.3),
        "f5": (150.3, -177.7, 1.3), "f6": (151.4, -232.1, 21.3), "f7": (53.1, 0.7, 2.8), "f8": (138.9, -151.5, 0.8),
        "f9": (106.0, 2.0, 0.8), "f10": (144.2, -172.8, 17.0), "f11": (45.0, 7.8, 2.3),
        # f13-f25: floor under v35 seed 0 crumbs every ~15 m of track (own map), 0.3 m up
        "f13": (29.4, -4.7, 5.8), "f14": (81.6, -1.6, 0.3), "f15": (99.7, -11.8, 0.8), "f16": (100.2, -28.4, 3.8),
        "f17": (101.3, -71.4, 0.8), "f18": (101.8, -87.7, 0.3), "f19": (112.9, -99.0, 0.8), "f20": (126.5, -106.8, 3.3),
        "f21": (126.3, -137.5, 0.8), "f22": (120.8, -151.5, 1.3), "f23": (151.5, -161.2, 0.3), "f24": (149.3, -187.6, 20.8),
        "f25": (149.5, -203.7, 21.3)}
FAKE_R = 3.0      # the guide: rescue = within 3 m of the survivor
fake = np.array(FAKE[FAKE_KEY], float) if FAKE_KEY else None
FK = {"rescue": None, "land": None, "dxy": None}
STOP = os.environ.get("SLAM_STOP", "")
ab = os.environ.get("SLAM_ABORT", "600,900")
ABORT = None if ab == "0" else [float(x) for x in ab.split(",")]
tag = sys.argv[3] if len(sys.argv) > 3 else f"s{seed}"
T.LOG = Path(f"runs/slam/{tag}.csv")
box = {}
class A(T.Agent):
    def __init__(s, *a):
        super().__init__(*a); box["a"] = s
        if fake is not None:
            s.target = fake.copy()
    def _sense(s, obs):
        super()._sense(obs)
        if fake is not None:                   # the real survivor is not there in this test; the fake one is
            s.survivor = None if FK["rescue"] is None else fake.copy()
            if FK["rescue"] is None and np.linalg.norm(s.P - fake) < FAKE_R:
                FK["rescue"] = round(obs.t, 1)
                s.survivor = fake.copy()
    def step(s, obs):
        if secs > 0 and obs.t > secs:          # test cut-off: land where we are
            return T.Command(land=True)
        if STOP == "rescue" and s.phase in ("back", "home"):
            return T.Command(land=True)
        if ABORT and ((s.phase in ("enter", "explore") and obs.t > ABORT[0]) or obs.t > ABORT[1]):
            return T.Command(land=True)        # hopeless: do not spend another half hour on it
        cmd = super().step(obs)
        if fake is not None and getattr(cmd, "land", False) and FK["land"] is None:
            FK["land"] = round(obs.t, 1)
            gp = s.P + (s.gps_off if s.gps_off is not None else 0.0)    # GPS-fixed, as the landing uses
            FK["dxy"] = round(float(np.linalg.norm((s.base - gp)[:2])), 2)
        return cmd
w0 = time.time()
TERR = float(os.environ.get("SLAM_TERR", "0"))
cfg = SimConfig(target_error_m=TERR)
r = run_mission(f"maps/{MAP}", A, n_drones=1, lidar="lite", seed=seed, cfg=cfg)
a = box["a"]
keys = ["success", "lap_time_s", "rescued_at_s", "crashed", "crash_cause", "battery_dead", "out_of_course",
        "collisions", "worst_hit_ms"]
res = {k: r.get(k) for k in keys}
res["wall_s"] = round(time.time() - w0)
res["map"], res["stop"], res["abort"], res["target_error_m"] = MAP, STOP, ABORT, TERR
res["agent"] = os.environ.get("SLAM_AGENT", "agents/team1.py")
res["hits"] = HITS
res["sim_other"] = {k: v for k, v in r.items() if k not in keys}      # every other field the sim reports
if fake is not None:
    res["fake"] = FAKE_KEY
    res["fake_rescue_s"], res["fake_lap_s"], res["fake_land_dxy"] = FK["rescue"], FK["land"], FK["dxy"]
print(json.dumps(res, default=str))
L = a.map.L
np.savez_compressed(f"runs/slam/{tag}_map.npz", L=L, c0=a.map.c0, crumbs=np.array(a.crumbs),
                    mem=np.array([e["p"] for e in a.mem.values()]) if a.mem else np.zeros((0, 3)))
json.dump(res, open(f"runs/slam/{tag}.json", "w"), default=str)
