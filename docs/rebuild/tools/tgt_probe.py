"""What the agent is told: info['target'] with target_error 0 and 20, per seed (lands at once)."""
import sys, json, contextlib, io
sys.path.insert(0, r"C:\Users\nonel\cave_rebuild")
from cavesim.api import Agent, Command
from cavesim.sim import run_mission
from cavesim.config import SimConfig

seen = {}


class Probe(Agent):
    def __init__(self, drone_id, n_drones, info):
        super().__init__(drone_id, n_drones, info)
        seen["t"] = list(info["target"])

    def step(self, obs):
        return Command(land=True)


out = {}
for s in range(int(sys.argv[1]), int(sys.argv[2])):
    for e in (0.0, 20.0):
        with contextlib.redirect_stdout(io.StringIO()):
            run_mission("maps/rescue_easy", Probe, n_drones=1, seed=s, lidar="lite", cfg=SimConfig(target_error_m=e))
        out[f"{s}_{int(e)}"] = seen["t"]
    a, b = out[f"{s}_0"], out[f"{s}_20"]
    d = [b[i] - a[i] for i in range(3)]
    print(s, "e0", [round(x, 1) for x in a], "offset", [round(x, 1) for x in d], "|d| %.1f  |dxy| %.1f" % (sum(x * x for x in d) ** .5, (d[0] ** 2 + d[1] ** 2) ** .5), flush=True)

