"""r32를 한 번 날려 틱마다 자세를 저장한다(카메라 영상은 나중에 이 자세로 그린다).
true_*: 영상을 그리고 채점할 때만 쓴다. odom_*: 드론이 스스로 아는 값.
  ~/miniforge3/envs/cave-drone/bin/python vision/record_flight.py rescue_easy 40308 0"""
import json, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from agents.team1 import Agent
from cavesim.config import SimConfig
from cavesim.sim import Simulator
name, seed, err = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
sim = Simulator(ROOT / "maps" / name, 1, Agent, cfg=SimConfig(target_error_m=err), lidar="lite", seed=seed)
d, rows, go = sim.drones[0], [], True
while go:
    pos, R = d.true_pos(), d.R.copy()          # observe()가 쓰는 것과 같은 순간
    go = sim.step()
    o = d.last_obs
    rows.append(np.r_[o.t, pos, R.ravel(), o.pos, o.roll, o.pitch, o.yaw, d.cmd.vel])
A = np.array(rows)
out = ROOT / "data" / f"flight_{name}_s{seed}_e{int(err)}.npz"
np.savez_compressed(out, t=A[:, 0], true_pos=A[:, 1:4], true_R=A[:, 4:13].reshape(-1, 3, 3), odom_pos=A[:, 13:16], rpy=A[:, 16:19], cmd=A[:, 19:22])
print(out, len(A), json.dumps({k: v for k, v in sim.score().items() if k in ("success", "lap_time_s", "worst_hit_ms", "time_s")}))
