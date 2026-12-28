"""r32를 한 번 날려 LiDAR를 뺀 실제 센서 값까지 저장한다(위치 계산을 빠르게 시험하려고).
  .venv/bin/python vision/record_sensors.py 동굴 시드 [멈출 초]"""
import json, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from agents.team1 import Agent
from cavesim.config import SimConfig
from cavesim.sim import Simulator
name, seed = sys.argv[1], int(sys.argv[2]); stop = float(sys.argv[3]) if len(sys.argv) > 3 else 1e9; HOVER = float(sys.argv[4]) if len(sys.argv) > 4 else 0.; tag = f"_h{HOVER:.0f}" if HOVER else ""


class Wait(Agent):
    """처음 HOVER초 동안 제자리에 떠 있다가 출발한다."""
    def step(self, obs):
        c = super().step(obs)
        if obs.t < HOVER: c.vel = (0., 0., 0.); c.yaw_rate = 0.
        return c


sim = Simulator(ROOT / "maps" / name, 1, Wait, cfg=SimConfig(), lidar="lite", seed=seed); d = sim.drones[0]; K = {k: [] for k in "t true_pos true_R rpy gyro down baro gps".split()}; go = True
while go and sim.t < stop:
    p, R = d.true_pos(), d.R.copy(); go = sim.step(); o = d.last_obs; w = np.asarray(o.imu).reshape(-1, 7)[:, 4:7]
    for k, v in (("t", o.t), ("true_pos", p), ("true_R", R), ("rpy", (o.roll, o.pitch, o.yaw)), ("gyro", w.sum(0) / 240 if len(w) else np.zeros(3)), ("down", o.range_down), ("baro", o.baro_alt), ("gps", o.gps if o.gps is not None else np.full(3, np.nan))): K[k].append(v)
np.savez_compressed(ROOT / f"data/sensors_{name}_s{seed}{tag}.npz", **{k: np.array(v, float) for k, v in K.items()}); print(name, seed, len(K["t"]), sim.score().get("success"))
