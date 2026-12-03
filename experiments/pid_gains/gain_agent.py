"""agents.team1_pid with different PID gains, for the gain sweep. Does not change team1_pid.py.

The gains come from environment variables so every run is its own process:
    PID_KP, PID_KI, PID_KD, PID_TRACE (jsonl file for the per-tick trace)
"""
import json
import os
from pathlib import Path

import numpy as np

import agents.team1_pid as base

KP = float(os.environ.get("PID_KP", base.KP))
KI = float(os.environ.get("PID_KI", base.KI))
KD = float(os.environ.get("PID_KD", base.KD))
TRACE = Path(os.environ.get("PID_TRACE", "trace.jsonl"))


class GainAgent(base.PIDFollower):
    def __init__(self, drone_id, n_drones, info):
        super().__init__(drone_id, n_drones, info)
        self.pid = base.PID(KP, KI, KD)            # only the gains differ from team1_pid
        TRACE.parent.mkdir(parents=True, exist_ok=True)
        self.trace = TRACE.open("w")

    def step(self, obs):
        cmd = super().step(obs)
        v = np.asarray(cmd.vel, dtype=float)
        self.trace.write(json.dumps({
            "t": round(float(obs.t), 2), "phase": self.phase, "wp": int(self.i), "skips": int(self.skips),
            "pos": np.round(obs.pos, 3).tolist(), "goal": np.round(np.asarray(self.goal, float), 3).tolist(),
            "v": np.round(v, 3).tolist(), "land": bool(cmd.land),
        }) + "\n")
        return cmd


Agent = GainAgent
