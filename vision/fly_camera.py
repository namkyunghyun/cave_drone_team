"""카메라 거리만 보고 비행: r32의 계획과 제어는 그대로 두고, LiDAR 거리값을 카메라 8대 -> 신경망이 낸 거리로 바꾼다.
--person: 생존자도 카메라 신경망(person.py)으로 찾는다. 시뮬레이터의 감지 값은 버린다. 생존자의 실제 위치는 영상에 마네킹을 그릴 때만 쓴다.
옵션이 없으면 빌리는 것: --person이 없으면 생존자 감지, --vo가 없으면 드론 위치(obs.pos, 시뮬레이터의 LiDAR-관성 추정).
--vo: 위치도 카메라(vo.py) + 아래쪽 거리 센서 + 기압계로 구한다. 롤, 피치는 IMU 값, 방향각은 자이로를 쌓고 영상으로 고친다(obs.yaw는 시뮬레이터의 LiDAR 주행계 값이라 이륙 방향으로만 한 번 쓴다).
명령 속도는 내가 아는 방향각 기준이므로, 시뮬레이터가 받는 좌표로 돌려서 보낸다. 이때 LiDAR에서 온 값은 하나도 들어가지 않는다. LiDAR 거리값은 에이전트에 들어가지 않는다.
실제 자세는 렌즈에 비친 영상을 그릴 때와 채점에만 쓴다.
  .venv/bin/python vision/fly_camera.py rescue_easy 시드 [오차] [--time 초] [--tag 이름] [--truth: 정답 거리로(한계 확인)]"""
import argparse, dataclasses, json, sys, time
from pathlib import Path
import numpy as np, torch
ROOT = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(ROOT / "vision"), str(ROOT)]
import agents.team1 as T
from cavesim.config import SimConfig
from cavesim.sim import Simulator
from cameras import C2B, HALF, OFFSET, SIZE, cave
from cavesim.api import Detection, body_rotation
from net import Net
from person import Finder, decode, put
from vo import Nav
ap = argparse.ArgumentParser(); ap.add_argument("map"); ap.add_argument("seed", type=int); ap.add_argument("err", type=float, nargs="?", default=0)
ap.add_argument("--time", type=float, default=600); ap.add_argument("--tag", default="cam"); ap.add_argument("--truth", action="store_true"); ap.add_argument("--vo", action="store_true"); ap.add_argument("--person", action="store_true"); ap.add_argument("--poison", action="store_true", help="LiDAR 거리, 위치, 속도를 엉터리로 바꿔 넣는다: 정말 안 쓰면 비행이 같아야 한다"); ap.add_argument("--guess", action="store_true", help="명령한 속도를 이동량의 출발 짐작으로 쓴다"); ap.add_argument("--gate", type=float, default=3.); ap.add_argument("--net", default="out/net.pt")
a = ap.parse_args(); H = SIZE // 2; name = f"{a.tag}_{a.map}_s{a.seed}_e{int(a.err)}"
net = Net().to("mps"); net.load_state_dict(torch.load(ROOT / a.net, map_location="mps")); net.eval()
lens = cave(a.map)
Nav.GATE = a.gate
if a.vo: T.MATCH_K = 0.                                              # 지도 맞춤은 영상 기억이 대신한다
if a.person:
    s_ = next(q for q in json.loads((ROOT / "maps" / a.map / "truth.json").read_text())["artifacts"] if q["type"] == "survivor")
    put(lens, "survivor", np.array(s_["pos"], float), s_.get("yaw", 0.)); finder = Finder().to("mps"); finder.load_state_dict(torch.load(ROOT / "out/person.pt", map_location="mps")); finder.eval(); T.RESCUED_M = 2.5
SIM, rows, errs = {}, [], []; torch.manual_seed(a.seed)


class Eyes(T.Agent):
    def beams(self, dirs):
        """LiDAR 빔 방향마다 그 방향이 가장 가운데에 찍히는 카메라와 픽셀."""
        q = np.einsum("nj,kji->kni", dirs, C2B); uv = q[..., :2] / np.maximum(q[..., 2:], 1e-6) / HALF[:, None, None]
        m = np.where(q[..., 2] > 1e-3, np.abs(uv).max(-1), 9.); c = m.argmin(0); i = np.arange(len(dirs))
        px = np.clip(((uv[c, i] + 1) / 2 * H).astype(int), 0, H - 1); self.pix = (c, px[:, 1], px[:, 0]); self.lz = 1 / q[c, i, 2]

    def step(self, obs):
        if a.poison:
            g = np.random.default_rng(int(obs.t * 10)); n = len(obs.lidar_ranges)
            obs = dataclasses.replace(obs, pos=g.normal(0, 50, 3), vel=g.normal(0, 5, 3), lidar=g.normal(0, 5, (n, 3)), lidar_ranges=g.uniform(.2, 30, n), lidar_t=None)
        d = SIM["s"].drones[0]; rgb, z, _ = lens.rig(d.true_pos(), d.R)
        x = torch.tensor(rgb).to("mps").float().permute(0, 3, 1, 2)[None] / 255
        with torch.no_grad(): dep = net((x + torch.randn_like(x) * .02).clamp(0, 1))[0][0].exp().cpu().numpy()
        zt = z[:, ::2, ::2]
        if a.truth: dep = np.where(np.isfinite(zt), zt, 60.)
        lidar_yaw, R = obs.yaw, body_rotation(obs.roll, obs.pitch, obs.yaw)
        if not hasattr(self, "seen"):
            self.seen = []; self.nav = Nav(obs.gps if obs.gps is not None else [0, 0, obs.baro_alt], obs.yaw, obs.baro_alt); self.nav.log = SIM.setdefault("yawlog", [])      # 이륙 자리와 이륙 방향만 안다
        if a.vo:
            g = np.asarray(obs.imu)[:, 4:7].sum(0) / 240 if obs.t > 0 and len(obs.imu) else np.zeros(3)
            with torch.no_grad(): self.pv, self.yaw = self.nav.step(obs.t, rgb + np.random.default_rng(int(obs.t * 10)).normal(0, 2, rgb.shape), dep, obs.roll, obs.pitch, g, None if a.truth else obs.range_down, obs.baro_alt, obs.gps, getattr(self, "my_cmd", np.zeros(3)) if a.guess else None)
            R = body_rotation(obs.roll, obs.pitch, self.yaw)
            dep = self.nav.dep
            obs = dataclasses.replace(obs, pos=self.pv.copy(), vel=None, yaw=(self.yaw + np.pi) % (2 * np.pi) - np.pi)
        if a.person:
            with torch.no_grad(): sc_, at = decode(*finder((x[0] + torch.randn_like(x[0]) * .02).clamp(0, 1)), np.arange(8))
            i = int(sc_.argmax()); far = float(np.linalg.norm(at[i])); found = sc_[i] > .5 and far < 8
            SIM.setdefault("finds", []).append((obs.t, float(sc_[i]), far) if found else None)
            if not found: self.miss = getattr(self, "miss", 0) + 1
            else: self.miss = 0
            if getattr(self, "miss", 0) > 10: self.seen = []                      # 1초 넘게 안 보이면 예전 값은 버린다(잘못 본 것이 쌓이지 않게)
            obs = dataclasses.replace(obs, detections=[Detection("survivor", at[i])] if found else [])
        det = []
        for q in obs.detections:                                                  # 감지 잡음 0.2 m: 최근 7번의 중앙값을 쓴다
            if q.type == "survivor":
                self.seen = (self.seen + [obs.pos + R @ np.asarray(q.rel_pos)])[-7:]
                if len(self.seen) >= 4 and np.linalg.norm(np.std(self.seen, 0)) < 1.: det.append(dataclasses.replace(q, rel_pos=R.T @ (np.median(self.seen, 0) - obs.pos)))
            else: det.append(q)
        obs = dataclasses.replace(obs, detections=det)
        dark = rgb.reshape(8, H, 2, H, 2, 3).max((2, 4, 5)) < 5            # 조명이 되돌아오지 않는 캄캄한 곳(바깥 하늘): 멀다
        if not hasattr(self, "pix"): self.beams(np.asarray(obs.lidar_dirs, float))
        r = np.where(dark, np.inf, dep)[self.pix] * self.lz; t = zt[self.pix] * self.lz

        if a.vo:                                                                  # 바위에 붙으면 카메라는 거리를 못 잰다: 가라고 했는데 못 움직이면 그쪽에 바위가 있다
            self.past = (getattr(self, "past", []) + [(self.pv.copy(), getattr(self, "my_cmd", np.zeros(3)))])[-13:]; go = np.mean([q[1] for q in self.past[:-1]], 0) if len(self.past) == 13 else np.zeros(3); v = np.linalg.norm(go)
            if obs.t > Nav.CAL + 2 and v > .6 and min(q[1] @ go / v for q in self.past[:-1]) > .4 and (self.pv - self.past[0][0]) @ go / v < .25 * 1.2 * v: self.wall = (obs.t + 1.5, go / v); SIM["touch"] = SIM.get("touch", 0) + 1; self.past = []
            if obs.t < getattr(self, "wall", (0,))[0]: r = np.where(np.asarray(obs.lidar_dirs) @ (R.T @ self.wall[1]) > .82, np.minimum(r, .35), r)
        r = np.where(r > 40, np.inf, r); ok = np.isfinite(r); near = np.isfinite(t) & (t < 15) & ok
        errs.append(np.median(np.abs(r - t)[near] / t[near]) if near.any() else np.nan)
        obs = dataclasses.replace(obs, lidar_ranges=r, lidar=np.asarray(obs.lidar_mount) + np.asarray(obs.lidar_dirs)[ok] * r[ok, None], lidar_t=None)
        rows.append(np.r_[obs.t, d.true_pos(), d.R.ravel(), obs.pos, obs.roll, obs.pitch, obs.yaw, (np.nanmin(t) if np.isfinite(t).any() else np.inf), r.min()])
        SIM["a"] = self; cmd = super().step(obs)
        if a.vo and obs.t < Nav.CAL: cmd.vel = (0., 0., 0.); cmd.yaw_rate = 0.
        if a.vo:
            self.my_cmd = np.asarray(cmd.vel, float).copy(); SIM.setdefault("fit", []).append(self.nav.vo.fit)
            q = lidar_yaw - self.yaw; c, n = np.cos(q), np.sin(q); v = np.asarray(cmd.vel, float)      # 몸통 기준으로는 같은 명령
            cmd.vel = (c * v[0] - n * v[1], n * v[0] + c * v[1], v[2]); SIM["yaw"] = float(np.degrees((-q + np.pi) % (2 * np.pi) - np.pi))
        return cmd


T.LOG = ROOT / f"out/{name}.csv"; w0 = time.time()
sim = SIM["s"] = Simulator(ROOT / "maps" / a.map, 1, Eyes, cfg=SimConfig(target_error_m=a.err), lidar="lite", seed=a.seed)
last = -1
while sim.step() and sim.t < a.time:
    if int(sim.t) // 20 != last:
        last = int(sim.t) // 20; g = SIM["a"]; tgt = getattr(g, "target", None)
        print("%4.0f초 %-8s 위치 %s 목표까지 %.0f m 위치오차 %.1f m 방향오차 %.1f도 부딪힘 %d 거리오차 %.0f%% (실제 %.0f초)" % (sim.t, g.phase, np.round(rows[-1][1:4], 1), np.linalg.norm(g.P - tgt) if tgt is not None else -1, np.linalg.norm(rows[-1][13:16] - rows[-1][1:4]), SIM.get("yaw", 0), len(sim.drones[0].hits), 100 * np.nanmedian(errs[-200:]), time.time() - w0), flush=True)
(ROOT / f"out/{name}_yaw.json").write_text(json.dumps(SIM.get("yawlog", []), default=float))
s = sim.score(); A = np.array(rows)
np.savez_compressed(ROOT / f"data/{name}.npz", t=A[:, 0], true_pos=A[:, 1:4], true_R=A[:, 4:13].reshape(-1, 3, 3), odom_pos=A[:, 13:16], rpy=A[:, 16:19], near=A[:, 19:21])
res = {k: s.get(k) for k in ("success", "lap_time_s", "rescued_at_s", "crashed", "crash_cause", "out_of_course", "battery_dead", "collisions", "worst_hit_ms", "time_s")}
res |= {"끝난 단계": SIM["a"].phase, "비행 시간": round(sim.t, 1), "거리 오차 중앙(%)": round(100 * float(np.nanmedian(errs)), 1), "날아간 거리(m)": round(float(np.linalg.norm(np.diff(A[:, 1:4], axis=0), axis=1).sum()), 1), "truth": a.truth, "vo": a.vo, "person": a.person, "사람을 본 횟수": sum(q is not None for q in SIM.get("finds", [])), "처음 본 때": next((round(q[0], 1) for q in SIM.get("finds", []) if q), None), "바위에 붙음": SIM.get("touch", 0), "길 잃음": SIM["a"].nav.vo.lost, "겹침 5%": round(float(np.percentile(SIM.get("fit", [0]), 5)), 2), "기억 사용": SIM["a"].nav.mem.used, "위치 오차 최대(m)": round(float(np.linalg.norm(A[:, 13:16] - A[:, 1:4], axis=1).max()), 1)}
(ROOT / f"out/{name}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str)); print(json.dumps(res, ensure_ascii=False, default=str))
