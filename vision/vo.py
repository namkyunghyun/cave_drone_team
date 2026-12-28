"""카메라로 내 위치 구하기(시각 주행계): 앞뒤 두 순간의 영상 8쌍이 가장 잘 겹치는 이동량을 찾아 쌓는다.
거리는 신경망 값. 자세의 롤, 피치는 IMU 값, 방향각(요)의 변화는 자이로 값을 영상으로 고친다. LiDAR와 실제 위치는 쓰지 않는다(실제 위치는 채점에만).
  python vision/vo.py data/flight_...npz [시작초 끝초]"""
import sys
from pathlib import Path
import numpy as np, torch, torch.nn.functional as F
sys.path.insert(0, str(Path(__file__).parent)); sys.path.insert(1, str(Path(__file__).resolve().parents[1]))
from cameras import C2B, HALF, OFFSET, ROOT, SIZE, cave, pixel_rays
from cavesim.api import body_rotation
from net import Net
DEV = "mps"; f32 = lambda a: torch.tensor(np.asarray(a), dtype=torch.float32, device=DEV)


class VO:
    """step(rgb, 거리 (8,h,h), R) -> 지난번부터 움직인 양(세계 방향, m), 방향각을 더 고칠 양(라디안)."""
    LEVELS = (8, 4, 2, 1); RB = {8: 3., 4: 2., 2: 1.2, 1: .7}; IT = {8: 10, 4: 10, 2: 10, 1: 12}; SR, SD, SY, KEY, TURN = .35, .2, 3e-3, 1.4, .35                        # 무늬 차이의 잡음, 신경망 거리의 오차(로그)

    def __init__(self, joint=True, carry=True):
        self.joint, self.carry = joint, carry; self.delta = None
        self.C, self.O, self.h = f32(C2B), f32(OFFSET), f32(HALF); self.key = None; self.v = torch.zeros(3, device=DEV)
        self.rays = {s: f32(pixel_rays(SIZE // s)) for s in (8, 4, 2, 1)}

    def pyramid(self, rgb):
        g = f32(rgb).mean(-1)[:, None] / 255; out = {}
        for s in (8, 4, 2, 1):
            x = F.avg_pool2d(g, s) if s > 1 else g
            blur = lambda y: F.avg_pool2d(F.pad(y, (3, 3, 3, 3), mode="replicate"), 7, 1)
            m = blur(x); out[s] = (x - m) / (blur((x - m) ** 2).sqrt() + .012)          # 조명 밝기를 지우고 무늬만
        return out

    def align(self, key, Ib, Rb, t, e, joint, levels=None, sy=None):
        """key(영상, 거리, 자세)의 픽셀을 지금 영상 8장에 비춰 가장 잘 겹치는 (이동 t, 방향각 om, 거리 보정 e)를 찾는다.
        같은 바위가 다른 카메라에 찍혀도 된다(되돌아올 때는 앞뒤 카메라가 바뀐다)."""
        Ia, da, Ra = key; om, ez, sy = torch.zeros((), device=DEV), f32([0, 0, 1]), sy or self.SY; levels = levels or self.LEVELS
        for s in levels:
            n = SIZE // s; px = 2 / n; J1 = Ib[s]; k = 2 if s == 1 else 1; v = n // k          # 가장 고운 단계는 픽셀을 하나씩 걸러 쓴다
            I0 = Ia[s][:, 0, ::k, ::k]; d = 1 / F.interpolate(1 / da, size=(n, n), mode="bilinear", align_corners=False)[:, 0, ::k, ::k]
            if e.shape[-1] != v: e = F.interpolate(e, size=(v, v), mode="bilinear", align_corners=False)
            D = torch.einsum("kij,kabj->kabi", self.C, self.rays[s][:, ::k, ::k]) @ Ra.T; O = self.O[:, None, None] @ Ra.T
            gx = F.pad(J1[..., 2:] - J1[..., :-2], (1, 1)) / (2 * px); gy = F.pad(J1[..., 2:, :] - J1[..., :-2, :], (0, 0, 1, 1)) / (2 * px)
            T = torch.cat([J1, gx, gy], 1).permute(1, 0, 2, 3).reshape(1, 3, 8 * n, n)          # 카메라 8장을 세로로 이어 붙인 그림
            for _ in range(self.IT[s]):
                dd = (d * e[:, 0].exp())[..., None]; x3 = D * dd + O - t; co, si = torch.cos(om), torch.sin(om)
                Rw = torch.stack([torch.stack([co, -si, 0 * co]), torch.stack([si, co, 0 * co]), ez]) @ Rb; Y = x3 @ Rw
                Q = torch.einsum("kabci,cij->kabcj", Y[..., None, :] - self.O, self.C); U = Q[..., :2] / Q[..., 2:].clamp(min=.05) / self.h[:, None]
                far = torch.where(Q[..., 2] > .1, U.abs().amax(-1), torch.full_like(Q[..., 2], 9.)); m, c = far.min(-1)   # 가장 가운데에 찍히는 카메라
                pick = lambda A: torch.gather(A, 3, c[..., None, None].expand(*c.shape, 1, A.shape[-1]))[..., 0, :]
                q, u = pick(Q), pick(U); z = q[..., 2].clamp(min=.05); h = self.h[c]; ok = (m < .96) & (d < 25)
                g2 = torch.stack([u[..., 0], (u[..., 1] + 1 + 2 * c) / 8 - 1], -1)
                S = F.grid_sample(T, g2.reshape(1, 8 * v, v, 2), align_corners=False)[0].reshape(3, 8, v, v); r = S[0] - I0
                # 영상 변화 = 기울기 * du/dq * dq/dt,  dq/dt = -C^T Rb^T
                a, b = S[1] / z / h, S[2] / z / h; gq = torch.stack([a, b, -(a * q[..., 0] + b * q[..., 1]) / z], -1)
                J = -torch.einsum("kabj,kabij->kabi", gq, self.C[c]) @ Rw.T; jw = J[..., 1] * x3[..., 0] - J[..., 0] * x3[..., 1]
                rb = ok / (1 + (r / self.RB[s]) ** 2) ** 2; w = rb / self.SR ** 2             # 안 맞는 픽셀(가려짐, 틀린 거리)은 무시
                Jd = -(J * D).sum(-1) * dd[..., 0]; J = torch.cat([J, jw[..., None]], -1); B = w * Jd ** 2 + 1 / self.SD ** 2      # 거리도 함께 푼다: 픽셀별로 소거
                gd = w * Jd * r + e[:, 0] / self.SD ** 2; JJ = J * (w * Jd)[..., None]; on = float(joint)
                H = torch.einsum("kab,kabi,kabj->ij", w, J, J) - on * torch.einsum("kabi,kabj,kab->ij", JJ, JJ, 1 / B) + torch.diag(torch.stack([w.sum() * 1e-3] * 3 + [torch.ones((), device=DEV) / sy ** 2]))
                g = torch.einsum("kab,kabi,kab->i", w, J, r) - on * torch.einsum("kabi,kab->i", JJ, gd / B) + torch.cat([torch.zeros(3, device=DEV), om[None] / sy ** 2])
                dt = -torch.linalg.solve(H.cpu(), g.cpu()).to(DEV); n_ = dt[:3].norm(); dt = dt * (.5 / n_).clamp(max=1); t = t + dt[:3]; om = om + dt[3]
                if joint: e = (e - ((gd + (JJ * dt).sum(-1)) / B)[:, None]).clamp(-.7, .7)
                if n_ < 5e-4: break
        return t, om, e, Rw, float((rb.sum() / ok.sum().clamp(min=1)).cpu()), float(ok.float().mean().cpu())

    LOST, SURE = .35, .6; lost = 0; fit = 1.

    def step(self, rgb, dep, R, guess=None):
        """기준 영상(약 KEY m마다 새로 정함)과 맞춘다. 바로 앞 영상보다 차이가 커서 방향각과 거리가 더 잘 잡힌다.
        guess: 명령한 속도로 짐작한 이번 이동량. 지난번 이동량과 이것 중 흐린 영상에서 더 잘 겹치는 쪽에서 시작한다."""
        self.cur = cur = (self.pyramid(rgb), f32(dep)[:, None], f32(R)); self.new_key = None
        if self.key is None: self.key, self.tk, self.e = cur, torch.zeros(3, device=DEV), torch.zeros(8, 1, SIZE // 2, SIZE // 2, device=DEV); return np.zeros(3), 0.
        e0 = F.avg_pool2d(self.e, 2); T0 = [self.tk + self.v]; G = None if guess is None else f32(guess)
        if G is not None: T0.append(self.tk + G)
        C = [self.align(self.key, cur[0], cur[2], t, e0, self.joint, (8, 4)) for t in T0]; b = max(C, key=lambda c: c[4] * min(1., c[5] / .5))
        t, om, e, Rw, fit, seen = self.align(self.key, cur[0], cur[2], b[0], b[2], self.joint, (2, 1)); self.fit = fit
        bad = fit < self.LOST or seen < .3 or (G is not None and fit < self.SURE and float((t - self.tk - G).norm()) > .3)      # 영상이 안 맞거나, 명령과 0.1초에 30 cm 넘게 다르다
        if bad:
            self.lost += 1; v = self.v if G is None else G; self.v = v; self.new_key = None; self.tk = torch.zeros(3, device=DEV); self.e = torch.zeros_like(self.e); self.key = cur      # 길을 잃음: 짐작으로 움직이고 지금 영상을 새 기준으로
            return v.cpu().numpy(), 0.
        v = t - self.tk; v = v * (0.45 / v.norm()).clamp(max=1); self.v, self.tk, self.e = v, self.tk + v, e      # 0.1초에 0.45 m 넘게는 못 움직인다
        dR = float(torch.arccos((((self.key[2].T @ Rw).trace() - 1) / 2).clamp(-1, 1)).cpu())
        if float(self.tk.norm()) > self.KEY or dR > self.TURN:
            # 끝난 기준 영상은 고친 거리와 함께 기억해 둔다(되돌아올 때 쓴다). back: 지금 위치에서 그 자리까지
            good = self.key[1] * torch.exp(self.e)
            self.new_key = ((self.key[0], good, self.key[2]), -self.tk.cpu().numpy())
            self.key = (cur[0], cur[1], Rw); self.tk = torch.zeros(3, device=DEV); self.e = torch.zeros_like(self.e)
        return v.cpu().numpy(), float(om.cpu())


class Memory:
    """지나온 곳의 영상 기억. 예전에 지나간 자리 근처에 오면 그때 영상과 맞춰 위치와 방향각을 바로잡는다.
    지도도 그때 위치로 그렸으므로, 실제 위치가 조금 틀려도 지도와는 어긋나지 않는다."""
    AGE, NEAR, FIT, K = 15., 2.5, .5, .4

    def __init__(self, vo): self.vo, self.keys, self.used, self.fit = vo, [], 0, []

    def fix(self, time, pos, yaw):
        """VO.step 바로 뒤에 부른다 -> 고친 위치, 고친 방향각."""
        if self.vo.new_key is not None:
            k, back = self.vo.new_key; self.keys.append((time, pos + back, k))
        old = [k for k in self.keys if time - k[0] > self.AGE]
        if not old: return pos, yaw
        d = [np.linalg.norm(k[1] - pos) for k in old]; i = int(np.argmin(d))
        if d[i] > self.NEAR: return pos, yaw
        _, kp, key = old[i]; z = torch.zeros(8, 1, SIZE // 4, SIZE // 4, device=DEV); Rb = self.vo.cur[2]
        t, om, _, _, fit, seen = self.vo.align(key, self.vo.cur[0], Rb, f32(pos - kp), z, True, (4, 2), .05)
        new, om = kp + t.cpu().numpy(), float(om.cpu()); self.fit.append(fit)
        if fit < self.FIT or seen < .5 or np.linalg.norm(new - pos) > 1.2 or abs(om) > .2: return pos, yaw
        self.used += 1; return pos + self.K * (new - pos), yaw + self.K * om


class Scale:
    """아래쪽 거리 센서로 신경망 거리의 배율을 맞춘다: 최근 n번의 (센서 / 아래 카메라 가운데 거리) 중앙값."""
    def __init__(self, n=15): self.q, self.n = [], n
    def __call__(self, dep, down):
        c = float(np.median(dep[7, 28:36, 28:36]))
        if down is not None and np.isfinite(down) and down > .3: self.q = (self.q + [np.log(down / c)])[-self.n:]
        return dep * float(np.exp(np.clip(np.median(self.q), -.6, .6))) if self.q else dep


class Nav:
    """LiDAR 없는 위치와 방향각. 방향각: 자이로를 쌓되, 자이로의 치우침을 영상으로 알아낸다(칼만 필터: 방향 오차와 치우침 두 개).
    위치: 영상 이동량 + 아래쪽 거리 센서로 맞춘 배율 + 기압계 높이 + 동굴 밖 GPS + 지나온 길의 영상 기억."""
    TAU = .6; CAL = 5.                                                                       # 출발 전 이 시간(초)까지 제자리에 떠서 자이로 치우침을 잰다
    S_BIAS, S_KEY, S_PLACE, Q_YAW, Q_BIAS = np.radians([.02, 1., 1., .05, .002])      # 1시그마: 켤 때 치우침(초당), 기준 영상 한 번, 기억 한 번, 자이로 잡음(초 제곱근당), 치우침 변화

    def __init__(self, pos, yaw, baro):
        self.vo, self.sc, self.pos, self.yaw, self.z0 = VO(), Scale(15), np.array(pos, float), float(yaw), pos[2] - baro
        self.mem = Memory(self.vo); self.x = np.zeros(2); self.P = np.diag([1e-8, self.S_BIAS ** 2]); self.age = 0.; self.vm = np.zeros(3); self.rp = None; self.still, self.gb = [], np.zeros(3)

    GATE = 3.; SOFT = False; log = None                                                          # 예상 오차의 몇 배까지 믿나

    def _update(self, H, z, s, t=0., kind=""):
        H = np.array(H, float)
        if self.SOFT: s = s * max(1., abs(z) / (2 * float(np.sqrt(H @ self.P @ H + s * s))))      # 예상을 벗어날수록 덜 믿는다
        S = float(np.sqrt(H @ self.P @ H + s * s)); ok = self.SOFT or abs(z) < self.GATE * S
        if self.log is not None: self.log.append((t, kind, float(np.degrees(z)), float(np.degrees(S)), ok))
        if not ok: return None                                                      # 자이로로 보아 있을 수 없는 방향 변화: 영상을 잘못 맞춘 것
        K = self.P @ H / (H @ self.P @ H + s * s); dx = K * z; self.P = self.P - np.outer(K, H @ self.P); self.yaw += dx[0]; self.x[1] += dx[1]; return dx[0]

    def step(self, t, rgb, dep, roll, pitch, gyro, down, baro, gps, cmd=None, dt=.1):
        """gyro: 지난번부터의 각속도 적분 (3,). 돌려주는 값: 위치, 방향각."""
        if self.rp is None: self.rp = np.array([roll, pitch])
        if t < self.CAL:
            if t >= 1.: self.still.append(np.array(gyro, float)); self.gb = np.mean(self.still, 0)
            turn = 0.                                                               # 제자리: 방향은 그대로, 자이로 값은 모두 치우침
        else:
            g = np.asarray(gyro) - self.gb; a, b = (np.array([roll, pitch]) + self.rp) / 2      # 0.1초 동안의 가운데 기울기(끝 값을 쓰면 2분에 10도 넘게 틀어진다)
            turn = (g[1] * np.sin(a) + g[2] * np.cos(a)) / np.cos(b) + self.x[1] * dt
        self.rp = np.array([roll, pitch]); self.yaw += turn; A = np.array([[1, dt], [0, 1]]); self.age += dt
        self.P = A @ self.P @ A.T + np.diag([self.Q_YAW ** 2, self.Q_BIAS ** 2]) * dt
        if cmd is not None: self.vm = self.vm + (np.asarray(cmd, float) - self.vm) * min(1., dt / self.TAU)      # 명령을 뒤따르는 실제 속도의 짐작
        self.dep = self.sc(dep, down); mv, om = self.vo.step(rgb, self.dep, body_rotation(roll, pitch, self.yaw), None if cmd is None else self.vm * dt)      # dep: 배율을 맞춘 거리(지도에도 이것을 쓴다)
        self.pos = self.pos + mv
        if self.vo.new_key is not None:                                             # 기준 영상이 바뀔 때: 그동안 영상이 본 회전과 자이로가 본 회전의 차이
            self._update([0, self.age], np.clip(om, -.05, .05), self.S_KEY * (1 if abs(om) < .05 else 5), t, "key"); self.age = 0.
            self.vo.key = (self.vo.key[0], self.vo.key[1], f32(body_rotation(roll, pitch, self.yaw)))
        n = self.mem.used; p, y = self.mem.fix(t, self.pos, self.yaw)
        if self.mem.used > n:
            if self._update([1, 0], (y - self.yaw) / self.mem.K, self.S_PLACE, t, "place") is not None: self.pos = p
        self.pos[2] += .03 * (baro + self.z0 - self.pos[2])
        if gps is not None and np.isfinite(gps).all(): self.pos = self.pos + .1 * (np.asarray(gps, float) - self.pos)      # 동굴 밖에서만 잡힌다
        return self.pos.copy(), self.yaw


def main():
    f = np.load(sys.argv[1]); t0, t1 = (float(x) for x in sys.argv[2:4]) if len(sys.argv) > 3 else (0, 1e9)
    name = next(m for m in ("rescue_easy", "rescue_hard", "small_2", "medium_1") if m in sys.argv[1]); lens = cave(name)
    net = Net().to(DEV); net.load_state_dict(torch.load(ROOT / "out/net.pt", map_location=DEV)); net.eval(); torch.manual_seed(0)
    VO.KEY = float(sys.argv[4]) if len(sys.argv) > 4 else VO.KEY; ks = np.flatnonzero((f["t"] >= t0) & (f["t"] < t1)); res = {}
    bias, rg, G = np.radians(.15), np.random.default_rng(5), []; runs = {n: dict(vo=VO(), sc=Scale(15), P=[], y=[], p=f["true_pos"][ks[0]].copy(), yaw=f["rpy"][ks[0]][2]) for n in ("영상 주행계", "영상 주행계 + 지나온 곳 기억")}
    for r in runs.values(): r["mem"] = Memory(r["vo"])
    for k in ks:
        rgb, td, _ = lens.rig(f["true_pos"][k], f["true_R"][k]); td = np.minimum(td, 60)[:, ::2, ::2]
        noisy = np.clip(rgb + np.random.default_rng(int(k)).normal(0, 2, rgb.shape), 0, 255)          # 두 순간의 잡음은 서로 다르다
        x = f32(noisy).permute(0, 3, 1, 2)[None] / 255
        with torch.no_grad(): d = net(x)[0][0].exp().cpu().numpy()
        R = body_rotation(*f["rpy"][k])
        down = float(np.median(td[7, 31:33, 31:33])) * (1 + rg.normal(0, .02))          # 기록에 센서 값이 없어 흉내 낸다: 실제 거리 + 잡음 2%
        with torch.no_grad():
            dy = 0. if k == ks[0] else (f["rpy"][k][2] - f["rpy"][k - 1][2] + np.pi) % (2 * np.pi) - np.pi + .1 * bias + rg.normal(0, 2e-4)      # 자이로 흉내: 치우침 0.15도/초
            for n, r in runs.items():
                r["yaw"] += dy; mv, om = r["vo"].step(noisy, r["sc"](d, down), body_rotation(*f["rpy"][k][:2], r["yaw"])); r["p"] = r["p"] + mv; r["yaw"] += om
                if "기억" in n: r["p"], r["yaw"] = r["mem"].fix(f["t"][k], r["p"], r["yaw"])
                r["P"].append(r["p"].copy()); r["y"].append(r["yaw"] - f["rpy"][k][2])
        G.append(f["true_pos"][k])
    G = np.array(G); dG = np.diff(G, axis=0); L = np.linalg.norm(dG, axis=1).sum(); print("실제로 간 거리 %.0f m" % L)
    T = f["t"][ks]
    for n, r in runs.items():
        p = np.array(r["P"]); e = np.linalg.norm(p - G, axis=1); q = np.degrees((np.array(r["y"]) + np.pi) % (2 * np.pi) - np.pi); rel = []
        for i in range(0, len(G), 5):                                               # 예전에 지나간 자리(2 m 안)에서 그때의 위치 추정과 얼마나 어긋나나
            o = np.flatnonzero(T < T[i] - 20)
            if len(o):
                w = np.linalg.norm(G[o] - G[i], axis=1); m = o[w.argmin()]
                if w.min() < 2: rel.append(np.linalg.norm((p[i] - p[m]) - (G[i] - G[m])))
        print(f"{n}: 위치 오차 마지막 {e[-1]:.1f} m, 최대 {e.max():.1f} m ({100 * e.max() / L:.1f}%), 방향각 최대 {np.abs(q).max():.1f}도, 되돌아올 때 내 지도와의 어긋남 중앙 {np.median(rel) if rel else -1:.2f} m, 최대 {np.max(rel) if rel else -1:.2f} m, 기억 사용 {r['mem'].used}회, 겹침 {np.median(r['mem'].fit) if r['mem'].fit else 0:.2f}")
        res[n] = p
    np.savez(ROOT / "out/vo.npz", truth=G, **{f"p{i}": p for i, p in enumerate(res.values())})


if __name__ == "__main__": main()
