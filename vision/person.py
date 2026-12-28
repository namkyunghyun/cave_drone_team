"""카메라로 생존자 찾기: 영상 한 장 -> 사람이 있는 칸(32 x 32)과 거기까지의 거리. LiDAR와 시뮬레이터의 감지기는 쓰지 않는다.
  python vision/person.py [초]   rescue_hard, small_2에서 배우고 rescue_easy, medium_1(처음 보는 동굴)로 시험한다
배낭, 헬멧, 휴대폰, 밧줄을 함께 놓아 사람만 고르게 한다. 사람 모델은 시뮬레이터에 든 구조 마네킹 하나뿐이라 크기, 밝기, 색, 기울기를 바꿔 가며 쓴다."""
import json, sys, time
from pathlib import Path
import numpy as np, torch, torch.nn as nn, torch.nn.functional as F, trimesh
from scipy.spatial.transform import Rotation
sys.path.insert(0, str(Path(__file__).parent))
from cameras import C2B, HALF, OFFSET, ROOT, SIZE, cave, vertex_normals
from net import block
DEV = "mps" if torch.backends.mps.is_available() else "cpu"; G = 32
THINGS = ("survivor", "backpack", "helmet", "phone", "rope")


def model(name):
    """꼭짓점(바닥이 z=0), 삼각형, 꼭짓점 색(선형)."""
    s = trimesh.load(ROOT / f"viewer/assets/{name}.glb"); V, F_, C, n = [], [], [], 0
    for node in s.graph.nodes_geometry:
        M, g = s.graph[node]; m = s.geometry[g]; im = np.asarray(m.visual.material.baseColorTexture.convert("RGB").resize((512, 512)))
        uv = m.visual.uv % 1; c = im[np.clip(((1 - uv[:, 1]) * 512).astype(int), 0, 511), np.clip((uv[:, 0] * 512).astype(int), 0, 511)] / 255
        V.append(trimesh.transform_points(m.vertices, M)); F_.append(m.faces + n); C.append(c ** 2.2); n += len(m.vertices)
    V = np.concatenate(V); V[:, 2] -= V[:, 2].min(); return V, np.concatenate(F_), np.concatenate(C)


def put(r, name, pos, yaw=0., scale=1., tilt=(0, 0), tint=1., cache={}):
    """동굴 렌더러 r에 물건 하나를 놓는다. 빼려면 r.parts.pop()."""
    if name not in cache: cache[name] = model(name)
    V, F_, C = cache[name]; R = Rotation.from_euler("ZYX", [yaw, *tilt]).as_matrix()
    r.add(V * scale @ R.T + pos, F_, np.clip(C * tint, 0, 1)); return np.asarray(pos) + R @ (np.array([V[:, 0].mean(), V[:, 1].mean(), V[:, 2].mean()]) * scale)


class Finder(nn.Module):
    """영상 (B, 3, 128, 128) -> 사람 칸 점수, 칸 안의 위치, 로그 거리: 모두 (B, ?, 32, 32)."""
    def __init__(self, w=24):
        super().__init__()
        self.e1, self.e2, self.e3, self.e4, self.e5 = block(3, w, 2), block(w, 2 * w, 2), block(2 * w, 4 * w, 2), block(4 * w, 6 * w, 2), block(6 * w, 6 * w, 2)
        self.d4, self.d3, self.d2 = block(12 * w, 4 * w), block(8 * w, 3 * w), block(5 * w, 3 * w); self.out = nn.Conv2d(3 * w, 4, 1); nn.init.constant_(self.out.bias[:1], -5.)

    def forward(self, x):
        a = self.e1(x * 2 - 1); b = self.e2(a); c = self.e3(b); d = self.e4(c); e = self.e5(d)
        up = lambda y, s: torch.cat([F.interpolate(y, scale_factor=2, mode="nearest"), s], 1)
        o = self.out(self.d2(up(self.d3(up(self.d4(up(e, d)), c)), b))); return o[:, 0], o[:, 1:3], o[:, 3] + 1.4


def decode(heat, off, logd, cams):
    """장마다 가장 사람 같은 칸 -> 확률, 몸통 좌표의 위치."""
    p = torch.sigmoid(heat).flatten(1); s, i = p.max(1); i = i.cpu().numpy(); n = np.arange(len(i)); o, ld = off.flatten(2).cpu().numpy(), logd.flatten(1).cpu().numpy()
    u = np.stack([(i % G + .5 + o[n, 0, i]) / G * 2 - 1, (i // G + .5 + o[n, 1, i]) / G * 2 - 1], -1) * HALF[cams][:, None]
    ray = np.concatenate([u, np.ones((len(i), 1))], 1); ray /= np.linalg.norm(ray, axis=1, keepdims=True)
    return s.cpu().numpy(), np.einsum("nij,nj->ni", C2B[cams], ray) * np.exp(ld[n, i])[:, None] + OFFSET[cams]


def scenes(name, n, seed, per=3):
    """사람이나 물건이 있는 장면 n개 -> 영상, 카메라 번호, (있음, u, v, 거리). 사람이 안 보이는 장면도 섞는다."""
    rng = np.random.default_rng(seed); r = cave(name); m = np.load(ROOT / "maps" / name / "mesh.npz"); V = m["vertices"].astype(float); N = vertex_normals(V, m["faces"])
    flat = np.flatnonzero(np.abs(N[:, 2]) > .75); I, K, L, done, tried = [], [], [], 0, 0
    while done < n:
        tried += 1; base = V[rng.choice(flat)]; el, az, dist = np.radians(rng.uniform(-5, 75)), rng.uniform(0, 2 * np.pi), rng.uniform(1.2, 11) * rng.uniform(.5, 1) ** .5
        eye = base + [0, 0, .4] + dist * np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
        _, d, _ = r.shot(eye, np.eye(3), 1.5)
        if np.isinf(d).mean() > .002 or d.min() < .35: continue
        R = Rotation.from_euler("ZYX", [rng.uniform(-np.pi, np.pi), *rng.normal(0, .12, 2)]).as_matrix(); _, d0, _ = r.rig(eye, R)
        if np.isinf(d0).mean() > .002 or d0.min() < .3: continue
        who = "survivor" if rng.random() < .7 else THINGS[rng.integers(1, 5)]
        c = put(r, who, base, rng.uniform(-np.pi, np.pi), rng.uniform(.88, 1.12), rng.normal(0, .15, 2), rng.uniform(.6, 1.4, 3) * rng.uniform(.7, 1.3)); extra = 0
        if rng.random() < .3: put(r, THINGS[rng.integers(1, 5)], base + [*rng.uniform(-1.5, 1.5, 2), 0], rng.uniform(-np.pi, np.pi), rng.uniform(.8, 1.3)); extra = 1
        rgb, d1, _ = r.rig(eye, R)
        if extra: r.parts.pop()
        _, dp, _ = r.rig(eye, R) if extra else (0, d1, 0); r.parts.pop()
        q = np.stack([(R.T @ (c - eye) - o) @ C for o, C in zip(OFFSET, C2B)]); seen = (np.abs(dp - d0) > .01).reshape(8, -1).sum(1); lab = np.zeros((8, 4), "f4")
        for k in range(8):
            u = q[k, :2] / max(q[k, 2], 1e-3) / HALF[k]
            if who == "survivor" and seen[k] >= 14 and q[k, 2] > .1 and np.abs(u).max() < .97: lab[k] = [1, *u, np.linalg.norm(q[k])]
            elif who == "survivor" and seen[k] > 3: lab[k, 0] = -1                          # 아주 조금 보이는 장면은 배우지도 채점하지도 않는다
        pos = np.flatnonzero(lab[:, 0] == 1); rest = np.flatnonzero(lab[:, 0] == 0); busy = rest[np.argsort(-seen[rest])[:1]] if who != "survivor" else rest[:0]
        if who == "survivor" and not len(pos): continue
        pick = np.unique(np.r_[pos, busy, rng.choice(rest, max(1, per - len(pos)), False)]); I.append(rgb[pick]); K.append(pick); L.append(lab[pick]); done += 1
    I, K, L = np.concatenate(I), np.concatenate(K), np.concatenate(L); print(f"{name}: 장면 {n}(후보 {tried}), 영상 {len(I)}장, 사람 {int((L[:, 0] == 1).sum())}장", flush=True); return I, K, L


def look(I, train):
    x = torch.as_tensor(I).to(DEV).float().permute(0, 3, 1, 2) / 255
    if train: B = len(x); x = x ** torch.empty(B, 1, 1, 1, device=DEV).uniform_(.75, 1.3) * torch.empty(B, 3, 1, 1, device=DEV).uniform_(.92, 1.08) * torch.empty(B, 1, 1, 1, device=DEV).uniform_(.6, 1.35)
    return (x + torch.randn_like(x) * .02).clamp(0, 1)


@torch.no_grad()
def test(net, I, K, L):
    net.eval(); S, P = [], []
    for k in range(0, len(I), 64): s, p = decode(*net(look(I[k:k + 64], False)), K[k:k + 64]); S.append(s); P.append(p)
    S, P = np.concatenate(S), np.concatenate(P); y = L[:, 0] == 1; near = y & (L[:, 3] < 8); no = L[:, 0] == 0
    ray = np.concatenate([L[:, 1:3] * HALF[K][:, None], np.ones((len(L), 1))], 1); ray *= (L[:, 3] / np.linalg.norm(ray, axis=1))[:, None]; T = np.einsum("nij,nj->ni", C2B[K], ray) + OFFSET[K]
    hit = S > .5; e = np.linalg.norm(P - T, axis=1); g = near & hit
    return {"8 m 안의 사람 찾음(%)": 100 * hit[near].mean(), "사람 아닌 장에서 잘못 찾음(%)": 100 * hit[no].mean(), "위치 오차 중앙(m)": float(np.median(e[g])) if g.any() else 99., "위치 오차 90%(m)": float(np.percentile(e[g], 90)) if g.any() else 99.}


if __name__ == "__main__":
    budget = float(sys.argv[1]) if len(sys.argv) > 1 else 900; torch.manual_seed(0); rng = np.random.default_rng(0)
    a, b = scenes("rescue_hard", 2600, 1), scenes("small_2", 1200, 2); I, K, L = (np.concatenate(z) for z in zip(a, b)); del a, b
    tests = {n: scenes(n, 300, 9) for n in ("rescue_easy", "medium_1")}
    net = Finder().to(DEV); print("파라미터 %.2f백만" % (sum(p.numel() for p in net.parameters()) / 1e6), flush=True); opt = torch.optim.AdamW(net.parameters(), 2e-3, weight_decay=1e-2); t0, step, log = time.time(), 0, []
    while (el := time.time() - t0) < budget:
        net.train()
        for g in opt.param_groups: g["lr"] = 2e-3 * min(1, step / 200) * (.5 + .5 * np.cos(np.pi * el / budget)) + 1e-6
        i = np.sort(rng.choice(len(I), 48, False)); x, l = look(I[i], True), torch.tensor(L[i], device=DEV)
        if rng.random() < .5: x = x.flip(-1); l = l * torch.tensor([1., -1, 1, 1], device=DEV)
        heat, off, ld = net(x); y = l[:, 0] == 1; ok = l[:, 0] >= 0; c = (l[:, 1:3] + 1) / 2 * G; yy, xx = torch.meshgrid(torch.arange(G, device=DEV) + .5, torch.arange(G, device=DEV) + .5, indexing="ij")
        dx, dy = c[:, 0, None, None] - xx, c[:, 1, None, None] - yy; rad = (1.1 / l[:, 3].clamp(min=.5) * 7).clamp(.8, 4.)[:, None, None]; T = torch.exp(-(dx ** 2 + dy ** 2) / (2 * (rad / 2) ** 2)) * y[:, None, None]
        p = torch.sigmoid(heat).clamp(1e-5, 1 - 1e-5); lh = -(T * (1 - p) ** 2 * p.log() * 3 + (1 - T) ** 4 * p ** 2 * (1 - p).log()) * ok[:, None, None]; w = T * (T > .3)
        lo = (w[:, None] * (off - torch.stack([dx, dy], 1)).abs()).sum() / (w.sum() + 1); lz = (w * (ld - l[:, 3].clamp(min=.3).log()[:, None, None]).abs()).sum() / (w.sum() + 1)
        loss = lh.sum() / (y.sum() + 4) + .3 * lo + 2 * lz; opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(net.parameters(), 1.); opt.step(); step += 1
        if step % 400 == 0:
            r = {n: test(net, *t) for n, t in tests.items()}; log.append({"step": step, **r}); torch.save(net.state_dict(), ROOT / "out/person.pt")
            print(step, "%.0f초 loss %.2f" % (el, loss.item()), {n: {k: round(float(v), 2) for k, v in x.items()} for n, x in r.items()}, flush=True)
    r = {n: {k: float(v) for k, v in test(net, *t).items()} for n, t in tests.items()}; torch.save(net.state_dict(), ROOT / "out/person.pt")
    (ROOT / "out/person.json").write_text(json.dumps({"final": r, "log": log}, ensure_ascii=False, indent=1, default=float)); print("끝", step, json.dumps(r, ensure_ascii=False))
