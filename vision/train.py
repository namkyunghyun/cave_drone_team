"""python vision/train.py [초] [이어할 파일 단계 지난초]: rescue_hard, small_2에서 배우고 rescue_easy, medium_1(처음 보는 동굴)로 시험한다."""
import json, sys, time
from pathlib import Path
import numpy as np, torch, torch.nn.functional as F
from scipy.spatial.transform import Rotation
sys.path.insert(0, str(Path(__file__).parent))
from cameras import ROOT, SIZE, cave
from net import Net, occupancy_label
DEV = "mps" if torch.backends.mps.is_available() else "cpu"


def sample(name, n, seed):
    """동굴 안 아무 곳에서 찍은 묶음 n개. 밖(허공이 보이는 곳)과 벽에 너무 붙은 곳은 버린다."""
    rng = np.random.default_rng(seed); r = cave(name); V = np.load(ROOT / "maps" / name / "mesh.npz")["vertices"]
    I, D, O, P, tried = [], [], [], [], 0
    while len(I) < n:
        tried += 1
        u = rng.normal(size=3); p = V[rng.integers(len(V))] + u / np.linalg.norm(u) * rng.uniform(0.7, 4)
        R = Rotation.from_euler("ZYX", [rng.uniform(-np.pi, np.pi), *rng.normal(0, 0.12, 2)]).as_matrix()
        _, d, _ = r.shot(p, np.eye(3), 1.5)                       # 싼 확인 먼저
        if np.isinf(d).mean() > .002 or d.min() < .35: continue
        rgb, d, _ = r.rig(p, R)
        if np.isinf(d).mean() > .002 or d.min() < .3: continue
        d = np.minimum(d, 60); h = 1 / (1 / d).reshape(8, SIZE // 2, 2, SIZE // 2, 2).mean((2, 4))
        I.append(rgb); D.append(h.astype("f2")); O.append(occupancy_label(d)); P.append(p)
    print(f"{name}: {n}묶음, 후보 {tried}개", flush=True)
    return np.stack(I), np.stack(D), np.stack(O), np.array(P)


def to_input(rgb, train=False, g=None):
    """카메라가 겪는 일: 노출 차이(묶음마다), 픽셀 잡음."""
    x = torch.as_tensor(rgb).to(DEV).float().permute(0, 1, 4, 2, 3) / 255
    if train:
        B = len(x); x = x ** torch.empty(B, 1, 1, 1, 1, device=DEV).uniform_(.75, 1.3) * torch.empty(B, 1, 1, 1, 1, device=DEV).uniform_(.6, 1.35)
        x = x * torch.empty(B, 8, 1, 1, 1, device=DEV).uniform_(.93, 1.07)
    return (x + torch.randn_like(x) * .02).clamp(0, 1)


@torch.no_grad()
def evaluate(net, I, D, O, bs=8):
    net.eval(); e, e0, hit, acc = [], [], np.zeros(4), []
    med = np.median(D[:, :6])
    for k in range(0, len(I), bs):
        ld, oc = net(to_input(I[k:k + bs])); d = ld.exp().cpu().numpy(); t = D[k:k + bs].astype("f4"); m = t < 20
        r = np.abs(d - t) / t; e.append(r[m]); e0.append((np.abs(med - t) / t)[m]); acc.append((np.maximum(d / t, t / d) < 1.25)[m])
        p = oc.cpu().numpy() > 0; o = O[k:k + bs]; hit += [(p & (o == 1)).sum(), (p & (o == 0)).sum(), (~p & (o == 1)).sum(), (~p & (o == 0)).sum()]
    e, tp, fp, fn = np.concatenate(e), *hit[:3]
    return {"거리 오차 중앙(%)": 100 * np.median(e), "25% 안(%)": 100 * np.concatenate(acc).mean(), "중앙값만 찍으면(%)": 100 * np.median(np.concatenate(e0)),
            "칸 IoU": tp / (tp + fp + fn), "바위 찾음": tp / (tp + fn), "바위라 한 것 중 맞음": tp / (tp + fp)}


if __name__ == "__main__":
    budget = float(sys.argv[1]) if len(sys.argv) > 1 else 1200; torch.manual_seed(0); rng = np.random.default_rng(0)
    a, b = sample("rescue_hard", 2600, 1), sample("small_2", 500, 2)
    I, D, O = (np.concatenate([x, y]) for x, y in zip(a[:3], b[:3])); del a, b
    tests = {n: sample(n, 120, 9)[:3] for n in ("rescue_easy", "medium_1")}
    net = Net().to(DEV); print("파라미터 %.2f백만" % (sum(p.numel() for p in net.parameters()) / 1e6), flush=True)
    opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-2); t0 = time.time(); step, log = 0, []; BS = 8
    if len(sys.argv) > 2:                                         # 이어하기. 저장 파일에 opt가 없으면(옛 파일) 무게만 읽고 학습률을 다시 천천히 올린다
        c = torch.load(sys.argv[2], map_location=DEV)
        if "opt" in c: net.load_state_dict(c["net"]); opt.load_state_dict(c["opt"]); step, el, log = c["step"], c["el"], c["log"]
        else: net.load_state_dict(c); step, el = int(sys.argv[3]), float(sys.argv[4])
        t0 -= el; rng = np.random.default_rng(step); torch.manual_seed(step); print("이어서: %d단계, %.0f초부터" % (step, el), {n: {k: round(float(v), 2) for k, v in evaluate(net, *x).items()} for n, x in tests.items()}, flush=True)
    first = step
    while (el := time.time() - t0) < budget:
        net.train(); q = el / budget; lr = 1e-3 * min(1, (step - first) / 200) * (0.5 + 0.5 * np.cos(np.pi * q)) + 1e-6
        for gr in opt.param_groups: gr["lr"] = lr
        i = np.sort(rng.choice(len(I), BS, replace=False)); t = torch.as_tensor(D[i].astype("f4")).to(DEV); o = torch.as_tensor(O[i]).to(DEV).float()
        ld, oc = net(to_input(I[i], True)); lt = t.clamp(.2, 40).log(); diff = ld - lt
        gx = (diff[..., 1:] - diff[..., :-1]).abs().mean() + (diff[..., 1:, :] - diff[..., :-1, :]).abs().mean()
        w = (o >= 0).float() * (1 + 2 * (o == 1).float()); lo = (F.binary_cross_entropy_with_logits(oc, o.clamp(min=0), reduction="none") * w).sum() / w.sum()
        loss = diff.abs().mean() + .5 * gx + .5 * lo
        opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0); opt.step(); step += 1
        if step % 400 == 0:
            r = {n: evaluate(net, *x) for n, x in tests.items()}; log.append({"step": step, "s": el, "loss": loss.item(), **r})
            print(step, "%.0fs loss %.3f" % (el, loss.item()), {n: {k: round(float(v), 2) for k, v in x.items()} for n, x in r.items()}, flush=True)
            torch.save(net.state_dict(), ROOT / "out/net.pt")
            torch.save({"net": net.state_dict(), "opt": opt.state_dict(), "step": step, "el": el, "log": log}, ROOT / "out/resume.pt")
    r = {n: {k: float(v) for k, v in evaluate(net, *x).items()} for n, x in tests.items()}
    torch.save(net.state_dict(), ROOT / "out/net.pt"); (ROOT / "out/train.json").write_text(json.dumps({"final": r, "log": log}, ensure_ascii=False, indent=1, default=float))
    print("끝", step, json.dumps(r, ensure_ascii=False))
