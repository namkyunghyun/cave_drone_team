"""날아간 기록(fly_camera가 남긴 npz)의 같은 장면으로 위치 계산 방식만 바꿔 비교한다.
자이로와 아래 거리 센서는 기록에 없어 실제 자세에서 흉내 낸다(치우침 0.02도/초, 잡음 2%). 실제 위치는 화면을 그릴 때와 채점에만 쓴다.
  python vision/replay.py data/비행.npz 시작 끝 방식 ...   방식: 이름:속성=값,속성=값 (Nav 또는 VO의 속성)"""
import ast, csv, sys
from vo import *
n = Path(sys.argv[1]).stem; f = np.load(sys.argv[1]); T = f["t"]; C = list(csv.DictReader(open(ROOT / f"out/{n}.csv"))); lens = cave("rescue_easy")
net = Net().to(DEV); net.load_state_dict(torch.load(ROOT / "out/net.pt", map_location=DEV)); net.eval(); torch.manual_seed(0); rg = np.random.default_rng(5)
ks = np.flatnonzero((T >= float(sys.argv[2])) & (T < float(sys.argv[3]))); G = f["true_pos"][ks]; yt = np.unwrap(np.arctan2(f["true_R"][ks, 1, 0], f["true_R"][ks, 0, 0])); fr = []
cv = {round(float(c["t"]), 1): np.array([float(c["vx"]), float(c["vy"]), float(c["vz"])]) for c in C}
for j, k in enumerate(ks):
    rgb, td, _ = lens.rig(f["true_pos"][k], f["true_R"][k]); im = np.clip(rgb + np.random.default_rng(int(k)).normal(0, 2, rgb.shape), 0, 255).astype("u1")
    with torch.no_grad(): d = net(f32(im).permute(0, 3, 1, 2)[None] / 255)[0][0].exp().cpu().numpy()
    dy = (yt[j] - yt[j - 1] if j else 0) + .1 * np.radians(.02) + rg.normal(0, 1e-4); ro, pi = f["rpy"][k, :2]
    fr.append((im, d, ro, pi, np.array([0, 0, dy * np.cos(pi) / np.cos(ro)]), float(np.median(td[7, 62:66, 62:66])) * (1 + rg.normal(0, .02)), cv.get(round(float(T[k]) - .1, 1), np.zeros(3))))
base = {(c, a): getattr(c, a) for c in (Nav, VO, Memory) for a in dir(c) if a.isupper()}
for v in sys.argv[4:]:
    name, _, kw = v.partition(":")
    for (c, a), x in base.items(): setattr(c, a, x)
    for q in filter(None, kw.split(",")):
        a, x = q.split("="); c = next(c for c in (Nav, VO, Memory) if (c, a) in base); setattr(c, a, ast.literal_eval(x))
    nav = Nav(G[0], yt[0], G[0][2]); nav.log = []; P, Y, dE = [], [], []
    for j, k in enumerate(ks):
        im, d, ro, pi, g, dn, cmd = fr[j]
        with torch.no_grad(): p, y = nav.step(T[k], im, d, ro, pi, g, dn, G[j][2], None, cmd)
        P.append(p); Y.append(y)
    e = np.linalg.norm(np.array(P) - G, axis=1); q = np.degrees(np.array(Y) - yt); s = [int(x) for x in np.linspace(0, len(ks) - 1, 10)]
    big = [(round(float(T[ks[j]]), 1), round(float(q[j] - q[j - 1]), 1)) for j in range(1, len(q)) if abs(q[j] - q[j - 1]) > .8]
    print(f"{n} {name}: 위치 오차 끝 {e[-1]:.1f} 최대 {e.max():.1f} m | 방향 최대 {np.abs(q).max():.1f}도 " + " ".join(f"{q[i]:+.1f}" for i in s) + f" | 길 잃음 {nav.vo.lost}, 기억 {nav.mem.used}, 거름 {sum(not x[4] for x in nav.log)} | 튐 {big[:8]} | 큰 보정 {[(round(x[0],1),x[1],round(x[2],1)) for x in nav.log if abs(x[2])>1.5][:8]}", flush=True)
