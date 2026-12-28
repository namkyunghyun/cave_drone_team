"""기록한 센서 값으로 위치 계산만 시험한다: python vision/bench_vo.py data/sensors_...npz 시작초 끝초"""
import sys, time
from vo import *
f = np.load(sys.argv[1]); t0, t1 = float(sys.argv[2]), float(sys.argv[3]); lens = cave(next(m for m in ("rescue_easy", "rescue_hard", "small_2", "medium_1") if m in sys.argv[1]))
net = Net().to(DEV); net.load_state_dict(torch.load(ROOT / "out/net.pt", map_location=DEV)); net.eval(); torch.manual_seed(0); T = f["t"]; ks = np.flatnonzero((T >= t0) & (T < t1)); fr = []
for k in ks:
    rgb, _, _ = lens.rig(f["true_pos"][k], f["true_R"][k]); n = np.clip(rgb + np.random.default_rng(int(k)).normal(0, 2, rgb.shape), 0, 255).astype("u1")
    with torch.no_grad(): fr.append((n, net(f32(n).permute(0, 3, 1, 2)[None] / 255)[0][0].exp().cpu().numpy()))
G = f["true_pos"][ks]; L = np.linalg.norm(np.diff(G, axis=0), axis=1).sum(); yt = np.unwrap(np.arctan2(f["true_R"][ks, 1, 0], f["true_R"][ks, 0, 0]))
g = f["gyro"][ks]; r, p = f["rpy"][ks, 0], f["rpy"][ks, 1]; dy = (g[:, 1] * np.sin(r) + g[:, 2] * np.cos(r)) / np.cos(p); dy[0] = 0
e = np.degrees(yt[0] + np.cumsum(dy) - yt); print(f"{sys.argv[1]} 간 거리 {L:.0f} m, 자이로만 쌓으면 방향 오차 {e[-1]:.1f}도", flush=True)
for name, key, sk in [x.split(",") for x in sys.argv[4:]] or (("기준 1.4 m", 1.4, .15),):
    w0 = time.time(); VO.KEY = float(key); Nav.S_KEY = np.radians(float(sk)); nav = Nav(G[0], yt[0], f["baro"][ks[0]]); P, Y = [], []
    for j, k in enumerate(ks):
        with torch.no_grad(): q, y = nav.step(T[k], *fr[j], r[j], p[j], g[j] if j else np.zeros(3), f["down"][k], f["baro"][k], f["gps"][k])
        P.append(q); Y.append(y)
    d = np.linalg.norm(np.array(P) - G, axis=1); q = np.degrees(np.array(Y) - yt); m = [int(x) for x in np.linspace(0, len(ks) - 1, 5)[1:]]
    print(f"  {name}: 위치 오차 " + " ".join(f"{T[ks[i]]:.0f}초 {d[i]:.1f}m" for i in m) + f" 최대 {d.max():.1f}m | 방향 " + " ".join(f"{q[i]:+.1f}" for i in m) + f"도 | 치우침 추정 {np.degrees(nav.x[1]):+.2f}도/초 (정답 {-e[-1] / (T[ks[-1]] - T[ks[0]]):+.2f}) | 한 장 {1000 * (time.time() - w0) / len(ks):.0f} ms, 기억 {nav.mem.used}", flush=True)
