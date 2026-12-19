"""Way home on saved flight maps, no simulator: the flown planner (6 neighbours, metres) against a time-optimal one
(26 neighbours, seconds). Same time model scores both straightened paths.
    python docs/rebuild/tools/home_offline.py [track_w] [centre]"""
import glob, importlib.util, sys, time
from pathlib import Path
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
ROOT = Path(__file__).resolve().parents[3]; sys.path.insert(0, str(ROOT))
sp = importlib.util.spec_from_file_location("r0", ROOT / "runs/slam/snapshots/team1_r0.py")
T = importlib.util.module_from_spec(sp); sp.loader.exec_module(T)
RES, VXY, VZ = T.RES, 3.0, 1.2
TRACK_W = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3
NB13 = np.array([(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if (x, y, z) > (0, 0, 0)])


def slow(clear):      # flying slower near rock: the 2 m/s rule within 1 m, some turbulence/closing limits to 1.5 m
    return np.interp(clear * RES, [0.75, 1.0, 1.25, 1.75], [1.8, 1.6, 1.25, 1.0])


def leg(d):
    return np.maximum(np.hypot(d[..., 0], d[..., 1]) / VXY, np.abs(d[..., 2]) / VZ)


def score(path, clear, cmin):
    """Seconds: legs sampled every 0.25 m with the slowdown there, plus 0.25 s per 45 deg of turn."""
    t = 0.0
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(np.linalg.norm(b - a) / 0.25))
        q = a + (b - a) * ((np.arange(n) + 0.5) / n)[:, None]
        c = clear[tuple((T.VoxelMap.cell(q) - cmin).T)]
        t += float((leg(b - a) / n * slow(c)).sum())
    d = np.diff(path, axis=0); d = d[np.linalg.norm(d, axis=1) > 0.3]
    u = d / np.linalg.norm(d, axis=1)[:, None]
    ang = np.degrees(np.arccos(np.clip((u[:-1] * u[1:]).sum(1), -1, 1)))
    return t + 0.25 * float(ang.sum()) / 45


def new_home(L, c0, C, pos):
    m = T.VoxelMap(); m.L, m.c0 = L, c0
    cmin = T.VoxelMap.cell(np.minimum(C.min(0), pos) - 4.0)
    size = T.VoxelMap.cell(np.maximum(C.max(0), pos) + 4.0) - cmin + 1
    G = m.crop(cmin, size); occ, free = G >= T.OCC_T, G <= T.FREE_T
    clear = ndimage.distance_transform_edt(~occ).astype(np.float32)
    pas = free & (clear >= T.CLEAR_V)
    pas[[0, -1]] = pas[:, [0, -1]] = pas[:, :, [0, -1]] = False
    s, g = T.VoxelMap.cell(pos) - cmin, T.VoxelMap.cell(C[0]) - cmin
    for c in (s, g):
        for d in np.vstack([[0, 0, 0], T.NB6]):
            j = tuple(c + d)
            if not occ[j]: pas[j] = True
    flat = np.flatnonzero(pas); node = np.full(pas.size, -1, np.int64); node[flat] = np.arange(len(flat))
    track = np.ones(pas.shape, bool); track[tuple((T.VoxelMap.cell(C) - cmin).T)] = False
    dt = ndimage.distance_transform_edt(track).reshape(-1)[flat] * RES
    w = slow(clear.reshape(-1)[flat]) * (1 + TRACK_W * np.maximum(0, dt - T.TRACK_FAR_M))
    st = np.array([pas.shape[1] * pas.shape[2], pas.shape[2], 1])
    r, c, v = [], [], []
    for d in NB13:
        nb = node[flat + int(d @ st)]; ok = nb >= 0
        r.append(np.flatnonzero(ok)); c.append(nb[ok]); v.append(0.5 * (w[ok] + w[nb[ok]]) * (leg(d * RES) + 0.02 * np.linalg.norm(d) * RES))
    A = coo_matrix((np.concatenate(v), (np.concatenate(r), np.concatenate(c))), shape=(len(flat),) * 2).tocsr()
    dist, pred = dijkstra(A, directed=False, indices=int(node[np.ravel_multi_index(tuple(s), pas.shape)]), return_predecessors=True)
    k = int(node[np.ravel_multi_index(tuple(g), pas.shape)])
    if not np.isfinite(dist[k]): return None, clear, cmin
    ch = []
    while k >= 0: ch.append(k); k = pred[k]
    cells = np.array(np.unravel_index(flat[ch[::-1]], pas.shape)).T
    raw = T.VoxelMap.centre(cells + cmin); cum = np.r_[0, np.cumsum(leg(np.diff(raw, axis=0)) * slow(clear[tuple(cells[1:].T)]))]
    def ok(i, j):                       # a straight leg that is no slower than the raw path it replaces
        n = int(np.linalg.norm(raw[j] - raw[i]) / 0.25) + 2
        q = tuple((T.VoxelMap.cell(raw[i] + (raw[j] - raw[i]) * np.linspace(0, 1, n)[:, None]) - cmin).T)
        return pas[q].all() and leg(raw[j] - raw[i]) * slow(clear[q]).mean() <= cum[j] - cum[i] + 1e-6
    out, i = [pos, raw[0]], 0
    while i < len(raw) - 1:
        j, best, miss = i + 1, i + 1, 0
        while j < len(raw) and miss < 6:
            if ok(i, j): best, miss = j, 0
            else: miss += 1
            j += 1
        out.append(raw[best]); i = best
    return np.array(out), clear, cmin


def one(f):
    d = np.load(f); C = d["crumbs"]; pos = C[-1].copy(); L, c0 = d["L"], d["c0"]
    ag = T.Team1Agent(0, 1, {"base": [0, 0, 0], "target": [0, 0, 0], "max_speed_xy": 3.0, "max_speed_z": 1.5})
    ag.map.L, ag.map.c0, ag.crumbs = L, c0, list(C)
    t0 = time.time(); old = ag._global_home(pos); t1 = time.time(); new, clear, cmin = new_home(L, c0, C, pos); t2 = time.time()
    if old is None or new is None:
        return Path(f).name, None
    ln = lambda p: np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    return Path(f).name[:-8], (score(old, clear, cmin), score(new, clear, cmin), ln(old), ln(new), len(old), len(new), t1 - t0, t2 - t1)


if __name__ == "__main__":
    from multiprocessing import Pool
    F = [f for f in sorted(glob.glob(str(ROOT / "runs/slam/r*_rescue_easy_s*_map.npz"))) if "r1d_" not in f]
    F = F[:: int(sys.argv[2]) if len(sys.argv) > 2 else 1]
    R = []
    with Pool(5) as po:
        for n, r in po.imap_unordered(one, F):
            if r is None:
                print(n, "no path", flush=True); continue
            R.append(r); print(f"{n:<28} old {r[0]:6.1f} s {r[2]:6.1f} m {r[4]:3d} pts | new {r[1]:6.1f} s {r[3]:6.1f} m {r[5]:3d} pts | plan {r[6]:.1f} / {r[7]:.1f} s", flush=True)
    R = np.array(R); print(len(R), "maps, track weight", TRACK_W, "mean:", np.round(R.mean(0), 2)); print("diff s pct", np.percentile(R[:, 1] - R[:, 0], [0, 10, 50, 90, 100]).round(1))
