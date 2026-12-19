"""Error-20 search policies on saved flight maps, no simulator: random survivors on the floor, random given targets.
    python docs/rebuild/tools/search_offline.py <trials>
Prior: the given target is uniform in the 20 m ball round the survivor (the guide: "at most"). Kinematic drone, 2.3 m/s
along the window path, detector 6 m / +-60 deg with line of sight on the map, heading spinning at 1.2 rad/s.
Reported: seconds from reaching the ball (or the hall) to the first detection."""
import importlib.util, sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
ROOT = Path(__file__).resolve().parents[3]; sys.path.insert(0, str(ROOT))
sp = importlib.util.spec_from_file_location("r2c", ROOT / "runs/slam/snapshots/team1_r2c.py")
T = importlib.util.module_from_spec(sp); sp.loader.exec_module(T)
RES, V, DT, TERR = T.RES, 2.3, 0.3, 20.0
START = np.array([147.0, -193.5, 23.0])           # every flight enters this hall here (end of the climb)
MAPS = ["r0_rescue_easy_s86301_e20", "r0_rescue_easy_s33449_e20"]


class World:
    def __init__(s, name):
        d = np.load(ROOT / f"runs/slam/{name}_map.npz")
        lo = T.VoxelMap.cell([120, -262, 14]); hi = T.VoxelMap.cell([178, -188, 36])
        m = T.VoxelMap(); m.L, m.c0 = d["L"], d["c0"]
        s.cmin, size = lo, hi - lo + 1
        L = m.crop(lo, size); s.occ, free = L >= T.OCC_T, L <= T.FREE_T
        s.clear = T.ndimage.distance_transform_edt(~s.occ); s.pas = free & (s.clear >= T.CLEAR_V)
        s.pas[[0, -1]] = s.pas[:, [0, -1]] = s.pas[:, :, [0, -1]] = False
        zi = np.arange(size[2])[None, None]; last = np.maximum.accumulate(np.where(s.occ, zi, -1), axis=2)
        s.hf = np.where(last >= 0, (zi - last) * RES, 99.0)
        s.size = size; s.w = T.slowdown(s.clear)
        st = np.argwhere(s.pas); k = cKDTree(T.VoxelMap.centre(st + lo)).query(START)[1]; s.st = st[k]
        g, _ = T.time_search(s.pas, s.w, s.st); g = g.reshape(tuple(size)); s.g0 = g
        s.reach = np.argwhere(np.isfinite(g)); s.rc = T.VoxelMap.centre(s.reach + lo); s.rh = s.hf[tuple(s.reach.T)]
        fl = s.rh <= 1.5                                          # where a survivor can lie: on the floor below these
        s.floor = s.rc[fl] - np.c_[np.zeros(fl.sum()), np.zeros(fl.sum()), s.rh[fl] - 0.5]
        s.floor = s.floor[s.floor[:, 1] < -197]

    def los(s, a, B):
        n = 14; t = (np.arange(1, n) / n)[None, :, None]
        q = a + (B[:, None, :] - a) * t
        q = np.clip(T.VoxelMap.cell(q) - s.cmin, 0, s.size - 1)
        return ~s.occ[tuple(q.reshape(-1, 3).T)].reshape(len(B), -1)[:, :-1].any(1)


def sees(W, p, yaw, B, r=6.0, deg=60.0):
    d = B - p; n = np.linalg.norm(d, axis=1) + 1e-9
    ang = np.abs((np.arctan2(d[:, 1], d[:, 0]) - yaw + np.pi) % (2 * np.pi) - np.pi)
    ok = (n < r) & (ang < np.radians(deg)) & (np.abs(d[:, 2]) < n * np.sin(np.radians(deg)))
    if ok.any(): ok[np.flatnonzero(ok)] = W.los(p, B[ok])
    return ok


def pol_now(W, S, g, par, pos):
    """The flown rule: places > 4 m off our track, then places the detector has not faced; cost + distance to target."""
    c, h = W.rc, W.rh
    gg = g[tuple(W.reach.T)] * 3 * T.WIN_G
    ball = (np.linalg.norm(c - S["tgt"], axis=1) <= TERR) & (h <= 1.5) & np.isfinite(gg)
    if not ball.any(): return None
    o = ball.copy(); o[ball] = cKDTree(np.array(S["track"])).query(c[ball])[0] > 4.0
    if not o.any():
        o = ball.copy(); o[ball] = S["cov"].query(c[ball])[0] > 0.1 if S["cov"] is not None else True
    if not o.any(): return None
    k = np.flatnonzero(o); return k[np.argmin(gg[k] + np.linalg.norm(c[k] - S["tgt"], axis=1))]


def make_rate(t0, power=1.0, pull=0.0):
    def pol(W, S, g, par, pos):
        """Unseen floor within the detector's reach of a place, per second to get there and look."""
        un = S["cells"][~S["seen"]]
        if len(un) == 0: return None
        tt = g[tuple(W.reach.T)]
        k = np.flatnonzero(np.isfinite(tt) & (W.rh <= 3.0) & W.sub)
        gain = cKDTree(un).query_ball_point(W.rc[k], 4.5, return_length=True).astype(float)
        sc = gain ** power / (tt[k] + t0) * np.exp(-pull * np.linalg.norm(W.rc[k] - S["tgt"], axis=1) / TERR)
        return k[np.argmax(sc)] if gain.max() > 0 else None
    return pol


def fly(W, pol, surv, tgt, hold=2.0):
    fl = W.floor; cells = fl[np.linalg.norm(fl - tgt, axis=1) <= TERR]
    S = {"tgt": tgt, "track": [START], "cov": None, "cells": cells, "seen": np.zeros(len(cells), bool)}
    pos, yaw, t, vox = T.VoxelMap.centre(W.st + W.cmin), -np.pi / 2, 0.0, W.st
    while t < 200:
        g, par = T.time_search(W.pas, W.w, vox); g = g.reshape(tuple(W.size))
        k = pol(W, S, g, par, pos)
        if k is None: return 200.0
        path = T.straighten(T.chain(par, int(np.ravel_multi_index(tuple(W.reach[k]), W.size)), W.size), W.cmin, W.pas, W.clear)
        seg = np.linalg.norm(np.diff(path, axis=0), axis=1); cum = np.r_[0, np.cumsum(seg)]; s0 = 0.0; t1 = t
        while True:
            t += DT; s0 += V * DT
            pos = np.array([np.interp(min(s0, cum[-1]), cum, path[:, i]) for i in range(3)])
            inb = np.linalg.norm(pos - tgt) < TERR
            if inb: yaw += 1.2 * DT
            elif len(path) > 1:
                d = path[-1] - pos; yaw = np.arctan2(d[1], d[0]) if np.hypot(d[0], d[1]) > 0.5 else yaw
            if sees(W, pos, yaw, surv[None])[0]: return t
            if len(cells): S["seen"] |= sees(W, pos, yaw, cells, 5.0, 50.0)
            S["track"].append(pos)
            if s0 >= cum[-1] - 0.5 or t - t1 >= hold: break
        S["cov"] = cKDTree(cells[~S["seen"]]) if (~S["seen"]).any() else None
        if S["cov"] is not None:                # (pol_now's stage two: distance to an unseen cell ~ 0)
            un = S["cov"]; S["cov"] = type("Q", (), {"query": staticmethod(lambda c, un=un: (np.where(un.query(c)[0] < 1.0, 1.0, 0.0), None))})
        vox = T.VoxelMap.cell(pos) - W.cmin
        if not W.pas[tuple(vox)]:
            vox = W.reach[cKDTree(W.rc).query(pos)[1]]
    return 200.0


POL = {"now": pol_now, "rate t0=2": make_rate(2.0), "rate t0=4": make_rate(4.0),
       "rate t0=8": make_rate(8.0), "rate t0=4 pull1": make_rate(4.0, 1.0, 1.0)}


def job(a):
    i, name = a
    W = World(MAPS[i % len(MAPS)]); W.sub = np.all(W.reach % 2 == 0, axis=1)
    rng = np.random.default_rng(i); surv = W.floor[rng.integers(len(W.floor))]
    u = rng.normal(size=3); tgt = surv + u / np.linalg.norm(u) * TERR * rng.random() ** (1 / 3)
    return i, name, fly(W, POL[name], surv, tgt)


if __name__ == "__main__":
    from multiprocessing import Pool
    n = int(sys.argv[1]); R = {k: np.full(n, np.nan) for k in POL}
    with Pool(int(sys.argv[2]) if len(sys.argv) > 2 else 2) as po:
        for c, (i, k, t) in enumerate(po.imap_unordered(job, [(i, k) for i in range(n) for k in POL])):
            R[k][i] = t
            if c % 60 == 59: print(c + 1, flush=True)
    for k, v in R.items():
        d = v - R["now"]
        print(f"{k:<18} mean {v.mean():6.1f}  med {np.median(v):6.1f}  p90 {np.percentile(v, 90):6.1f}  max {v.max():6.1f}  vs now {d.mean():+6.1f}  not found {int((v >= 200).sum())}")
