"""Error-20 search, offline as in search_offline.py: the flown greedy rule against planning the whole order.
    python docs/rebuild/tools/search_order.py <trials> <workers> [first trial]
order: cover the unseen floor with up to K places (largest first), then the visiting order with the least expected time
to the survivor (sum of unseen cells x arrival time, exact over subsets); fly to the first, plan again."""
import sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).parent))
import search_offline as O


def order(D0, D, w, look):
    """First stop of the order with the least sum of w x arrival time. D0: s to each, D: s between them."""
    n = len(w); full = (1 << n) - 1; best = {}
    tot = float(w.sum())
    # cost counts every second by the weight not yet visited
    cur = {(1 << i, i): ((D0[i] + look) * tot, i) for i in range(n)}
    left = np.array([sum(w[i] for i in range(n) if not m >> i & 1) for m in range(full + 1)])
    for _ in range(n - 1):
        nx = {}
        for (m, i), (c, f) in cur.items():
            for j in range(n):
                if m >> j & 1: continue
                cc = c + (D[i, j] + look) * left[m]; k = (m | 1 << j, j)
                if k not in nx or cc < nx[k][0]: nx[k] = (cc, f)
        cur = nx
    return min(cur.values())[1]


def given_up(W, S, k):
    """Places to leave out: within 3 m of where we have stayed about 4 s already (the agent's skips)."""
    T = np.array(S["track"]); n = cKDTree(T).query_ball_point(T[-1:], 1.0, return_length=True)[0]
    S.setdefault("skips", [])
    if n >= 14: S["skips"].append(T[-1])
    return k[cKDTree(np.array(S["skips"])).query(W.rc[k])[0] > 3.0] if S["skips"] else k


def greedy(W, S, g, par, pos, t0=4.0, keep=1.0):
    un = S["cells"][~S["seen"]]
    if len(un) == 0: return None
    tt = g[tuple(W.reach.T)]; k = given_up(W, S, np.flatnonzero(np.isfinite(tt) & (W.rh <= 3.0) & W.sub))
    if not len(k): return None
    gain = cKDTree(un).query_ball_point(W.rc[k], 4.5, return_length=True).astype(float)
    return k[np.argmax(gain / (tt[k] + t0))] if gain.max() > 0 else None


def make_order(K, look, stretch=1.3, keep=0.0):
    def pol(W, S, g, par, pos):
        un = S["cells"][~S["seen"]]
        if len(un) == 0: return None
        tt = g[tuple(W.reach.T)]
        k = given_up(W, S, np.flatnonzero(np.isfinite(tt) & (W.rh <= 3.0) & W.sub))
        if not len(k): return None
        cov = cKDTree(W.rc[k]).query_ball_point(un, 4.5)          # places that see each cell
        gain = np.bincount(np.concatenate([np.asarray(c, int) for c in cov]) if len(cov) else [], minlength=len(k)).astype(float)
        if gain.max() <= 0: return None
        alive = np.ones(len(un), bool); pick, w = [], []
        near = tt[k]
        for _ in range(K):
            if gain.max() < 1: break
            j = int(np.argmax(np.where(gain >= 1, gain - 0.5 * near, -np.inf)))   # (among equals the nearer one)
            pick.append(j); w.append(gain[j])
            for u in np.flatnonzero(alive):
                if j in covs(cov, u):
                    alive[u] = False; gain[np.asarray(cov[u], int)] -= 1
        P = W.rc[k[pick]]; D = np.linalg.norm(P[:, None] - P[None], axis=2) * stretch / O.V
        D0 = near[pick].copy()
        if keep and S.get("goal") is not None:               # on our way to one of them: that one counts as nearer
            q = np.linalg.norm(P - S["goal"], axis=1); j = int(np.argmin(q))
            if q[j] < 2.5: D0[j] = max(0.0, D0[j] - keep)
        j = pick[order(D0, D, np.array(w), look)]; S["goal"] = W.rc[k[j]]
        return k[j]
    return pol


def covs(cov, u, memo={}):
    return cov[u] if len(cov[u]) < 8 else set(cov[u])


def make_min(t0, gmin):
    r = O.make_rate(t0)
    def pol(W, S, g, par, pos):
        """The flown rule, places with fewer than gmin unseen cells left for the end."""
        un = S["cells"][~S["seen"]]
        if len(un) == 0: return None
        tt = g[tuple(W.reach.T)]; k = np.flatnonzero(np.isfinite(tt) & (W.rh <= 3.0) & W.sub)
        gain = cKDTree(un).query_ball_point(W.rc[k], 4.5, return_length=True).astype(float)
        if gain.max() <= 0: return None
        sc = gain / (tt[k] + t0) * np.where(gain >= gmin, 1.0, 1e-3)
        return k[np.argmax(sc)]
    return pol


POL = {"now": greedy, "order 7": make_order(7, 1.0), "order keep": make_order(7, 1.0, keep=2.0), "order 5": make_order(5, 2.0, keep=2.0)}


def job(a):
    i, name = a
    W = O.World(O.MAPS[i % len(O.MAPS)]); W.sub = np.all(W.reach % 2 == 0, axis=1)
    rng = np.random.default_rng(i); surv = W.floor[rng.integers(len(W.floor))]
    u = rng.normal(size=3); tgt = surv + u / np.linalg.norm(u) * O.TERR * rng.random() ** (1 / 3)
    return i, name, O.fly(W, POL[name], surv, tgt)


if __name__ == "__main__":
    from multiprocessing import Pool
    n, nw, f = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 5000
    R = {k: np.full(n, np.nan) for k in POL}
    with Pool(nw) as po:
        for c, (i, k, t) in enumerate(po.imap_unordered(job, [(f + i, k) for i in range(n) for k in POL])):
            R[k][i - f] = t
    for k, v in R.items():
        d = v - R["now"]
        print(f"{k:<10} mean {v.mean():6.1f} med {np.median(v):6.1f} p90 {np.percentile(v, 90):6.1f} max {v.max():6.1f} vs now {d.mean():+6.1f} +- {d.std(ddof=1) / n ** .5:.1f} not found {int((v >= 200).sum())}", flush=True)
