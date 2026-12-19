"""r2 (rebuild branch): paths by flying time, not grid metres (on top of r0 = mac89).

Both searches used a 6-neighbour grid: a diagonal costs as much as going round its two sides, so ways that differ by
tens of metres in the air tie, and climbs cost no more than level flight. Now 26 neighbours, and an edge costs the
time it takes: max(across / 3, up / T_VZ) x a slowdown near rock (the zones in _limit: 2 m/s within 1 m, the closing
limit to 1.2 m). A leg is straightened only if that is no slower than the path it replaces.
    python runs/slam/patches/r2_time_optimal.py in.py out.py home|win|both
home: the whole-map way back. win: the window's search (exploring, and the head of the way back); its costs stay in
metres (time x 3 x WIN_G) for the frontier score.
No safety rule is touched.
"""
import re
import sys

src = open(sys.argv[1], encoding="utf-8").read()
mode = sys.argv[3]


def rep(old, new):
    global src
    assert src.count(old) == 1, (src.count(old), old)
    src = src.replace(old, new)


def cut(start, end, new):
    """Replace from start up to (not including) end."""
    global src
    assert src.count(start) == 1 and src.count(end) == 1, (start, end)
    i, j = src.index(start), src.index(end)
    assert i < j
    src = src[:i] + new + src[j:]


rep("""

# ============================================================================ planning window
""", '''

# ============================================================================ time-optimal paths
T_VXY, T_VZ = 3.0, 1.2    # m/s across and up/down: what a path costs is the time it takes
SLOW_M, SLOW_X = (0.75, 1.0, 1.25, 1.75), (1.8, 1.6, 1.25, 1.0)   # ... x this with rock that near (see _limit)
WIN_G = 1.25              # window costs in metres = time x T_VXY x this (keeps the balance with the frontier score)
NB13 = np.array([(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if (x, y, z) > (0, 0, 0)])


def slowdown(clear):
    return np.interp(np.asarray(clear) * RES, SLOW_M, SLOW_X)


def leg_time(d):
    d = np.asarray(d, float)
    return np.maximum(np.hypot(d[..., 0], d[..., 1]) / T_VXY, np.abs(d[..., 2]) / T_VZ)


def time_search(pas, weight, start):
    """Times from voxel `start` over the passable voxels (26 neighbours, weight = slowdown per voxel), and parents;
    both flat arrays over the grid (inf / -1: not reached). The rim of pas must be False."""
    shape = pas.shape
    flat = np.flatnonzero(pas)
    node = np.full(pas.size, -1, np.int64)
    node[flat] = np.arange(len(flat))
    w = weight.reshape(-1)[flat]
    strides = np.array([shape[1] * shape[2], shape[2], 1])
    rows, cols, cost = [], [], []
    for d in NB13:
        nb = node[flat + int(d @ strides)]
        ok = np.flatnonzero(nb >= 0)
        step = float(leg_time(d * RES)) + 0.02 * RES * float(np.linalg.norm(d))   # (the length breaks ties)
        rows.append(ok); cols.append(nb[ok]); cost.append(0.5 * (w[ok] + w[nb[ok]]) * step)
    G = coo_matrix((np.concatenate(cost), (np.concatenate(rows), np.concatenate(cols))),
                   shape=(len(flat), len(flat))).tocsr()
    s = int(node[int(np.ravel_multi_index(tuple(start), shape))])
    dist, pred = cs_dijkstra(G, directed=False, indices=s, return_predecessors=True)
    g, par = np.full(pas.size, np.inf), np.full(pas.size, -1, np.int64)
    g[flat] = dist
    has = pred >= 0
    par[flat[has]] = flat[pred[has]]
    return g, par


def chain(par, v, shape):
    out = []
    while v >= 0:
        out.append(v)
        v = int(par[v])
    return np.array(np.unravel_index(np.array(out[::-1]), shape)).T


def straighten(cells, cmin, pas, clear):
    """Drop points of a grid path while the straight leg stays passable and is no slower than what it replaces."""
    raw = VoxelMap.centre(cells + cmin)
    if len(raw) < 3:
        return raw
    cum = np.r_[0.0, np.cumsum(leg_time(np.diff(raw, axis=0)) * slowdown(clear[tuple(cells[1:].T)]))]

    def ok(i, j):
        n = int(np.linalg.norm(raw[j] - raw[i]) / (RES * 0.5)) + 2
        q = tuple((VoxelMap.cell(raw[i] + (raw[j] - raw[i]) * np.linspace(0, 1, n)[:, None]) - cmin).T)
        return bool(np.all(pas[q])) and leg_time(raw[j] - raw[i]) * slowdown(clear[q]).mean() <= cum[j] - cum[i] + 1e-6
    out, i = [raw[0]], 0
    while i < len(raw) - 1:
        j, best, miss = i + 2, i + 1, 0
        while j < len(raw) and miss < SMOOTH_LOOK:
            if ok(i, j):
                best, miss = j, 0
            else:
                miss += 1
            j += 1
        out.append(raw[best])
        i = best
    return np.array(out)


# ============================================================================ planning window
''')

if mode in ("home", "both"):
    cut("        flat = np.flatnonzero(pas.reshape(-1))\n", "    def _follow_home(self, pos, win=None):", '''        track = np.ones(tuple(size), bool)
        track[tuple((VoxelMap.cell(C) - cmin).T)] = False
        off = ndimage.distance_transform_edt(track) * RES
        if not pas[tuple(s)]:
            return None
        g, par = time_search(pas, slowdown(clear) * (1.0 + TRACK_W * np.maximum(0.0, off - TRACK_FAR_M)), s)
        # goal: the first breadcrumb, else the earliest breadcrumb the search reached
        for c in C:
            j = idx(c)
            if np.all(j >= 0) and np.all(j < size):
                v = int(np.ravel_multi_index(tuple(j), size))
                if np.isfinite(g[v]):
                    return np.vstack([pos, straighten(chain(par, v, size), cmin, pas, clear)])
        return None

''')
if mode in ("win", "both"):
    cut("        strides = np.array([shape[1] * shape[2], shape[2], 1])\n        offs =", "    def path_to(self, idx):", '''        pas = pas.reshape(shape)
        pas[[0, -1], :, :] = pas[:, [0, -1], :] = pas[:, :, [0, -1]] = False
        pas[tuple(s)] = True                 # (also from a voxel the map calls rock: we are there)
        self.pas_s = pas
        g, self.par = time_search(pas, slowdown(self.clear), s)
        self.g, self.st = (g * T_VXY * WIN_G).reshape(shape), st

''')
    rep("""        cost = (1.0 + CENTRE_W / np.maximum(self.clear, 1.0)).reshape(-1) * RES   # a little toward the middle
        tcost = cost * np.where(self.clear < TIGHT_CLEAR_V, TIGHT_X, 1.0).reshape(-1)   # the time it takes there
""", "")
    rep("        self.par_t = None\n", "")
    rep("        win.timed = abs(self.terr - 20.0) < 0.01   # paths kept off rock only with the 20 m target error (v79b, tested)\n", "")
    cut("    def path_to(self, idx):", "# ============================================================================ agent\n", '''    def path_to(self, idx):
        """The straightened path to voxel idx."""
        return straighten(chain(self.par, int(np.ravel_multi_index(tuple(idx), self.size)), self.size),
                          self.cmin, self.pas_s, self.clear)


''')
    old, src = src, re.sub(r"win\.smooth\((win\.path_to\((?:[a-z_]+|idx\[j\])\))\)", r"\1", src)
    assert old.count("win.smooth(") == 5 and "win.smooth(" not in src
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
