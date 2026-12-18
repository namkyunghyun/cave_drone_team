"""v79b: paths in the planning window keep off rock; where to go is still chosen as in v74 (on top of v74).

v79 made voxels near rock cost TIGHT_X more in the window's Dijkstra. That cost also scored the frontiers and the
search places, so narrow places ranked last: w79 seed 4 error 20 never went into the low narrow pocket the survivor
lies in and failed (600 s). Now the window runs Dijkstra twice: the v74 cost gives g (every score, reachability) and
its parents; a second run with the time cost (TIGHT_X under TIGHT_CLEAR_V) gives the parents the paths follow,
used only when its chain reaches us.
    python runs/slam/patches/v79b_time_path_only.py in.py out.py   (in = v74)
"""
import sys

src = open(sys.argv[1], encoding="utf-8").read()


def rep(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new)


rep("SMOOTH_CLEAR_V = 2.0 ", "TIGHT_CLEAR_V, TIGHT_X = 3.0, 1.8   # paths: clearance (voxels) below which we fly slowly (rock within ~1.2 m) costs x\n"
    "SMOOTH_CLEAR_V = 2.0 ")
rep("""        cost = (1.0 + CENTRE_W / np.maximum(self.clear, 1.0)).reshape(-1) * RES   # a little toward the middle
        g = np.full(n, np.inf)
        par = np.full(n, -1, np.int64)
        s = self.index(start_p)
        if s is None:
            self.g, self.par = g.reshape(shape), par
            return""", """        cost = (1.0 + CENTRE_W / np.maximum(self.clear, 1.0)).reshape(-1) * RES   # a little toward the middle
        tcost = cost * np.where(self.clear < TIGHT_CLEAR_V, TIGHT_X, 1.0).reshape(-1)   # the time it takes there
        s = self.index(start_p)
        self.par_t = None
        if s is None:
            self.g, self.par = np.full(n, np.inf).reshape(shape), np.full(n, -1, np.int64)
            return""")
rep("""        strides = np.array([shape[1] * shape[2], shape[2], 1])
        offs = [int(d @ strides) for d in NB6]
        g[st] = 0.0
        heap = [(0.0, st)]
        k = 0
        while heap and k < budget:
            d0, u = heapq.heappop(heap)
            if d0 > g[u]:
                continue
            k += 1
            for o in offs:
                v = u + o
                if pas[v]:
                    nd = d0 + cost[v]
                    if nd < g[v]:
                        g[v] = nd
                        par[v] = u
                        heapq.heappush(heap, (nd, v))
        self.g, self.par = g.reshape(shape), par""", """        strides = np.array([shape[1] * shape[2], shape[2], 1])
        offs = [int(d @ strides) for d in NB6]

        def run(cost):
            g = np.full(n, np.inf)
            par = np.full(n, -1, np.int64)
            g[st] = 0.0
            heap = [(0.0, st)]
            k = 0
            while heap and k < budget:
                d0, u = heapq.heappop(heap)
                if d0 > g[u]:
                    continue
                k += 1
                for o in offs:
                    v = u + o
                    if pas[v]:
                        nd = d0 + cost[v]
                        if nd < g[v]:
                            g[v] = nd
                            par[v] = u
                            heapq.heappush(heap, (nd, v))
            return g, par
        g, par = run(cost)
        self.g, self.par = g.reshape(shape), par
        self.st, self.par_t = st, run(tcost)[1]""")
rep("""    def path_to(self, idx):
        shape = self.size
        v = int(np.ravel_multi_index(tuple(idx), shape))
        out = []
        while v >= 0:
            out.append(np.unravel_index(v, shape))
            v = int(self.par[v])
        return self.centres(np.array(out[::-1]))""", """    def path_to(self, idx):
        shape = self.size
        v0 = int(np.ravel_multi_index(tuple(idx), shape))
        for par in ([self.par_t] if self.par_t is not None else []) + [self.par]:
            v, out = v0, []
            while v >= 0 and len(out) <= len(par):
                out.append(v)
                v = int(par[v])
            if out[-1] == getattr(self, "st", out[-1]) or par is self.par:   # the time chain reaches us, else v74's
                break
        return self.centres(np.array(np.unravel_index(np.array(out[::-1]), shape)).T)""")
open(sys.argv[2], "w", encoding="utf-8", newline="\n").write(src)
