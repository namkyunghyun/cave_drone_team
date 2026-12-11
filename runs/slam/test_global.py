"""Offline check of Team1Agent._global_home on a saved map (no simulator)."""
import sys, time
import numpy as np
import agents.team1 as T
tag = sys.argv[1]
d = np.load(f"runs/slam/{tag}_map.npz")
a = object.__new__(T.Team1Agent)
a.map = T.VoxelMap(); a.map.L, a.map.c0 = d["L"], d["c0"]
a.crumbs = list(d["crumbs"])
pos = a.crumbs[-1].copy()
w0 = time.perf_counter()
P = a._global_home(pos)
ms = (time.perf_counter() - w0) * 1000
L = np.linalg.norm(np.diff(P, axis=0), axis=1)
C = np.array(a.crumbs); track = np.linalg.norm(np.diff(C, axis=0), axis=1).sum()
print(f"{tag}: {ms:.0f} ms, {len(P)} points, length {L.sum():.0f} m (outbound track {track:.0f} m), "
      f"climb {np.clip(np.diff(P[:,2]),0,None).sum():.0f} m, end {np.round(P[-1],1)}")
ang = [np.degrees(np.arccos(np.clip((P[k]-P[k-1])@(P[k+1]-P[k])/max(L[k-1]*L[k],1e-9),-1,1))) for k in range(1,len(P)-1)]
print("  legs > 5 m:", int((L > 5).sum()), " mean leg", round(float(L.mean()), 2), "m, bends > 45 deg:", int(np.sum(np.array(ang) > 45)))
np.save(f"runs/slam/{tag}_hpath.npy", P)
