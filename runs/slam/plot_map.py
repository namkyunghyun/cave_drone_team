"""Top view of the agent's own map: python runs/slam/plot_map.py <tag>  (default python, matplotlib)"""
import csv, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

tag = sys.argv[1]
d = np.load(f"runs/slam/{tag}_map.npz")
L, c0 = d["L"], d["c0"]
occ = L >= 8
cnt = occ.sum(2)                                     # rock voxels per column
ext = [c0[0] * 0.5, (c0[0] + L.shape[0]) * 0.5, c0[1] * 0.5, (c0[1] + L.shape[1]) * 0.5]
rows = list(csv.DictReader(open(f"runs/slam/{tag}.csv")))
xy = np.array([[float(r["x"]), float(r["y"])] for r in rows])
ph = np.array([r["phase"] for r in rows])
plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10})
fig, ax = plt.subplots(figsize=(9, 9))
ax.imshow(np.where(cnt.T > 0, 1, np.nan), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=1.6, interpolation="nearest")
for p, col, lab in (("enter", "#6b6b6b", "입구"), ("explore", "#257de0", "탐색"), ("back", "#f47230", "귀환"), ("home", "#008a17", "착륙")):
    m = ph == p
    if m.any():
        ax.plot(xy[m, 0], xy[m, 1], ".", ms=1.5, color=col, label=lab)
mem = d["mem"]
if len(mem):
    ax.plot(mem[:, 0], mem[:, 1], "x", ms=3, color="#f2a600", alpha=0.6, label="남은 프런티어")
ax.plot(0, 0, "s", color="k", label="기지")
ax.plot(150.0, -237.28, "*", ms=14, color="#ee7fac", label="생존자 좌표 (info)")
ax.set_aspect("equal"); ax.set_xlabel("x (m, odom)"); ax.set_ylabel("y (m, odom)")
ax.set_title(f"{tag}: 에이전트가 만든 지도 (위에서 본 모습, 회색 = 바위 복셀)", loc="left", fontweight="bold")
from matplotlib.lines import Line2D
hs = [Line2D([], [], ls="", marker=m, color=c, ms=7, label=l) for m, c, l in
      (("o", "#6b6b6b", "입구"), ("o", "#257de0", "탐색"), ("o", "#f47230", "귀환"), ("o", "#008a17", "착륙"),
       ("x", "#f2a600", "남은 프런티어"), ("s", "k", "기지"), ("*", "#ee7fac", "생존자 좌표 (info)"))]
ax.legend(handles=hs, loc="upper right", frameon=False)
fig.savefig(f"runs/slam/{tag}_map.png", dpi=130, bbox_inches="tight")
print(f"runs/slam/{tag}_map.png")
