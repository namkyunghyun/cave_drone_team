"""KP 1.2 (case C) against the committed KP 0.8 on seeds 0-4.

    python experiments/pid_gains/verify_kp.py          (needs matplotlib)

Baseline seeds 1, 2, 4 are the committed team1_pid results (report/results_seeds.csv in the main repo);
seeds 0 and 3 were re-run here as case B and matched them exactly.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
BASE = {0: (635.5, 4, 1), 1: (641.0, 4, 1), 2: (633.3, 5, 3), 3: (877.4, 11, 16), 4: (647.8, 2, 3)}  # lap, hits, skips
NOTE = {1: "실패: 복귀 중 배터리 소진", 4: "실패: 기지 밖 착륙"}
SEEDS = sorted(BASE)

c = {}
for s in SEEDS:
    r = json.loads((HERE / "out" / f"C_P1.2_s{s}.json").read_text())
    tr = [json.loads(l) for l in (HERE / "out" / f"C_P1.2_s{s}.jsonl").read_text().splitlines() if l.strip()]
    c[s] = (r["lap_time_s"] if r["success"] else None, r["collisions"][0], tr[-1]["skips"])

print("seed  KP0.8 lap/hits/skips   KP1.2 lap/hits/skips")
for s in SEEDS:
    print(s, BASE[s], c[s])

plt.rcParams.update({"font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                     "grid.color": "#e6e6e6", "axes.axisbelow": True, "axes.titleweight": "bold",
                     "axes.titlelocation": "left", "figure.dpi": 150, "savefig.bbox": "tight"})
fig, ax = plt.subplots(figsize=(8.5, 4))
x, h = np.arange(len(SEEDS)), 0.38
for k, (name, col, vals) in enumerate([("KP 0.8 (현재)", "#257de0", {s: BASE[s][0] for s in SEEDS}),
                                       ("KP 1.2", "#f47230", {s: c[s][0] for s in SEEDS})]):
    for xi, s in zip(x, SEEDS):
        xx = xi + (k - 0.5) * h
        v = vals[s]
        if v is None:
            ax.text(xx, 20, NOTE[s], rotation=90, ha="center", va="bottom", fontsize=9, color="#6b6b6b")
            continue
        ax.bar(xx, v, width=h, color=col, edgecolor="white", linewidth=2, label=name if xi == 0 else None)
        ax.text(xx, v + 10, f"{v:.0f}", ha="center", fontsize=9)
ax.axhline(500, color="#6b6b6b", ls="--", lw=1, label="목표 500 s")
ax.set_xticks(x, [f"시드 {s}" for s in SEEDS])
ax.grid(axis="x", visible=False)
ax.set_ylabel("랩 타임 (s)")
ax.set_ylim(0, 1000)
ax.set_title("KP 1.2 검증: 시드 0–4 랩 타임 (막대 없음 = 실패)")
ax.legend(frameon=False, loc="upper left", ncol=3)
fig.savefig(HERE / "figures" / "5_kp_verify.png")
print("figures/5_kp_verify.png")
