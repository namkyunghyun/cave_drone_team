"""Report figures for agents/team1_pid.py (rescue_easy, lidar lite, seeds 0-4).

    python report/pid/make_figures.py

Inputs : report/pid/results_seeds.csv, runs/pid_log_seed{N}.csv, agents/team1_pid_route.json
Outputs: report/pid/figures/*.png
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "report" / "pid" / "figures"
OUT.mkdir(parents=True, exist_ok=True)

# Palette (categorical slots in fixed order) and recessive inks
BLUE, ORANGE, AQUA, YELLOW, MAGENTA = "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"
SEED_COLORS = [BLUE, ORANGE, AQUA, YELLOW, MAGENTA]
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
PHASES = [("out", "출발"), ("rescue", "구조 접근"), ("back", "귀환"), ("home", "GPS 착륙")]
PHASE_BG = {"out": "#ffffff", "rescue": "#f3f3f3", "back": "#ffffff", "home": "#f3f3f3"}

plt.rcParams.update({
    "font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10,
    "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
    "axes.titleweight": "bold", "axes.titlesize": 12, "axes.titlelocation": "left",
    "figure.dpi": 150, "savefig.bbox": "tight", "lines.linewidth": 1.6,
})


def load_log(seed):
    rows = list(csv.DictReader(open(ROOT / "runs" / f"pid_log_seed{seed}.csv")))
    t = np.array([float(r["t"]) for r in rows])
    ph = np.array([r["phase"] for r in rows])
    e = np.array([[float(r["ex"]), float(r["ey"]), float(r["ez"])] for r in rows])
    v = np.array([[float(r["vx"]), float(r["vy"]), float(r["vz"])] for r in rows])
    wall = np.array([float(r["wall_m"]) for r in rows])
    skips = np.array([int(r["skips"]) for r in rows])
    return dict(t=t, phase=ph, err=np.linalg.norm(e, axis=1), speed=np.linalg.norm(v[:, :2], axis=1),
                wall=wall, skips=skips)


def smooth(x, n=10):
    """1 s moving average (10 ticks)."""
    return np.convolve(x, np.ones(n) / n, mode="same")


def phase_spans(log):
    spans, start = [], 0
    for k in range(1, len(log["t"]) + 1):
        if k == len(log["t"]) or log["phase"][k] != log["phase"][start]:
            spans.append((log["phase"][start], log["t"][start], log["t"][k - 1]))
            start = k
    return spans


def shade(ax, log, label=False):
    names = dict(PHASES)
    for ph, a, b in phase_spans(log):
        ax.axvspan(a, b, color=PHASE_BG[ph], zorder=0, lw=0)
        if label:
            ax.text((a + b) / 2, 1.02, names[ph], transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=9, color=INK2)


results = list(csv.DictReader(open(ROOT / "report" / "pid" / "results_seeds.csv")))
seeds = [int(r["seed"]) for r in results]
logs = {s: load_log(s) for s in seeds}

# 1) Lap time per seed: time to the survivor + time home ------------------------------------
fig, ax = plt.subplots(figsize=(8, 3.6))
y = np.arange(len(seeds))[::-1]
for yi, r in zip(y, results):
    lap, res = float(r["lap_time_s"]), float(r["rescued_at_s"])
    ax.barh(yi, res, height=0.55, color=BLUE, edgecolor="white", linewidth=2)
    ax.barh(yi, lap - res, left=res, height=0.55, color=ORANGE, edgecolor="white", linewidth=2)
    ax.text(lap + 8, yi, f"{lap:.0f} s", va="center", color=INK, fontsize=10)
ax.axvline(447, color=INK2, ls="--", lw=1)
ax.text(452, y[-1] - 0.45, "키보드 녹화 447 s", color=INK2, fontsize=9, ha="left", va="center")
ax.set_yticks(y, [f"시드 {s}" for s in seeds])
ax.set_xlabel("시간 (s)")
ax.set_xlim(0, 960)
ax.set_ylim(y[-1] - 0.75, y[0] + 0.5)
ax.grid(axis="y", visible=False)
ax.set_title("시드별 랩 타임: 5/5 성공, 추락 0")
ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=BLUE), plt.Rectangle((0, 0), 1, 1, color=ORANGE)],
          labels=["출발 → 생존자 구조", "구조 → 기지 착륙"], loc="lower right", frameon=False, ncol=2,
          bbox_to_anchor=(1, -0.38))
fig.savefig(OUT / "1_lap_time_by_seed.png")
plt.close(fig)

# 2) One flight in detail (seed 0): error, speed, wall distance -------------------------------
L = logs[0]
fig, axs = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
for ax in axs:
    shade(ax, L)
shade(axs[0], L, label=True)
axs[0].plot(L["t"], L["err"], color=BLUE)
axs[0].axhline(1.5, color=INK2, ls="--", lw=1)
axs[0].text(L["t"][-1], 1.5, " 통과 기준 1.5 m", va="center", fontsize=9, color=INK2)
axs[0].set_ylabel("목표까지 오차 (m)")
axs[0].set_title("시드 0 비행 상세: PID 오차, 속도 명령, 벽까지 거리", pad=22)
axs[1].plot(L["t"], smooth(L["speed"]), color=BLUE)
axs[1].set_ylabel("수평 속도 명령\n(m/s, 1초 평균)")
axs[2].plot(L["t"], smooth(np.minimum(L["wall"], 5)), color=BLUE)
axs[2].axhline(1.0, color=INK2, ls="--", lw=1)
axs[2].text(L["t"][-1], 1.0, " 밀어내기 시작 1.0 m", va="center", fontsize=9, color=INK2)
axs[2].set_ylabel("가장 가까운 벽\n(m, 1초 평균)")
axs[2].set_xlabel("시뮬레이션 시간 (s)")
axs[2].set_xlim(0, L["t"][-1])
fig.align_ylabels(axs)
fig.savefig(OUT / "2_seed0_detail.png")
plt.close(fig)

# 3) Error over time for every seed (small multiples); stuck = tall spikes, x = skipped wp ---
fig, axs = plt.subplots(len(seeds), 1, figsize=(10, 8.5), sharex=True, sharey=True)
tmax = max(L["t"][-1] for L in logs.values())
for ax, s, c in zip(axs, seeds, SEED_COLORS):
    L = logs[s]
    shade(ax, L, label=(s == seeds[0]))
    ax.plot(L["t"], L["err"], color=c, lw=1.2)
    k = np.flatnonzero(np.diff(L["skips"]) > 0) + 1
    if len(k):
        ax.plot(L["t"][k], np.full(len(k), 5.6), "x", color=INK, ms=6, mew=1.5)
    lap = float(results[seeds.index(s)]["lap_time_s"])
    ax.text(1.01, 0.5, f"시드 {s}\n{lap:.0f} s\n건너뜀 {L['skips'][-1]}",
            transform=ax.transAxes, ha="left", va="center", fontsize=9, color=INK)
    ax.set_ylim(0, 6.2)
    ax.set_yticks([0, 3, 6])
axs[0].set_title("시드별 목표 오차 (뾰족하게 솟은 곳 = 벽에 막힘, × = 경유점 건너뜀)", pad=22)
axs[len(seeds) // 2].set_ylabel("목표까지 오차 (m)")
axs[-1].set_xlabel("시뮬레이션 시간 (s)")
axs[-1].set_xlim(0, tmax)
fig.savefig(OUT / "3_error_all_seeds.png")
plt.close(fig)

# 4) Time spent per phase, per seed ------------------------------------------------------------
fig, ax = plt.subplots(figsize=(8, 3.6))
cols = [BLUE, AQUA, ORANGE, YELLOW]
for yi, s in zip(y, seeds):
    left = 0.0
    for (ph, _), c in zip(PHASES, cols):
        dur = sum(b - a + 0.1 for p, a, b in phase_spans(logs[s]) if p == ph)
        ax.barh(yi, dur, left=left, height=0.55, color=c, edgecolor="white", linewidth=2)
        left += dur
ax.set_yticks(y, [f"시드 {s}" for s in seeds])
ax.set_xlabel("시간 (s)")
ax.grid(axis="y", visible=False)
ax.set_title("단계별 소요 시간")
ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=c) for c in cols], labels=[n for _, n in PHASES],
          loc="lower right", frameon=False, ncol=4, bbox_to_anchor=(1, -0.38))
fig.savefig(OUT / "4_phase_time_by_seed.png")
plt.close(fig)

# 5) Recorded route, top view -------------------------------------------------------------------
route = json.loads((ROOT / "agents" / "team1_pid_route.json").read_text())
w = np.array(route["waypoints"])
sw = route["survivor_waypoint"]
fig, ax = plt.subplots(figsize=(6.5, 7))
ax.plot(w[: sw + 1, 0], w[: sw + 1, 1], color=BLUE, label="가는 길")
ax.plot(w[sw:, 0], w[sw:, 1], color=ORANGE, label="오는 길 (녹화, 실제 귀환엔 미사용)")
ax.plot(*w[0, :2], "o", color=INK, ms=9, mec="white", mew=2)
ax.annotate("기지", w[0, :2], xytext=(8, -4), textcoords="offset points", color=INK)
ax.plot(*w[sw, :2], "D", color=INK, ms=9, mec="white", mew=2)
ax.annotate("생존자 발견 지점", w[sw, :2], xytext=(8, -4), textcoords="offset points", color=INK)
ax.set_aspect("equal")
ax.set_xlabel("x (m)")
ax.set_ylabel("y (m)")
ax.set_title(f"키보드로 녹화한 경로 (위에서 본 모습, 경유점 {len(w)}개)")
ax.legend(frameon=False, loc="lower left")
fig.savefig(OUT / "5_recorded_route.png")
plt.close(fig)

print("written:", *sorted(p.name for p in OUT.glob("*.png")))
