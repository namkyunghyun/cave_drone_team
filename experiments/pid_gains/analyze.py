"""Metrics and figures for the PID gain sweep.

    python experiments/pid_gains/analyze.py          (needs matplotlib)

Reads out/<case>_s<seed>.{json,jsonl}; writes metrics.csv and figures/*.png next to this file.
"""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
OUT, FIG = HERE / "out", HERE / "figures"
FIG.mkdir(exist_ok=True)

CASE_ORDER = ["A_P0.5", "B_P0.8", "C_P1.2", "D_PD0.1", "E_PD0.3", "F_PID"]
CASE_LABEL = {"A_P0.5": "A  P0.5", "B_P0.8": "B  P0.8 (기준)", "C_P1.2": "C  P1.2",
              "D_PD0.1": "D  P0.8 D0.1", "E_PD0.3": "E  P0.8 D0.3", "F_PID": "F  P0.8 I0.05 D0.1"}
COLORS = dict(zip(CASE_ORDER, ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]))
FAIL_NOTE = {("A_P0.5", 0): "복귀 중 1200 s 배터리 소진", ("E_PD0.3", 3): "생존자 구조 판정 못 받음",
             ("F_PID", 0): "충돌 22회, 착륙 위치가 기지 3 m 밖(추정)"}
SEED_COLOR = {0: "#257de0", 3: "#f47230"}
INK, INK2, GRID = "#1f1f1f", "#6b6b6b", "#e6e6e6"
plt.rcParams.update({
    "font.family": "Malgun Gothic", "axes.unicode_minus": False, "font.size": 10,
    "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "axes.axisbelow": True, "axes.titleweight": "bold", "axes.titlesize": 12, "axes.titlelocation": "left",
    "figure.dpi": 150, "savefig.bbox": "tight", "lines.linewidth": 1.6,
})


def load_trace(path):
    rows = [json.loads(l) for l in path.read_text().splitlines() if l.strip()]
    return {
        "t": np.array([r["t"] for r in rows]), "phase": np.array([r["phase"] for r in rows]),
        "wp": np.array([r["wp"] for r in rows]), "skips": np.array([r["skips"] for r in rows]),
        "pos": np.array([r["pos"] for r in rows]), "goal": np.array([r["goal"] for r in rows]),
        "v": np.array([r["v"] for r in rows]),
    }


def metrics(res, tr):
    m = {k: res[k] for k in ("case", "kp", "ki", "kd", "seed", "success", "lap_time_s")}
    m["rescued_at_s"] = (res["rescued_at_s"] or {}).get("0")
    m["crashed"] = bool(res["crashed"])
    m["collisions"] = res["collisions"][0]
    m["worst_hit_ms"] = res["worst_hit_ms"][0]
    m["skips"] = int(tr["skips"][-1])
    step = np.linalg.norm(np.diff(tr["pos"], axis=0), axis=1)
    dv = np.linalg.norm(np.diff(tr["v"], axis=0), axis=1)

    out = np.flatnonzero(tr["phase"] == "out")
    if len(out) > 1:
        a, b = out[0], out[-1]
        m["out_s"] = round(tr["t"][b] - tr["t"][a], 1)
        m["out_s_per_wp"] = round(m["out_s"] / max(1, tr["wp"][b] - tr["wp"][a]), 2)
        m["out_mean_speed"] = round(step[a:b].sum() / max(1e-6, m["out_s"]), 2)
        m["out_cmd_jitter"] = round(float(dv[a:b].mean()), 3)      # mean |Δv| per 0.1 s tick
    res_i = np.flatnonzero(tr["phase"] == "rescue")
    if len(res_i) > 1:
        a, b = res_i[0], res_i[-1]
        path = step[a:b].sum()
        m["rescue_s"] = round(tr["t"][b] - tr["t"][a], 1)
        m["rescue_start_dist"] = round(float(np.linalg.norm(tr["goal"][a] - tr["pos"][a])), 2)
        m["rescue_end_dist"] = round(float(np.linalg.norm(tr["goal"][b] - tr["pos"][b])), 2)
        m["rescue_path_eff"] = round(float(np.linalg.norm(tr["pos"][b] - tr["pos"][a]) / max(path, 1e-6)), 2)
    back = np.flatnonzero(tr["phase"] == "back")
    if len(back) > 1:
        m["back_s"] = round(tr["t"][back[-1]] - tr["t"][back[0]], 1)
    return m


runs = []
for jf in sorted(OUT.glob("*.json")):
    res = json.loads(jf.read_text())
    tr = load_trace(jf.with_suffix(".jsonl"))
    runs.append((res, tr, metrics(res, tr)))
runs.sort(key=lambda r: (CASE_ORDER.index(r[0]["case"]), r[0]["seed"]))
seeds = [0, 3]                       # the 6-case comparison; seeds 1, 2, 4 (case C only) are in verify_kp.py
cases = [c for c in CASE_ORDER if any(r[0]["case"] == c for r in runs)]

cols = sorted({k for _, _, m in runs for k in m}, key=lambda k: list(runs[0][2]).index(k) if k in runs[0][2] else 99)
with open(HERE / "metrics.csv", "w", newline="", encoding="utf-8") as f:
    w = csv.DictWriter(f, fieldnames=cols)
    w.writeheader()
    for _, _, m in runs:
        w.writerow(m)
for _, _, m in runs:
    print(m)


def get(case, seed, key):
    for res, _, m in runs:
        if res["case"] == case and res["seed"] == seed:
            return m.get(key)
    return None


def grouped_bars(key, title, xlabel, fname, fmt="{:.0f}", fail_note=True):
    fig, ax = plt.subplots(figsize=(8.5, 4.2))
    h = 0.36
    y = np.arange(len(cases))[::-1]
    for k, s in enumerate(seeds):
        for yi, c in zip(y, cases):
            val = get(c, s, key)
            yy = yi + (0.5 - k) * h
            ok = get(c, s, "success")
            if val is None:
                note = FAIL_NOTE.get((c, s), "기록 없음") if not ok else "기록 없음"
                ax.text(0, yy, " 실패 — " + note if not ok else " " + note, va="center", fontsize=9, color=INK2)
                continue
            ax.barh(yy, val, height=h, color=SEED_COLOR.get(s, INK2), edgecolor="white", linewidth=2,
                    hatch=None if ok or not fail_note else "//")
            ax.text(val, yy, " " + fmt.format(val) + ("" if ok or not fail_note else " 실패"),
                    va="center", fontsize=9, color=INK)
    ax.set_yticks(y, [CASE_LABEL[c] for c in cases])
    ax.grid(axis="y", visible=False)
    ax.set_xlabel(xlabel)
    ax.set_title(title)
    ax.set_xlim(0, ax.get_xlim()[1] * 1.12)
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=SEED_COLOR.get(s, INK2)) for s in seeds],
              labels=[f"시드 {s}" for s in seeds], frameon=False, loc="lower right", bbox_to_anchor=(1, -0.3), ncol=2)
    fig.savefig(FIG / fname)
    plt.close(fig)


grouped_bars("lap_time_s", "게인별 랩 타임 (짧을수록 좋음)", "랩 타임 (s)", "1_lap_time.png")
grouped_bars("rescue_s", "생존자 직접 접근에 걸린 시간 (짧을수록 좋음)", "구조 접근 단계 시간 (s)", "2_rescue_time.png",
             fail_note=False)
grouped_bars("out_cmd_jitter", "속도 명령의 출렁임 (작을수록 부드러움)", "틱당 속도 명령 변화량 평균 (m/s)", "3_jitter.png",
             fmt="{:.3f}", fail_note=False)

# Approach curve: distance to the survivor aim point after the rescue phase starts, one panel per seed
fig, axs = plt.subplots(1, len(seeds), figsize=(11, 4), sharey=True)
axs = np.atleast_1d(axs)
for ax, s in zip(axs, seeds):
    for res, tr, _ in runs:
        if res["seed"] != s:
            continue
        i = np.flatnonzero(tr["phase"] == "rescue")
        if len(i) < 2:
            continue
        d = np.linalg.norm(tr["goal"][i] - tr["pos"][i], axis=1)
        ax.plot(tr["t"][i] - tr["t"][i[0]], d, color=COLORS[res["case"]], label=CASE_LABEL[res["case"]])
    ax.axhline(1.0, color=INK2, ls="--", lw=1)
    ax.set_title(f"시드 {s}")
    ax.set_xlabel("구조 접근 시작 후 시간 (s)")
axs[0].set_ylabel("생존자 목표점까지 거리 (m)")
axs[-1].legend(frameon=False, loc="upper right", fontsize=9)
fig.suptitle("생존자 접근 곡선 (점선 = 도착 기준 1 m)", y=1.03, x=0.06, ha="left", fontweight="bold", fontsize=12)
fig.savefig(FIG / "4_rescue_approach.png")
plt.close(fig)
print("figures:", *sorted(p.name for p in FIG.glob("*.png")))
