"""Figures of the SLAM report (맥북 비행 기록, 오차 0, 같은 시드끼리).

    python report/slam/make_figures.py --extract   # runs/slam 의 csv/json -> report/slam/figures_data.json (기록이 있는 PC에서만)
    python report/slam/make_figures.py             # figures_data.json -> report/slam/figures/*.png (matplotlib 필요)

mac95 는 오차 0에서 mac89 와 비행이 같아(csv 비교) mac89 기록을, v86 은 mac84 기록을 쓴다.
v74 는 m74 기록을, 없으면 비행이 같은 v72 기록을 쓴다(비행이 다른 13472, 29070 은 m74 만).
"""
import csv
import json
import statistics as st
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNS, HERE = ROOT / "runs" / "slam", Path(__file__).resolve().parent
DATA = HERE / "figures_data.json"
CRASH = HERE / "figures_crash.json"       # v69b, seed 1: the last 4 s before the frame broke
TRACK_SEED = "61389"
VERSIONS = [("v74", ("m74", "v72")), ("v86", ("mac84",)), ("mac95", ("mac89",))]


def find(tags, seed):
    for t in tags:
        if t == "v72" and seed in ("13472", "29070"):
            continue
        p = RUNS / f"{t}_rescue_easy_s{seed}.json"
        if p.exists() and p.with_suffix(".csv").exists():
            return p


def extract():
    seeds = [p.stem.split("_s")[-1] for p in RUNS.glob("mac89_rescue_easy_s*.json") if "_e20" not in p.stem]
    runs = {}
    for s in sorted(seeds, key=int):
        files = {v: find(tags, s) for v, tags in VERSIONS}
        if not all(files.values()):
            continue
        runs[s] = {}
        for v, p in files.items():
            rows = list(csv.DictReader(open(p.with_suffix(".csv"))))
            d = json.load(open(p))
            assert d["success"], p
            ph = {}
            for r in rows:
                ph[r["phase"]] = round(ph.get(r["phase"], 0) + 0.1, 1)
            runs[s][v] = {"lap": d["lap_time_s"], "phases": ph}
            if s == TRACK_SEED:
                runs[s][v]["track"] = [[round(float(r["x"]), 1), round(float(r["y"]), 1)]
                                       for r in rows if r["phase"] in ("enter", "explore")][::5]
    DATA.write_text(json.dumps(runs))
    print(len(runs), "seeds ->", DATA)
    rows = list(csv.DictReader(open(RUNS / "v69b_viz_rescue_easy_s1.csv")))[-40:]
    CRASH.write_text(json.dumps({k: [float(r[k]) for r in rows] for k in ("t", "near_m", "vz", "vz_meas")}))


def draw():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    runs = json.loads(DATA.read_text())
    out = HERE / "figures"
    out.mkdir(exist_ok=True)
    col = {"v74": "#257de0", "v86": "#f47230", "mac95": "#00b894"}
    name = {"v74": "v74", "v86": "v86 (제출본)", "mac95": "mac95 (후보)"}
    ink, ink2, grid = "#1f1f1f", "#6b6b6b", "#e6e6e6"
    plt.rcParams.update({"font.family": ["Malgun Gothic", "Apple SD Gothic Neo", "NanumSquare"], "font.size": 11,
                         "axes.unicode_minus": False, "axes.edgecolor": grid, "text.color": ink,
                         "axes.labelcolor": ink2, "xtick.color": ink2, "ytick.color": ink,
                         "axes.spines.top": False, "axes.spines.right": False})
    n = len(runs)

    # 1. lap times: one dot a flight
    fig, ax = plt.subplots(figsize=(9, 3.6))
    for i, v in enumerate(col):
        laps = sorted(r[v]["lap"] for r in runs.values())
        ax.scatter(laps, [-i + 0.16 * ((k * 7) % 5 - 2) / 2 for k in range(n)], s=34, color=col[v], ec="white", lw=0.8, zorder=3)
        m = st.median(laps)
        ax.plot([m, m], [-i - 0.3, -i + 0.3], color=ink, lw=2, zorder=4)
        ax.text(m, -i + 0.34, f"중앙값 {m:.1f}", ha="center", va="bottom", fontsize=10)
        ax.text(laps[-1] + 1.5, -i, f"최대 {laps[-1]:.1f}", va="center", fontsize=10, color=ink2)
    ax.axvline(350, color=ink2, lw=1, ls=(0, (4, 3)))
    ax.text(350.6, 0.62, "목표 350 s", fontsize=9.5, color=ink2)
    ax.set_yticks([0, -1, -2], [name[v] for v in col])
    ax.set_ylim(-2.5, 0.85)
    ax.set_xlabel(f"랩 타임 (s), 오차 0, 같은 시드 {n}개, 맥북")
    ax.grid(axis="x", color=grid, lw=0.8)
    ax.tick_params(length=0)
    fig.savefig(out / "1_lap_by_version.png", dpi=170, bbox_inches="tight")

    # 2. where the same seed went: the west branch
    fig, ax = plt.subplots(figsize=(7.6, 7.4))
    for v in ("v86", "mac95"):
        x, y = zip(*runs[TRACK_SEED][v]["track"])
        ax.plot(x, y, color=col[v], lw=2, label=f"{name[v]}: 랩 타임 {runs[TRACK_SEED][v]['lap']:.1f} s")
    for text, xy, at in (("입구", (0, 0), (-4, -22)), ("갈림길", (121, -149), (134, -132)),
                         ("v86: 서쪽 길", (99, -180), (34, -188)), ("mac95: 수직 방", (149, -175), (160, -158))):
        ax.annotate(text, xy, at, fontsize=11, arrowprops={"arrowstyle": "-", "color": ink2, "lw": 1})
    ax.set_aspect("equal")
    ax.set_xlim(-10, 205)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(color=grid, lw=0.8)
    ax.tick_params(length=0)
    ax.legend(frameon=False, loc="lower left")
    fig.savefig(out / "2_west_branch.png", dpi=170, bbox_inches="tight")

    # 3. mean time of each phase
    phases = [("enter", "진입", "#f2a600"), ("explore", "탐색", "#257de0"), ("back", "귀환", "#f47230"), ("home", "착륙", "#00b894")]
    fig, ax = plt.subplots(figsize=(9, 2.9))
    for i, v in enumerate(col):
        left = 0.0
        for key, lab, c in phases:
            w = st.mean(r[v]["phases"].get(key, 0) for r in runs.values())
            ax.barh(-i, w, left=left, height=0.52, color=c, ec="white", lw=2, label=lab if i == 0 else None)
            if w > 20:
                ax.text(left + w / 2, -i, f"{w:.1f}", ha="center", va="center", color="white" if key == "explore" else ink)
            left += w
        ax.text(left + 2, -i, f"{left:.1f} s", va="center")
    ax.set_yticks([0, -1, -2], [name[v] for v in col])
    ax.set_xlabel(f"런당 평균 시간 (s), 오차 0, 같은 시드 {n}개, 맥북")
    ax.set_xlim(0, 345)
    ax.tick_params(length=0)
    ax.legend(frameon=False, ncol=4, loc="lower left", bbox_to_anchor=(0, 1.0))
    fig.savefig(out / "3_phase_time.png", dpi=170, bbox_inches="tight")
    # 4. the crash against the unseen ceiling: rock closing in, climb running away
    c = json.loads(CRASH.read_text())
    fig, (a, b) = plt.subplots(2, 1, figsize=(9, 5), sharex=True, gridspec_kw={"hspace": 0.35})
    a.plot(c["t"], c["near_m"], color="#257de0", lw=2)
    a.set_title("가장 가까운 바위까지 거리 (m)", loc="left", fontsize=11)
    a.set_ylim(0, 3)
    b.plot(c["t"], c["vz"], color="#6b6b6b", lw=2, label="명령한 상승 속도")
    b.plot(c["t"], c["vz_meas"], color="#f47230", lw=2, label="측정한 상승 속도")
    b.set_title("상승 속도 (m/s)", loc="left", fontsize=11)
    b.set_xlabel("비행 시각 (s)")
    b.legend(frameon=False, loc="lower left")
    for q in (a, b):
        q.axvline(126.3, color=ink, lw=1, ls=(0, (4, 3)))
        q.grid(axis="y", color=grid, lw=0.8)
        q.tick_params(length=0)
    a.text(126.27, 2.75, "충돌 2.02 m/s, 기체 파손", ha="right", fontsize=10)
    fig.savefig(out / "4_ceiling_crash.png", dpi=170, bbox_inches="tight")
    for v in col:
        L = [r[v]["lap"] for r in runs.values()]
        print(v, n, "mean", round(st.mean(L), 1), "med", round(st.median(L), 1), "max", max(L), ">350", sum(x > 350 for x in L),
              {k: round(st.mean(r[v]["phases"].get(k, 0) for r in runs.values()), 1) for k, _, _ in phases})


if "--extract" in sys.argv:
    extract()
else:
    draw()
