"""README(최종 보고서)의 그래프 2개와 시드별 결과표를 runs/slam의 기록에서 다시 만든다.

    python report/make_readme_assets.py      # matplotlib 필요

결과표는 README.md의 '결과표 시작/끝' 표시 사이에 써넣는다. 같은 시드의 기록이 여럿이면 뒤 버전, PC 기록을 먼저 쓴다.
"""
import json, re, statistics as st
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[1]; RUNS = ROOT / "runs/slam"; FIG = Path(__file__).resolve().parent / "figures"
BLUE, ORANGE, INK, DIM, GRID, PALE = "#257de0", "#f47230", "#1f1f1f", "#6b6b6b", "#e6e6e6", "#a9b4c0"
# 시드 0-4, 오차 0의 성공한 비행 중앙값. 출처: docs/slam_개발기록/README.md의 버전별 표, report/pid/중간보고서.md
HISTORY = [("PID (녹화 경로)", 641.0), ("v1 첫 SLAM (4/5 성공)", 886.8), ("v6 처음 5/5 성공", 517.0), ("v26 가짜 반사 제거 뒤", 338.3),
           ("v45 스캔 매칭", 314.3), ("v74 충돌별 속도 제한", 306.1), ("r32 시간 최단 경로 (최종)", 284.3)]


FONT = [f for f in ("Malgun Gothic", "Apple SD Gothic Neo", "AppleGothic", "NanumGothic") if f in {x.name for x in font_manager.fontManager.ttflist}]


def load():
    out = {}
    files = [(p, "PC") for t in ("r30", "r31", "r32") for p in RUNS.glob(f"{t}_rescue_easy_s*.json")]
    files += [(p, "서버") for p in (RUNS / "actions/rest").glob("r32_rescue_easy_s*.json")]
    for p, where in files:
        m = re.fullmatch(r"(r3[012])_rescue_easy_s(\d+)(_e20)?\.json", p.name)
        key = m and (int(m[2]), 20 if m[3] else 0)
        if not m or (where == "서버" and key in out):
            continue
        d = json.loads(p.read_text(encoding="utf-8"))
        out[key] = dict(ok=d["success"], lap=d["lap_time_s"], res=d["rescued_at_s"]["0"], hit=d["worst_hit_ms"][0], n=d["collisions"][0], ver=m[1], where=where)
    return out


def clean(ax):
    ax.spines[["top", "right"]].set_visible(False); ax.spines[["left", "bottom"]].set_color(GRID); ax.tick_params(length=0, colors=DIM)


def figures(R):
    plt.rcParams.update({"font.family": FONT, "font.size": 11, "axes.unicode_minus": False, "text.color": INK, "axes.labelcolor": DIM})
    fig, ax = plt.subplots(figsize=(9, 4), dpi=130)
    names, vals = zip(*HISTORY); y = range(len(vals))[::-1]
    ax.barh(y, vals, height=.6, color=[BLUE if i == len(vals) - 1 else PALE for i in range(len(vals))])
    for yi, v in zip(y, vals):
        ax.text(v + 8, yi, f"{v:.1f} s", va="center")
    ax.set_yticks(list(y), names, color=INK); ax.set_xlabel("랩 타임 중앙값 (s), 시드 0–4, 오차 0"); ax.set_xlim(0, 980); clean(ax)
    fig.tight_layout(); fig.savefig(FIG / "evolution.png"); plt.close(fig)
    fig, axes = plt.subplots(2, 1, figsize=(9, 5), dpi=130, sharex=True)
    for ax, e, c in zip(axes, (0, 20), (BLUE, ORANGE)):
        L = [r["lap"] for k, r in R.items() if k[1] == e]; med = st.median(L)
        ax.hist(L, bins=range(270, 385, 5), color=c, rwidth=.9)
        ax.axvline(med, color=INK, lw=1.2, ls="--"); top = ax.get_ylim()[1] * 1.15; ax.set_ylim(0, top)
        ax.text(med + 1.5, top * .98, f"중앙값 {med:.1f} s", va="top"); ax.set_ylabel("비행 수"); clean(ax)
        ax.set_title(f"좌표 오차 {e} m · {len(L)}회 모두 성공 · 최대 {max(L):.1f} s", loc="left", fontsize=11, color=INK)
    axes[1].set_xlabel("랩 타임 (s), 5초 간격"); fig.tight_layout(); fig.savefig(FIG / "distribution.png"); plt.close(fig)


def table(R):
    out = []
    for e in (0, 20):
        K = sorted(k for k in R if k[1] == e)
        out += ["<details>", f"<summary><b>좌표 오차 {e} m: {len(K)}회 전체 결과 (펼치기)</b></summary>", "",
                "| 시드 | 결과 | 랩 타임 (s) | 구조 시각 (s) | 충돌 횟수 | 가장 센 충돌 (m/s) | 버전 | 실행한 곳 |", "|---:|---|---:|---:|---:|---:|---|---|"]
        out += [f"| {k[0]} | {'성공' if r['ok'] else '실패'} | {r['lap']:.1f} | {r['res']:.1f} | {r['n']} | {r['hit']:.2f} | {r['ver']} | {r['where']} |" for k in K for r in [R[k]]]
        out += ["", "</details>", ""]
    return "\n".join(out)


if __name__ == "__main__":
    R = load(); figures(R)
    p = ROOT / "README.md"; s = p.read_text(encoding="utf-8"); a, b = "<!-- 결과표 시작 -->", "<!-- 결과표 끝 -->"
    p.write_text(s[:s.index(a) + len(a)] + "\n\n" + table(R) + "\n" + s[s.index(b):], encoding="utf-8", newline="\n")
    print(len(R), "회 비행")
