"""보고서 4장의 그림과 시드별 결과표를 runs/slam의 기록에서 다시 만든다.

    python report/slam/make_figures.py      # matplotlib 필요

결과 숫자: 윈도우 json(r30, r31, r32, 같은 시드가 여럿이면 뒤 버전). 그림 2, 3, 4의 0.1초 기록은 figures_data.json에 들어 있다
(맥북에서 같은 코드와 시드로 난 csv에서 뽑음. csv는 커서 저장소에 없다: --extract로 다시 뽑는다).
"""
import csv, json, re, statistics as st, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
HERE = Path(__file__).resolve().parent; RUNS = HERE.parents[1] / "runs/slam"; DATA = HERE / "figures_data.json"
BLUE, ORANGE, GREEN, INK, DIM, GRID = "#257de0", "#f47230", "#00966f", "#1f1f1f", "#6b6b6b", "#e6e6e6"


def load(*tags):
    out = {}
    for tag in tags:
        for p in RUNS.glob(f"{tag}_rescue_easy_s*.json"):
            if m := re.fullmatch(rf"{tag}_rescue_easy_s(\d+)(_e20)?\.json", p.name):
                d = json.loads(p.read_text(encoding="utf-8"))
                out[int(m[1]), 20 if m[2] else 0] = {"ok": d["success"], "lap": d["lap_time_s"], "res": (d["rescued_at_s"] or {}).get("0"), "hit": max(d["worst_hit_ms"]), "tag": tag}
    return out


def extract():
    rows = lambda n: list(csv.DictReader(open(RUNS / n)))
    a = rows("mr32_rescue_easy_s40308.csv"); m = np.load(RUNS / "mr32_rescue_easy_s40308_map.npz"); L, c0 = m["L"], m["c0"]
    T = [[float(r["x"]), float(r["y"]), r["phase"]] for r in a[::5]]; P = np.array([t[:2] for t in T])
    lo = np.maximum(np.floor((P.min(0) - 12) / .5).astype(int) - c0[:2], 0); hi = np.minimum(np.floor((P.max(0) + 12) / .5).astype(int) - c0[:2], L.shape[:2])
    Q = L[lo[0]:hi[0], lo[1]:hi[1]]; img = np.where((Q <= -3).any(2), 2, np.where((Q >= 8).any(2), 1, 0))
    b = [r for r in rows("mr32_rescue_easy_s12853.csv") if 132 <= float(r["t"]) <= 135.5]
    old = json.loads(DATA.read_text()) if DATA.exists() else {}
    DATA.write_text(json.dumps({"track": T, "map": ["".join(map(str, r)) for r in img], "x0": float((lo[0] + c0[0]) * .5), "y0": float((lo[1] + c0[1]) * .5),
                                "s12853": {k: [float(r[k]) for r in b] for k in ("t", "near_m", "vx", "vy", "z")}, "v69b": old.get("v69b")}))


def style():
    plt.rcParams.update({"font.family": ["Malgun Gothic", "Apple SD Gothic Neo", "AppleGothic", "NanumGothic"], "font.size": 11, "axes.unicode_minus": False, "axes.edgecolor": GRID, "text.color": INK,
                         "axes.labelcolor": DIM, "xtick.color": DIM, "ytick.color": INK, "axes.spines.top": False, "axes.spines.right": False, "xtick.major.size": 0, "ytick.major.size": 0})


def save(fig, name):
    (HERE / "figures").mkdir(exist_ok=True); fig.savefig(HERE / "figures" / name, dpi=170, bbox_inches="tight"); plt.close(fig)


def figures(r):
    style(); D = json.loads(DATA.read_text())
    old = load("w95b", "w96"); fig, ax = plt.subplots(1, 2, figsize=(10, 3.2), sharex=True)
    for a, e in zip(ax, (0, 20)):
        ks = [k for k in r if k in old and k[1] == e and old[k]["ok"]]
        for y, (S, c, n) in enumerate(((r, BLUE, "r32"), (old, ORANGE, "v96"))):
            L = sorted(S[k]["lap"] for k in ks); m = st.mean(L)
            a.scatter(L, [y + .13 * ((i * 7) % 5 - 2) / 2 for i in range(len(L))], s=24, color=c, ec="white", lw=.6, zorder=3); a.plot([m, m], [y - .27, y + .27], color=INK, lw=2, zorder=4)
            a.text(m, y + .31, f"평균 {m:.1f}", ha="center", fontsize=10)
        a.set_yticks([0, 1], ["r32", "v96"]); a.set_ylim(-.5, 1.6); a.set_title(f"좌표 오차 {e} m, 같은 시드 {len(ks)}개", loc="left", fontsize=11); a.set_xlabel("랩 타임 (s)"); a.grid(axis="x", color=GRID, lw=.8); a.set_axisbelow(True)
    save(fig, "1_랩타임_v96_r32.png")

    im = np.array([[int(c) for c in s] for s in D["map"]]).T; col = np.array([[226, 226, 226], [95, 102, 115], [255, 255, 255]], "u1")[im]
    fig, ax = plt.subplots(figsize=(6.6, 7)); x0, y0 = D["x0"], D["y0"]; ax.imshow(col, origin="lower", extent=[x0, x0 + im.shape[1] * .5, y0, y0 + im.shape[0] * .5], interpolation="nearest")
    for ph, c, n in ((("enter", "explore"), ORANGE, "가는 길"), (("back", "home"), BLUE, "오는 길")): ax.plot(*zip(*[t[:2] for t in D["track"] if t[2] in ph]), color=c, lw=1.8, label=n)
    k = next(i for i, t in enumerate(D["track"]) if t[2] == "back"); ax.plot(*D["track"][k][:2], "o", color=GREEN, ms=8, label="구조"); ax.legend(loc="lower left", frameon=True, edgecolor=GRID); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    save(fig, "2_드론이_그린_지도.png")

    for key, name, t_hit, txt, series in (("v69b", "3_천장_충돌.png", 126.3, "충돌 2.02 m/s, 파손", (("vz", DIM, "명령한 상승 속도"), ("vz_meas", ORANGE, "측정한 상승 속도"))),
                                       ("s12853", "4_시드12853.png", 134.3, "충돌 1.69 m/s (윈도우 기록)", (("v", ORANGE, "명령한 수평 속도"),))):
        c = D[key]; c["v"] = np.hypot(c["vx"], c["vy"]) if "vx" in c else None
        fig, (a, b) = plt.subplots(2, 1, figsize=(8.6, 4.4), sharex=True, gridspec_kw={"hspace": .38}); a.plot(c["t"], c["near_m"], color=BLUE, lw=2); a.set_title("가장 가까운 바위까지 거리 (m)", loc="left", fontsize=11); a.set_ylim(0, None)
        for s, cc, n in series: b.plot(c["t"], c[s], color=cc, lw=2, label=n)
        b.set_title("속도 (m/s)", loc="left", fontsize=11); b.legend(frameon=False, loc="best"); b.set_xlabel("비행 시각 (s)")
        for q in (a, b): q.axvline(t_hit, color=INK, lw=1, ls=(0, (4, 3))); q.grid(axis="y", color=GRID, lw=.8)
        a.annotate(txt, (t_hit, a.get_ylim()[1]), (-5, -12), textcoords="offset points", ha="right", fontsize=10); save(fig, name)


def tables(r):
    old = load("w95b", "w96"); out = []
    for e in (0, 20):
        out += [f"\n**좌표 오차 {e} m ({sum(k[1] == e for k in r)}회)**\n", "| 시드 | 결과 | 랩 타임 (s) | 구조 시각 (s) | 가장 센 충돌 (m/s) | 비행한 버전 | v96 랩 타임 (s) |", "|---|---|---|---|---|---|---|"]
        for k in sorted(q for q in r if q[1] == e):
            d, o = r[k], old.get(k); out.append(f"| {k[0]} | {'성공' if d['ok'] else '실패'} | {d['lap']:.1f} | {d['res']:.1f} | {d['hit']:.2f} | {d['tag']} | {'–' if o is None else f'{o['lap']:.1f}' if o['ok'] else '실패'} |")
    p = HERE / "보고서.md"; s = p.read_text(encoding="utf-8"); a, b = "<!-- 결과표 시작 -->", "<!-- 결과표 끝 -->"
    p.write_text(s[:s.index(a) + len(a)] + "\n" + "\n".join(out) + "\n\n" + s[s.index(b):], encoding="utf-8")


if __name__ == "__main__":
    if "--extract" in sys.argv: extract()
    R = load("r30", "r31", "r32"); figures(R); tables(R); print(len(R), "회, 실패", sum(not v["ok"] for v in R.values()))
