"""r32 코드 설명 페이지의 소스(.src.html)를 만든다: python docs/r32_코드설명/build.py
코드 조각과 줄 번호는 agents/team1.py에서, 비행 그림은 runs/slam/mr32_rescue_easy_s40308 기록에서 가져온다.
그다음 visual-explainer의 kit/render.mjs로 r32_코드설명.html을 만든다."""
import csv, html, json, re, textwrap
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; ROOT = HERE.parents[1]
SRC = (ROOT / "agents/team1.py").read_text(encoding="utf-8").splitlines()
RUN = ROOT / "runs/slam/mr32_rescue_easy_s40308"
FACTS = HERE / "flight_s40308.json"


def line(s, nth=0):
    return [i + 1 for i, l in enumerate(SRC) if s in l][nth]


def code(start, n, cap=""):
    a = line(start) if isinstance(start, str) else start
    body = textwrap.dedent("\n".join(SRC[a - 1:a - 1 + n]))
    return f'<div class="snip"><p class="where">agents/team1.py {a}–{a + n - 1}줄{" · " + cap if cap else ""}</p><pre><code>{html.escape(body)}</code></pre></div>'


def L(s, nth=0):
    return f'<span class="ln">{line(s, nth)}줄</span>'


# ---------------------------------------------------------------- flight data (kept small in a json: the csv/npz are not in git)
def facts():
    if not RUN.with_suffix(".csv").exists():
        return json.loads(FACTS.read_text(encoding="utf-8"))
    R = list(csv.DictReader(open(RUN.with_suffix(".csv"))))
    d = np.load(str(RUN) + "_map.npz"); G, c0 = d["L"], d["c0"]
    foot = (G <= -3).sum(2) >= 3                                # columns with at least 1.5 m of free space
    w, h = foot.shape[0] // 2, foot.shape[1] // 2
    f = foot[:w * 2, :h * 2].reshape(w, 2, h, 2).sum((1, 3)) >= 2      # 1 m cells
    runs = []
    for i in range(w):                                          # merged along y
        j = np.flatnonzero(np.diff(np.r_[0, f[i].astype(int), 0]))
        runs += [[round(float(c0[0] * .5 + i), 1), round(float(c0[1] * .5 + a), 1), int(b - a)] for a, b in zip(j[::2], j[1::2]) if b - a >= 2]
    P = [[round(float(r["t"]), 1), r["phase"], *(round(float(r[k]), 1) for k in "xyz")] for r in R[::5]]
    land = [[float(r["t"]), float(r["rd"]), float(r["vz"])] for r in R if r["phase"] == "home"]
    out = {"runs": runs, "track": P, "land": land}
    FACTS.write_text(json.dumps(out), encoding="utf-8")
    return out


F = facts()
PH = {"enter": "c-ent", "explore": "c-exp", "back": "c-back", "home": "c-home"}


def hero():
    X = lambda x, y: (60 + (x + 12) * 2.05, 40 + (22 - y) * 2.05)
    s = []
    cells = "".join("M%.0f %.0fh2.2v%.0fh-2.2z" % (*X(x, y + n), n * 2.05) for x, y, n in F["runs"] if -14 <= x <= 185 and y + n <= 24 and y >= -262)
    s.append(f'<path class="cave" d="{cells}"/>')
    T = F["track"]
    for ph in ("back", "explore", "enter", "home"):
        q = [r for r in T if r[1] == ph]
        s.append(f'<path class="trk {PH[ph]}" d="M' + "L".join("%.1f %.1f" % X(r[2], r[3]) for r in q) + '"/>')
    bx, by = X(0, 0); sx, sy = X(150, -237.3)
    s.append(f'<circle class="pt" cx="{bx:.0f}" cy="{by:.0f}" r="6"/><text class="tx" x="{bx - 22:.0f}" y="{by - 14:.0f}">기지</text>')
    s.append(f'<circle class="pt key" cx="{sx:.0f}" cy="{sy:.0f}" r="7"/><text class="tx" x="{sx + 14:.0f}" y="{sy + 6:.0f}">생존자 145초</text>')
    a, b = X(120, 16), X(170, 16)
    s.append(f'<path class="ax" d="M{a[0]:.0f} {a[1]:.0f}H{b[0]:.0f}m0 -4v8M{a[0]:.0f} {a[1] - 4:.0f}v8"/><text class="td" x="{a[0] + 32:.0f}" y="{a[1] - 8:.0f}">50 m</text>')
    s.append('<text class="td" x="60" y="26">위에서 본 길</text>')
    # height over time
    x0, x1, y0, y1 = 500, 900, 250, 70
    HX = lambda t: x0 + t / 280 * (x1 - x0); HY = lambda z: y0 - z / 26 * (y0 - y1)
    s.append(f'<text class="td" x="{x0}" y="46">높이 변화 (m)</text>')
    for z in (0, 10, 20):
        s.append(f'<path class="grid" d="M{x0} {HY(z):.0f}H{x1}"/><text class="td" x="{x0 - 26}" y="{HY(z) + 5:.0f}">{z}</text>')
    for ph in ("enter", "explore", "back", "home"):
        q = [r for r in T if r[1] == ph]
        s.append(f'<path class="trk {PH[ph]}" d="M' + "L".join(f"{HX(r[0]):.1f} {HY(r[4]):.1f}" for r in q) + '"/>')
    for t in (0, 100, 200, 280):
        s.append(f'<text class="td" x="{HX(t) - 12:.0f}" y="272">{t}초</text>')
    s.append(f'<text class="td" x="{HX(62):.0f}" y="{HY(21):.0f}">수갱 상승</text>')
    # budget
    y = 340
    s.append(f'<text class="td" x="{x0}" y="{y - 14}">279.9초를 쓴 곳</text>')
    for k, (nm, v, c) in enumerate((("입구까지 enter", 4.4, "c-ent"), ("탐사 explore", 140.9, "c-exp"), ("귀환 back", 128.2, "c-back"), ("착륙 home", 6.3, "c-home"))):
        yy = y + k * 52
        s.append(f'<text class="tx" x="{x0}" y="{yy + 14}">{nm}</text><rect class="bar {c}" x="{x0}" y="{yy + 22}" width="{max(3, v / 141 * 320):.0f}" height="12"/><text class="tx" x="{x0 + max(3, v / 141 * 320) + 10:.0f}" y="{yy + 33}">{v}초</text>')
    return f'<svg class="ve-svg" viewBox="0 0 940 610" aria-label="실제 비행의 위에서 본 길, 높이 변화, 단계별 시간">{"".join(s)}</svg>'


# ---------------------------------------------------------------- the window, by the agent's own rules, on a made-up slice
def window_fig():
    M = ["??????????????????????",
         "??##########??????????",
         "?#..........##########",
         "?#....................",
         "?#.............?..?...",
         "?#..........#####.....",
         "?#.........##???##....",
         "?#.........#?????#....",
         "?#.........#?????#....",
         "?#.........##########?",
         "?#..........#?????????",
         "?##.........#?????????",
         "???#........??????????",
         "???#.......???????????",
         "???##......???????????"]
    from scipy import ndimage
    A = np.array([list(r) for r in M]); occ = A == "#"; free = A == "."; unk = A == "?"
    clear = ndimage.distance_transform_edt(~occ)
    pas = free & (clear >= 1.5)
    fr = np.zeros_like(pas)
    for ax, sh in ((0, 1), (0, -1), (1, 1), (1, -1)):
        q = np.roll(unk, sh, ax)
        fr |= q
    fr &= pas
    S, ox, oy = 30, 20, 34
    o = []
    for (i, j), ch in np.ndenumerate(A):
        c = "v-rock" if occ[i, j] else "v-unk" if unk[i, j] else "v-fr" if fr[i, j] else "v-pas" if pas[i, j] else "v-near"
        o.append(f'<rect class="{c}" x="{ox + j * S}" y="{oy + i * S}" width="{S - 2}" height="{S - 2}"/>')
    di, dj = 7, 5
    o.append(f'<circle class="pt key" cx="{ox + dj * S + 14}" cy="{oy + di * S + 14}" r="9"/><text class="tx halo" x="{ox + dj * S + 30}" y="{oy + di * S + 20}">드론</text>')
    kx = 720
    for k, (c, a, b) in enumerate((("v-rock", "바위", "값 8 이상"), ("v-unk", "모름", "아직 안 본 칸"), ("v-near", "너무 좁음", "바위 중심 0.75 m 안"), ("v-pas", "갈 수 있음", "빈 칸이고 여유 있음"), ("v-fr", "프런티어", "갈 수 있고 옆이 모름"))):
        o.append(f'<rect class="{c}" x="{kx}" y="{60 + k * 62}" width="28" height="28"/><text class="tx" x="{kx + 42}" y="{72 + k * 62}">{a}</text><text class="td" x="{kx + 42}" y="{92 + k * 62}">{b}</text>')
    return f'<svg class="ve-svg" viewBox="0 0 930 500" aria-label="칸마다 바위, 모름, 좁음, 갈 수 있음, 프런티어로 나눈 예시">{"".join(o)}</svg>'


def voxel_fig():
    s, ox, y, S = [], 40, 60, 62
    s.append('<text class="td" x="40" y="36">LiDAR 빔 하나가 지나가는 칸 (한 칸 0.5 m)</text>')
    for k in range(10):
        s.append(f'<rect class="vx0" x="{ox + k * S}" y="{y}" width="{S - 4}" height="{S - 4}"/>')
    for k in range(7):
        s.append(f'<g data-s="1"><rect class="v-pas" x="{ox + k * S}" y="{y}" width="{S - 4}" height="{S - 4}"/><text class="tx mid" x="{ox + k * S + 29}" y="{y + 30}">−3</text></g>')
    s.append(f'<path class="beam" data-s="1" pathLength="1" d="M{ox + 8} {y + 48}H{ox + 8 * S}"/>')
    s.append(f'<g data-s="2"><rect class="v-rock" x="{ox + 8 * S}" y="{y}" width="{S - 4}" height="{S - 4}"/><text class="tx inv mid" x="{ox + 8 * S + 29}" y="{y + 35}">+8</text></g>')
    s.append(f'<text class="td" x="{ox + 7 * S - 4}" y="{y + 84}" data-s="2">맞은 칸 바로 앞은 남겨 둠</text>')
    X = lambda v: 60 + (v + 20) * 11.8
    yy = 226
    s.append(f'<rect class="v-pas" x="{X(-20):.0f}" y="{yy}" width="{X(-3) - X(-20):.0f}" height="22"/><rect class="v-unk" x="{X(-3):.0f}" y="{yy}" width="{X(8) - X(-3):.0f}" height="22"/><rect class="v-rock" x="{X(8):.0f}" y="{yy}" width="{X(40) - X(8):.0f}" height="22"/>')
    for v, n in ((-20, "−20"), (-3, "−3"), (0, "0"), (8, "8"), (40, "40")):
        s.append(f'<text class="td mid" x="{X(v):.0f}" y="{yy + 42}">{n}</text>')
    s.append(f'<text class="tx" x="{X(-18):.0f}" y="{yy - 10}">빈 공간</text><text class="tx" x="{X(-1):.0f}" y="{yy - 10}">모름</text><text class="tx" x="{X(18):.0f}" y="{yy - 10}">바위</text>')
    seq = [8, 5, 2, -1, -4]
    for k, v in enumerate(seq):
        s.append(f'<g data-s="3"><circle class="pt key" cx="{X(v):.0f}" cy="{yy + 11}" r="6"/></g>')
    s.append(f'<text class="tx" x="60" y="{yy + 78}" data-s="3">잘못 찍힌 점 하나(8)는 빔이 네 번 더 지나가면 8 → 5 → 2 → −1 → −4, 빈 공간이 됩니다.</text>')
    return f'<svg class="ve-svg" viewBox="0 0 820 330" aria-label="빔이 지나간 칸은 3을 빼고 맞은 칸은 8을 더한다. 값으로 빈 공간, 모름, 바위를 나눈다">{"".join(s)}</svg>'


def path_fig():
    s = ['<path class="wall" d="M40 40H860M40 300H150V198H740V300H860"/><path class="wall" d="M150 140H740V172H150z"/>']
    s.append('<path class="pa slow" d="M90 185H800"/><path class="pa best" d="M90 185L140 92H750L800 185"/>')
    s.append('<circle class="pt" cx="90" cy="185" r="7"/><text class="tx" x="60" y="218">출발</text><circle class="pt key" cx="800" cy="185" r="7"/><text class="tx" x="782" y="218">도착</text>')
    s.append('<text class="tx" x="340" y="80">넓은 길 12 m: 12 ÷ 3 = 4.0초</text><text class="td" x="340" y="232">좁은 길 10 m: 10 ÷ 3 × 1.8 = 6.0초</text>')
    return f'<svg class="ve-svg" viewBox="0 0 900 330" aria-label="짧지만 좁은 길 6.0초, 길지만 넓은 길 4.0초">{"".join(s)}</svg>'


def brake_fig():
    x0, y0, w, h = 70, 260, 520, 200
    X = lambda d: x0 + d / 4 * w; Y = lambda v: y0 - v / 3.3 * h
    d = np.linspace(0, 4, 161); v = np.maximum(.3, np.minimum(3, np.sqrt(6 * np.maximum(0, d - .6))))
    s = [f'<path class="grid" d="M{x0} {Y(k):.0f}H{x0 + w}"/><text class="td" x="{x0 - 26}" y="{Y(k) + 5:.0f}">{k}</text>' for k in (0, 1, 2, 3)]
    s += [f'<text class="td mid" x="{X(k):.0f}" y="{y0 + 24}">{k} m</text>' for k in (0, 1, 2, 3, 4)]
    s.append('<text class="td" x="40" y="36">허용 속도 (m/s)</text>')
    s.append(f'<path class="cv" d="M' + "L".join(f"{X(a):.1f} {Y(b):.1f}" for a, b in zip(d, v)) + '"/>')
    s.append(f'<circle class="pt key" cx="{X(2.1):.0f}" cy="{Y(3):.0f}" r="6"/><text class="tx" x="{X(2.1) - 30:.0f}" y="{Y(3) - 14:.0f}">앞이 2.1 m 비면 3 m/s</text>')
    s.append(f'<text class="td" x="{X(.75):.0f}" y="{Y(.45):.0f}">0.6 m 안: 0.3 m/s로 기어감</text><text class="td" x="{x0 + 180}" y="{y0 + 50}">진행 방향 바위까지 거리</text>')
    cx, cy = 800, 150
    for r, c, t in ((100, "z-y", "1.2 m 노랑: 다가가는 속도 제한"), (84, "z-t", "1.0 m: 수평 2 m/s 이하"), (42, "z-r", "0.5 m 빨강: 밀어냄")):
        s.append(f'<circle class="{c}" cx="{cx}" cy="{cy}" r="{r}"/>')
    s.append(f'<circle class="pt key" cx="{cx}" cy="{cy}" r="7"/>')
    for k, (c, t) in enumerate((("z-y", "1.2 m: 바위 쪽 속도 제한"), ("z-t", "1.0 m: 수평 2 m/s 이하"), ("z-r", "0.5 m: 바위에서 밀어냄"))):
        s.append(f'<circle class="{c}" cx="704" cy="{276 + k * 26}" r="8"/><text class="tx" x="722" y="{281 + k * 26}">{t}</text>')
    return f'<svg class="ve-svg" viewBox="0 0 940 345" aria-label="앞 바위까지 거리에 따른 허용 속도와 드론 둘레의 세 구역">{"".join(s)}</svg>'


def land_fig():
    x0, y0, w, h = 60, 250, 560, 200; D = F["land"]; t0, t1 = D[0][0], D[-1][0]
    X = lambda t: x0 + (t - t0) / (t1 - t0) * w; Y = lambda z: y0 - min(z, 3.5) / 3.5 * h
    s = [f'<path class="grid" d="M{x0} {Y(k):.0f}H{x0 + w}"/><text class="td" x="{x0 - 26}" y="{Y(k) + 5:.0f}">{k}</text>' for k in (0, 1, 2, 3)]
    s.append(f'<path class="cv" d="M' + "L".join(f"{X(a):.1f} {Y(b):.1f}" for a, b, _ in D if b < 90) + '"/>')
    tt = next(a for a, b, v in D if a > 277 and abs(v + .6) < .011)
    s.append(f'<path class="mark" d="M{X(tt):.0f} 40V{y0}"/><text class="tx halo" x="{X(tt) - 176:.0f}" y="62">{tt:.1f}초 누르기 시작</text>')
    s += [f'<text class="td mid" x="{X(a):.0f}" y="{y0 + 24}">{a}초</text>' for a in (274, 276, 278)]
    s.append('<text class="td" x="30" y="30">바닥까지 거리 (m)</text>')
    for k, (a, b) in enumerate((("GPS로 기지 위로", "높이 2.5 m 유지"), ("4 m 안", "0.8 m까지 내려감"), ("0.7 m 안, 0.3 m/s 미만", "0.6 m/s로 누름"), ("바닥에 2틱 연속 닿음", "land 명령"))):
        s.append(f'<circle class="pt" cx="672" cy="{58 + k * 58}" r="5"/><text class="tx" x="690" y="{60 + k * 58}">{a}</text><text class="td" x="690" y="{81 + k * 58}">{b}</text>' + (f'<path class="ax" d="M672 {66 + k * 58}v42"/>' if k < 3 else ""))
    return f'<svg class="ve-svg" viewBox="0 0 900 300" aria-label="착륙 마지막 6초의 실제 높이와 네 단계">{"".join(s)}</svg>'


def search_fig():
    s = ['<circle class="ball" cx="230" cy="190" r="150"/><text class="td" x="150" y="28">수색 범위: 반지름 22 m (오차 20 + 2)</text>']
    s.append('<circle class="pt" cx="230" cy="190" r="5"/><text class="td" x="242" y="195">받은 좌표</text>')
    s.append('<path class="cone" d="M120 250L188 216A76 76 0 0 1 188 284z"/><circle class="pt key" cx="120" cy="250" r="8"/><text class="tx" x="66" y="284">드론</text><text class="td" x="206" y="256">탐지기가 본 곳</text>')
    s.append('<circle class="cand" cx="150" cy="130" r="30"/><text class="tx" x="143" y="136">A</text><circle class="cand on" cx="320" cy="130" r="30"/><text class="tx" x="313" y="136">B</text>')
    x0 = 470
    s.append(f'<text class="td" x="{x0}" y="40">점수 = 새로 볼 칸 ÷ (가는 시간 + 4초)</text>')
    for k, (n, g, t, hot) in enumerate((("A", 60, 2, 0), ("B", 260, 6, 1))):
        y = 76 + k * 112; r = g / (t + 4)
        s.append(f'<text class="tx" x="{x0}" y="{y}">{n}: 새 칸 {g}개, {t}초 거리</text><rect class="bar {"c-exp" if hot else "c-dim"}" x="{x0}" y="{y + 14}" width="{r * 9:.0f}" height="18"/><text class="tx" x="{x0 + r * 9 + 10:.0f}" y="{y + 29}">{g} ÷ {t + 4} = {r:.0f}</text>')
    s.append(f'<text class="tx" x="{x0}" y="308">더 멀어도 B를 먼저 봅니다.</text>')
    return f'<svg class="ve-svg" viewBox="0 0 860 360" aria-label="새로 볼 바닥 칸을 걸리는 시간으로 나눈 점수로 수색 자리를 고른다">{"".join(s)}</svg>'


def match_fig():
    s = []
    top = lambda u: 60 - 14 * np.sin(u * np.pi * 2) + 8 * u
    bot = lambda u: 220 + 14 * np.sin(u * np.pi * 2) + 6 * u
    wl = lambda ox: "".join('<path class="wall" d="M' + "L".join(f"{ox + 40 + 330 * u:.0f} {f(u):.1f}" for u in np.linspace(0, 1, 40)) + '"/>' for f in (top, bot))
    for k, (t, dx, c) in enumerate((("귀환 중 그대로", 34, "warn"), ("보정 뒤", 0, "ok"))):
        ox = 30 + k * 430
        s.append(f'<text class="tx" x="{ox}" y="28">{t}</text>{wl(ox)}')
        xs = np.linspace(40, 370, 22)
        for x in xs:
            u = (x - 40) / 330
            s.append(f'<circle class="dot" cx="{ox + x + dx:.0f}" cy="{top(u) + dx * .5:.0f}" r="3"/><circle class="dot" cx="{ox + x + dx:.0f}" cy="{bot(u) + dx * .5:.0f}" r="3"/>')
        s.append(f'<circle class="pt key" cx="{ox + 190 + dx}" cy="{145 + dx * .5:.0f}" r="8"/>')
    s.append('<text class="td" x="30" y="282">회색 선: 가는 길에 그려 굳힌 지도 · 점: 지금 LiDAR 점</text>')
    return f'<svg class="ve-svg" viewBox="0 0 880 300" aria-label="지금 스캔을 굳힌 지도에 겹치도록 밀어 위치 오차를 줄인다">{"".join(s)}</svg>'


def mini(body):
    return f'<svg class="ve-mini" viewBox="0 0 240 128" aria-hidden="true">{body}</svg>'


ROCKT = '<path class="wall" d="M10 20H230"/>'; FLOOR = '<path class="wall" d="M10 112H230"/>'
DR = lambda x, y: f'<circle class="pt key" cx="{x}" cy="{y}" r="8"/>'
UP = lambda x, y, n: f'<path class="arr" d="M{x} {y}v-{n}m-6 8l6 -8l6 8"/>'; DN = lambda x, y, n: f'<path class="arr" d="M{x} {y}v{n}m-6 -8l6 8l6 -8"/>'
VERT = [("위가 미확인", "천천히", "0.3 m/s로만 상승", '<path class="unk" d="M10 14H230V44H10z"/>' + DR(120, 92) + UP(120, 78, 24), "VZ_BLIND = 0.3"),
        ("바로 위가 바위", "내려감", "0.4 m/s로 하강", ROCKT + DR(120, 52) + DN(120, 66, 34), "CEIL_DOWN = 0.4"),
        ("천장에 빨려 올라감", "탈출", "1.2 m/s로 하강", ROCKT + DR(120, 38) + DN(120, 52, 56), "SUCK_VZ = 0.6"),
        ("상승 중 바위가 다가옴", "멈춤", "0.5 또는 0 m/s", '<path class="wall" d="M130 10L200 60L230 60"/>' + DR(110, 84) + UP(110, 70, 14), "CLOSE_M, CLOSE_DR, CLOSE_CLIMB_V"),
        ("바닥이 너무 가까움", "띄움", "0.3 m/s로 상승", FLOOR + DR(120, 92) + UP(120, 78, 24), "FLOOR_UP_M = 0.6"),
        ("위가 뻥 뚫림", "높이 유지", "바닥 위 3.5 m", FLOOR + DR(120, 60) + '<path class="ax" d="M150 64V110"/>', "OPEN_ALT, OPEN_H")]


def cases():
    o = []
    for t, chip, what, svg, key in VERT:
        o.append(f'<div class="case"><span class="chip warn">{chip}</span><h3>{t}</h3>{mini(svg)}<p class="cs">{what} {L(key)}</p></div>')
    return f'<div class="cases">{"".join(o)}</div>'


# ---------------------------------------------------------------- function table
FN = [("지도", [("_fit", "드론이 격자 밖으로 나가면 배열을 60칸씩 넓힌다"), ("integrate", "빈 칸 −3, 맞은 칸 +8을 한꺼번에 더한다"), ("crop", "지도에서 필요한 상자만 잘라 온다"), ("value", "한 점의 값을 읽는다")]),
      ("경로 계산", [("slowdown", "바위와 가까울수록 시간이 1.8배까지 늘어나는 배수"), ("leg_time", "한 구간을 나는 시간"), ("time_search", "다익스트라: 모든 칸까지 걸리는 시간"), ("chain", "도착 칸에서 부모를 거슬러 경로를 꺼낸다"), ("straighten", "계단 모양 경로를 곧게 편다"), ("path_to", "창 안의 한 칸까지 가는 경로")]),
      ("감각과 위치", [("_scan", "이번 LiDAR 점을 지도 좌표로 바꾼다"), ("_match", "귀환 중 수평 위치를 지도에 맞춘다"), ("_map_update", "탐사 중 지도를 갱신한다. 귀환 중에는 멈춘다"), ("_sense", "지도, 생존자 탐지, 빵부스러기, GPS를 갱신한다"), ("_zfix", "귀환 중 높이 오차를 바닥 높이로 고친다")]),
      ("지나온 길", [("_add_crumb", "2 m마다 점을 남기고 3 m 안의 점끼리 잇는다"), ("_nearest_crumb", "가장 가까운 점"), ("_graph", "그 점들 위의 최단 거리")]),
      ("목표 선택", [("_remember", "창에 보이는 프런티어를 기억에 넣고 사라진 것은 지운다"), ("_plan", "목표를 하나 고르고 경로를 만든다. 가장 중요한 함수"), ("_aim_dist", "프런티어에서 생존자까지 남은 거리 점수"), ("_nearness", "생존자와 가까울수록 높이 차이를 크게 본다"), ("_drop_goal", "막힌 목표를 버린다")]),
      ("수색 (오차 20)", [("_onward", "아직 안 본 쪽으로 열린 입구를 수색 후보로 비교한다"), ("_faced", "탐지기가 가리는 것 없이 본 칸을 가려낸다"), ("_search_r", "수색 반지름"), ("_searching", "지금 수색해야 하는지")]),
      ("길 만들기와 귀환", [("_route", "창 밖 목표면 지나온 길을 거쳐 가는 경로를 만든다"), ("_global_home", "전체 지도에서 귀환 경로를 한 번 계산한다"), ("_follow_home", "그 경로를 따라가며 앞 20 m를 다시 잇는다"), ("_plan_home", "위 방법이 안 될 때 빵부스러기를 따라간다")]),
      ("비행 제어", [("_carrot", "경로 위 4 m 앞의 점을 고른다"), ("_chord_free", "그 점까지 직선이 막히지 않았는지 본다"), ("_limit", "실시간 LiDAR로 감속하고 밀어낸다"), ("_corner_limit", "꺾이는 곳 앞에서 감속한다"), ("_lean_dir", "위가 안 보일 때 옆으로 비킬 방향"), ("step", "0.1초마다 불리는 본체"), ("_at_end", "경로 끝에 닿았는지"), ("debug", "뷰어에 보낼 정보. 비행에는 쓰지 않는다")])]


def fn_table():
    o = []
    for g, fs in FN:
        for k, (n, w) in enumerate(fs):
            o.append(f'<tr>{f"<th rowspan={len(fs)} scope=rowgroup>{g}</th>" if k == 0 else ""}<td><code>{n}</code></td><td class="num">{line("def " + n + "(")}</td><td>{w}</td></tr>')
    return '<div class="ve-table"><table><thead><tr><th>묶음</th><th>함수</th><th class="num">줄</th><th>하는 일</th></tr></thead><tbody>' + "".join(o) + "</tbody></table></div>"


def qa():
    Q = [("드론은 지도를 미리 알고 있나요?", "아니요. 비행을 시작할 때 지도는 비어 있습니다. <code>info</code>로 받는 것은 기지, 생존자 좌표, 좌표 오차, 입구 경로 같은 값뿐입니다."),
         ("왜 다익스트라를 쓰나요? A*가 더 빠르지 않나요?", "A*는 목적지 하나로 가는 길을 찾습니다. 여기서는 프런티어 수십 곳까지의 시간을 한꺼번에 알아야 점수를 비교할 수 있습니다. 다익스트라는 한 번에 모든 칸까지의 시간을 줍니다."),
         ("지도가 있는데 왜 LiDAR로 또 감속하나요?", "지도는 0.5 m 칸이고 2초마다 계획합니다. 위치도 조금씩 틀어집니다. 충돌을 막는 마지막 단계는 0.1초마다 지금 보이는 점만 믿습니다."),
         ("생존자 좌표가 정확한데 왜 헤매나요?", "좌표는 알아도 길은 모릅니다. 직선 쪽은 대부분 바위라서, 열린 길을 프런티어로 하나씩 확인해야 합니다."),
         ("수직 속도는 왜 1.2 m/s인가요?", "시뮬레이터 한계는 1.5 m/s입니다. 위쪽은 LiDAR 사각지대이고 천장 근처에서는 빨려 올라가므로 여유를 두었습니다."),
         ("이 동굴에서만 되는 것 아닌가요?", "좌표나 시드를 넣은 규칙은 없습니다. 다만 거리 상수(예: 150~200 m)는 이 동굴에서 시험하며 정했습니다. 다른 동굴에서의 성능은 확인하지 않았습니다."),
         ("r32의 가장 큰 약점은 무엇인가요?", "시드 12853(오차 0)에서 수갱을 오르다 1.69 m/s로 부딪힙니다. 추락 기준은 2.0 m/s입니다. 성공했지만 아직 고치지 않은 문제입니다.")]
    return "".join(f"<details><summary>{q}</summary><p>{a}</p></details>" for q, a in Q)


CSS = """
:root{--font-body:'IBM Plex Sans','Apple SD Gothic Neo','Malgun Gothic','Noto Sans KR',sans-serif}
main p,main li,figcaption,h1,h2,h3,summary{word-break:keep-all;overflow-wrap:break-word}
.tx{fill:var(--text);font:500 15px var(--font-body)}.td{fill:var(--text-dim);font:400 14px var(--font-body)}.mid{text-anchor:middle}.inv{fill:var(--bg)}
.halo{paint-order:stroke;stroke:var(--bg);stroke-width:5px}
.cave{fill:var(--border)}.trk{fill:none;stroke-width:2.5}.c-ent{stroke:var(--text)}.c-exp{stroke:var(--accent)}.c-back{stroke:var(--warn);stroke-dasharray:7 4}.c-home{stroke:var(--text)}
.bar{stroke:none}.bar.c-ent,.bar.c-home{fill:var(--text)}.bar.c-exp{fill:var(--accent)}.bar.c-back{fill:var(--warn)}.bar.c-dim{fill:var(--border-bright)}
.pt{fill:var(--text);stroke:var(--bg);stroke-width:2}.pt.key{fill:var(--accent)}.ax{fill:none;stroke:var(--text-dim);stroke-width:1.25}.grid{stroke:var(--border);fill:none}
.v-rock{fill:var(--text)}.v-unk{fill:var(--border)}.v-near{fill:var(--surface);stroke:var(--border-bright);stroke-dasharray:3 3}.v-pas{fill:var(--accent-dim)}.v-fr{fill:var(--accent)}
.vx0{fill:var(--surface);stroke:var(--border-bright)}.beam{fill:none;stroke:var(--accent);stroke-width:2.5}
.wall{fill:none;stroke:var(--text-dim);stroke-width:3}.pa{fill:none;stroke-width:3}.pa.best{stroke:var(--accent)}.pa.slow{stroke:var(--border-bright);stroke-dasharray:7 5}
.cv{fill:none;stroke:var(--accent);stroke-width:2.75}.mark{stroke:var(--text);stroke-dasharray:4 4;fill:none}
.z-y,.z-t,.z-r{fill:none;stroke-width:2}.z-y{stroke:var(--warn);stroke-dasharray:6 4}.z-t{stroke:var(--text-dim)}.z-r{stroke:var(--risk);stroke-width:3}
.ball{fill:none;stroke:var(--border-bright);stroke-dasharray:6 5;stroke-width:1.5}.cone{fill:var(--accent-dim)}.cand{fill:var(--surface);stroke:var(--border-bright);stroke-width:1.5}.cand.on{stroke:var(--accent);stroke-width:3}
.dot{fill:var(--accent)}.unk{fill:var(--border)}.arr{fill:none;stroke:var(--accent);stroke-width:2.5}
.ln{font:500 var(--t-label)/1.4 var(--font-mono);color:var(--text-dim);white-space:nowrap}
.snip{margin:var(--s-4) 0;max-width:100%}.snip .where{font:500 var(--t-label)/1.4 var(--font-mono);color:var(--text-dim);margin:0 0 var(--s-2);max-width:none}.snip pre{margin:0}
.cs{font-size:var(--t-small);margin:var(--s-2) 0 0}
.calc{display:grid;grid-template-columns:minmax(260px,1fr) minmax(300px,1.3fr);gap:var(--s-6);padding:var(--s-5)}.calc label{display:grid;grid-template-columns:1fr auto;gap:0 var(--s-3);font-size:var(--t-small);margin-bottom:var(--s-3)}.calc input{grid-column:1/-1;width:100%;accent-color:var(--accent)}.calc output{font-variant-numeric:tabular-nums;font-weight:600}
.sb{display:grid;grid-template-columns:9.5em 1fr 4.5em;align-items:center;gap:var(--s-2);font-size:var(--t-small);margin-bottom:var(--s-2)}.sb i{display:block;height:12px;background:var(--accent);transform-origin:left}.sb b{text-align:right;font-variant-numeric:tabular-nums}.tot{font-size:var(--t-lead);margin-top:var(--s-4)}
details{border-bottom:1px solid var(--border);padding:var(--s-3) 0;max-width:72ch}summary{cursor:pointer;font-weight:600}
.ve-table th[scope=rowgroup]{vertical-align:top}
@media(max-width:760px){.calc{grid-template-columns:1fr}}
"""

CALC = """<figure id="score"><div class="frame"><div class="calc"><div id="ctl"></div><div><div id="bars"></div><p class="tot">점수 <b id="tot"></b>: 낮을수록 먼저 갑니다.</p></div></div></div>
<figcaption><span class="fig-n"></span>값을 움직이면 프런티어 하나의 점수가 어떻게 만들어지는지 볼 수 있습니다. 시작값은 설명용이고 계산식은 <code>_plan</code>과 같습니다(체류, 막다른 길 벌점은 뺐습니다).</figcaption></figure>
<script>
(()=>{const C=[["c","거기까지 가는 비용 (m)",0,80,15],["d","생존자까지 수평 거리 (m)",0,280,120],["z","생존자와 높이 차이 (m)",0,25,6],["h","바닥에서 높이 (m)",1,12,2],["n","3 m 안 프런티어 칸 수",1,60,40],["p","드론과의 거리 (m)",3,30,12]];
const ctl=document.getElementById("ctl"),V={};
for(const [k,t,a,b,v] of C){const l=document.createElement("label");l.innerHTML=`<span>${t}</span><output></output><input type="range" min="${a}" max="${b}" value="${v}" aria-label="${t}">`;ctl.append(l);const i=l.querySelector("input");V[k]=i;i.oninput=go}
function model(v){const near=Math.min(1,Math.max(0,(200-v.d)/50)),w=1+4*near;return [["가는 비용",v.c],["남은 거리",Math.hypot(v.d,w*v.z)],["천장 쪽 벌점",2*Math.max(0,v.h-3)],["좁은 틈 벌점",10*Math.max(0,1-v.n/30)],["너무 가까움",10*Math.max(0,6-v.p)]]}
function go(){const v={};for(const k in V){v[k]=+V[k].value;V[k].previousElementSibling.textContent=V[k].value}
const r=model(v),s=r.reduce((a,b)=>a+b[1],0);document.getElementById("bars").innerHTML=r.map(([t,x])=>`<div class="sb"><span>${t}</span><i style="transform:scaleX(${Math.min(1,x/300)})"></i><b>${x.toFixed(1)}</b></div>`).join("");document.getElementById("tot").textContent=s.toFixed(1)}
go()})();
</script>"""

PIPE = [("당근점", "KP × 거리", "경로 4 m 앞의 점을 향합니다. 속도 = 0.8 × 거리."),
        ("꺾임", "_corner_limit", "25°보다 크게 꺾이면 미리 늦춥니다."),
        ("앞 바위", "_limit", "멈출 수 있는 속도까지 줄입니다."),
        ("옆 바위", "_limit", "바위로 다가가는 속도만 깎고, 0.5 m 안이면 밀어냅니다."),
        ("좁은 곳", "2 m/s", "바위가 1 m 안이면 수평 속도를 2 m/s로 제한합니다."),
        ("위아래", "수직 규칙", "천장과 바닥 규칙이 수직 속도를 마지막으로 정합니다.")]


def pipe():
    n = "".join(f'<ve-node id="p{k}" at="{k + 1 if k < 3 else 6 - k} {k // 3 + 1}" sub="{s}" data-s="{k + 1}"{" key" if k == 2 else ""}>{t}</ve-node>' for k, (t, s, _) in enumerate(PIPE))
    e = "".join(f'<ve-edge from="p{a}" to="p{a + 1}" label="속도" data-s="{a + 2}"/>' for a in (0, 1, 3, 4)) + '<ve-edge from="p2" to="p3" label="속도" data-s="4"/>'
    li = "".join(f'<li data-n="{k + 1}/6">{c}</li>' for k, (_, _, c) in enumerate(PIPE))
    return f'<figure class="ve-steps" id="pipe"><ve-flow label="속도 명령이 여섯 단계를 차례로 지난다">{n}{e}</ve-flow>{player(li)}<figcaption><span class="fig-n"></span>속도 명령은 여섯 단계를 차례로 지나며 점점 안전한 쪽으로 줄어듭니다.</figcaption></figure>'


def player(li):
    return f'<div class="ve-player"><ol class="ve-cap">{li}</ol><button data-go="-1" aria-label="이전">‹</button><button data-play>재생</button><input type="range" aria-label="단계"><button data-go="1" aria-label="다음">›</button></div>'


SEC = [("big", "전체 흐름"), ("map", "지도"), ("goal", "목표 고르기"), ("path", "경로"), ("ctrl", "비행 제어"), ("search", "수색"), ("home", "귀환과 착륙"), ("func", "함수 지도"), ("qa", "예상 질문")]
fig = lambda i, svg, cap: f'<figure id="{i}"><div class="frame">{svg}</div><figcaption><span class="fig-n"></span>{cap}</figcaption></figure>'
h = lambda i, lab, t: f'<section id="{i}"><p class="ve-label">{lab}</p><h2>{t}</h2>'

PAGE = f"""<!doctype html>
<html lang="ko" data-register="blueprint">
<head><title>r32 에이전트는 이렇게 날아갑니다</title>
<link rel="stylesheet" href="kit.css" data-ve-kit>
<style>{CSS}</style></head>
<body>
<nav class="ve-toc" aria-label="목차" data-layout="side"><div>{"".join(f'<a href="#{i}">{t}</a>' for i, t in SEC)}</div><span class="pos"></span></nav>
<main>
<header><p class="eyebrow">agents/team1.py · 최종 r32</p>
<h1>처음 보는 동굴을 그리며 들어가고, 그린 지도로 돌아옵니다</h1>
<p class="lead">드론은 0.1초마다 보고, 2초마다 갈 곳을 정하고, 매번 안전한 속도로 줄여 명령합니다. <b>이 세 가지가 코드의 전부입니다.</b></p></header>
{fig("hero", hero(), "실제 비행(시드 40308, 오차 0)입니다. 탐사(실선)에 140.9초, 귀환(점선)에 128.2초를 썼고 279.9초에 착륙했습니다. 옅은 바탕은 드론이 직접 그린 지도입니다.")}

{h("big", "전체 흐름", "step() 하나가 0.1초마다 보고, 정하고, 움직입니다")}
<figure class="ve-steps" id="loop"><ve-flow label="관측에서 명령까지 한 틱의 흐름">
<ve-node id="obs" at="1 1" sub="LiDAR, 위치, GPS" data-s="1">관측 obs</ve-node>
<ve-node id="sense" at="2 1" sub="_sense" data-s="2">지도 갱신</ve-node>
<ve-node id="plan" at="3 1" sub="_plan, 2초마다" key data-s="3">목표와 경로</ve-node>
<ve-node id="car" at="3 2" sub="_carrot" data-s="4">4 m 앞 점</ve-node>
<ve-node id="lim" at="2 2" sub="_limit" data-s="5">안전 감속</ve-node>
<ve-node id="cmd" at="1 2" sub="속도, 회전" data-s="6">명령</ve-node>
<ve-edge from="obs" to="sense" label="읽음" data-s="2"/><ve-edge from="sense" to="plan" label="지도" data-s="3"/><ve-edge from="plan" to="car" label="경로" data-s="4"/><ve-edge from="car" to="lim" label="속도" data-s="5"/><ve-edge from="lim" to="cmd" label="보냄" data-s="6"/>
</ve-flow>{player('<li data-n="1/6">시뮬레이터가 0.1초마다 센서 값을 줍니다.</li><li data-n="2/6">LiDAR 점을 3D 지도에 더합니다.</li><li data-n="3/6">2초마다, 또는 경로가 끝나 갈 때 갈 곳을 다시 정합니다.</li><li data-n="4/6">경로에서 4 m 앞의 점을 향합니다.</li><li data-n="5/6">지금 보이는 바위에 맞춰 속도를 줄입니다.</li><li data-n="6/6">속도와 회전 속도를 시뮬레이터에 보냅니다.</li>')}
<figcaption><span class="fig-n"></span>느린 계획은 2초마다, 빠른 안전 제어는 0.1초마다 돕니다. 이 비행에서 계획은 131번 돌았고 한 번에 보통 0.05초가 걸렸습니다.</figcaption></figure>
<p>드론은 항상 네 단계 중 하나에 있습니다. 코드에서는 <code>self.phase</code>입니다. 무엇을 할지는 거의 모두 이 값으로 갈립니다.</p>
<figure id="phase"><ve-flow label="비행 단계가 바뀌는 조건">
<ve-node id="en" at="1 1" sub="4.4초">enter 입구로</ve-node><ve-node id="ex" at="2 1" sub="140.9초" key>explore 탐사</ve-node><ve-node id="ba" at="2 2" sub="128.2초">back 귀환</ve-node><ve-node id="ho" at="1 2" sub="6.3초">home 착륙</ve-node>
<ve-edge from="en" to="ex" label="입구 도착"/><ve-edge from="ex" to="ba" label="2.7 m 안"/><ve-edge from="ba" to="ho" label="GPS 1초"/></ve-flow>
<figcaption><span class="fig-n"></span>단계는 한 방향으로만 넘어갑니다. 생존자를 탐지하고 2.7 m 안에 들면 귀환하고, GPS가 1초 이어지면 착륙을 시작합니다.</figcaption></figure>
{code('if self.phase == "explore" and self.survivor is not None', 4, "구조하면 귀환으로")}
<p>구조 규칙은 3 m이고, 코드는 여유를 두어 2.7 m를 씁니다.</p>
</section>

{h("map", "지도 · VoxelMap", "빔이 지나간 칸은 비우고, 맞은 칸은 채웁니다")}
<figure class="ve-steps" id="vox"><div class="frame">{voxel_fig()}</div>{player('<li data-n="1/3">빔이 지나간 칸에서 3을 뺍니다. 드론에서 12 m까지만 합니다.</li><li data-n="2/3">빔이 맞은 칸에 8을 더합니다. 20 m보다 먼 점은 버립니다.</li><li data-n="3/3">값이 8 이상이면 바위, −3 이하면 빈 공간, 그 사이는 모름입니다.</li>')}
<figcaption><span class="fig-n"></span>한 번 본 것을 확정하지 않고 점수로 쌓습니다. 그래서 먼지가 만든 가짜 점이 저절로 지워집니다.</figcaption></figure>
{code("for c, step in ((cells[:len(free_pts)]", 5, "지도에 더하기")}
<p>이 방식을 log-odds 점유 격자라고 합니다. <code>L_HIT = 8</code>, <code>L_MISS = 3</code> {L("L_HIT, L_MISS = 8, 3")}이 더하고 빼는 값입니다. 바닥 1 m 안에서는 0.8 m보다 가까운 점을 먼지로 보고 아예 쓰지 않습니다.</p>
<p>드론은 <b>2 m마다 빵부스러기</b>(<code>crumbs</code>)도 남깁니다. 지나온 길의 기록이며, 멀리 있는 목표로 되돌아갈 때와 귀환이 막혔을 때 씁니다.</p>
</section>

{h("goal", "목표 고르기 · Window, _remember, _plan", "아는 곳과 모르는 곳의 경계로 갑니다")}
<p>계획할 때마다 드론 둘레 40 × 40 × 16 m를 잘라 봅니다. 이것이 <code>Window</code>이고 81 × 81 × 33칸입니다.</p>
{fig("win", window_fig(), "주황 칸이 프런티어입니다. 갈 수 있는 칸 중 옆이 ‘모름’인 곳이며, 그쪽으로 가면 지도가 넓어집니다. 예시 지도에 코드와 같은 규칙을 적용했습니다.")}
{code("pas = free & (self.clear >= CLEAR_V)", 7, "프런티어 찾기")}
<p>위아래가 모름인 칸은 프런티어로 치지 않습니다. 바로 위와 아래는 LiDAR가 원래 못 보는 곳이기 때문입니다.</p>
<h3>목표는 세 순서로 정합니다</h3>
<ol><li><b>생존자 자리</b>가 창 안에서 닿으면 그곳으로 갑니다.</li><li><b>수색</b>할 때면 새로 볼 바닥이 많은 자리로 갑니다(오차 20).</li><li>둘 다 아니면 <b>프런티어</b> 중 점수가 가장 낮은 곳으로 갑니다.</li></ol>
<h3>프런티어 점수 = 가는 비용 + 남은 거리 + 벌점</h3>
{CALC}
{code("s = c + self._aim_dist(p, aim)", 9, "실제 점수 계산")}
<div class="ve-table"><table><thead><tr><th>항목</th><th>왜 있나</th><th>값</th></tr></thead><tbody>
<tr><td>높이 차이</td><td>동굴은 층으로 되어 있어, 생존자 근처에서는 높이가 맞는 길이 중요합니다</td><td>수평 150 m 안 5배, 200 m 밖 1배</td></tr>
<tr><td>천장 쪽 벌점</td><td>높은 프런티어는 대개 LiDAR가 못 본 천장입니다</td><td>3 m 넘으면 1 m에 +2</td></tr>
<tr><td>좁은 틈 벌점</td><td>주변에 프런티어가 적으면 통로가 아니라 바위틈입니다</td><td>최대 +10</td></tr>
<tr><td>체류 벌점</td><td>한 방을 맴돌지 않게 합니다</td><td>60초 뒤부터 1초에 +0.5</td></tr>
<tr><td>막다른 길 벌점</td><td>생존자에게 가까워지지 않으면 다른 길을 찾습니다</td><td>30초 뒤부터 1초에 +1</td></tr>
<tr><td>가까운 목표 벌점</td><td>바로 옆 목표를 잡아 멈췄다 가는 일을 막습니다</td><td>6 m 안이면 1 m에 +10</td></tr></tbody></table></div>
<p><b>목표는 쉽게 바꾸지 않습니다.</b> 새 목표의 점수가 5 이상 낮을 때만 바꿉니다({L("HYST_M = 5.0")} <code>HYST_M</code>). 8초 동안 가까워지지 못하면 그 목표를 포기하고 다시 고르지 않습니다.</p>
</section>

{h("path", "경로 · time_search, straighten", "가장 짧은 길이 아니라 가장 빨리 나는 길을 고릅니다")}
{fig("pathf", path_fig(), "바위와 0.75 m로 가까우면 시간을 1.8배로 셉니다. 그래서 조금 돌더라도 넓은 길이 이깁니다. 설명용 예시입니다.")}
{code("def slowdown(clear):", 7, "한 칸을 지나는 시간")}
<p>수평 3 m/s와 수직 1.2 m/s 중 오래 걸리는 쪽이 그 구간의 시간입니다. 바위에서 1.75 m 넘게 떨어지면 배수는 1입니다. 이 시간을 비용으로 <b>다익스트라</b>를 한 번 돌리면 창 안 모든 칸까지의 시간이 나옵니다.</p>
<p>격자 경로는 계단 모양입니다. <code>straighten</code>이 중간 점을 빼서 곧게 폅니다. 단, 직선이 막히지 않고 더 느리지도 않을 때만 뺍니다.</p>
</section>

{h("ctrl", "비행 제어 · _carrot, _limit, step", "경로를 따라가되, 마지막 결정은 지금 보이는 바위가 합니다")}
{pipe()}
{fig("brake", brake_fig(), "앞 바위까지 거리로 속도를 정합니다. 앞이 2.1 m 이상 비어 있어야 최고 속도 3 m/s를 냅니다.")}
{code("vlim = max(0.3, min(VMAX", 3, "앞 바위 제동")}
<p>식은 물리의 제동 공식 v = √(2 × a × d)입니다. a는 감속도 3 m/s², d는 바위까지 거리에서 여유 0.6 m를 뺀 값입니다. <b>노랑 구역은 바위로 다가가는 속도만 깎습니다.</b> 벽과 나란히 나는 속도는 그대로라서 좁은 길에서도 느려지지 않습니다.</p>
<h3>위아래는 따로 다룹니다</h3>
<p>LiDAR는 기체 아래에 있어 위쪽을 보지 못합니다. 게다가 천장 0.8 m 안에서는 빨려 올라갑니다. 그래서 수직 속도에는 규칙이 따로 있습니다.</p>
<figure id="vert">{cases()}<figcaption><span class="fig-n"></span>수직 규칙 여섯 가지입니다. 여러 규칙은 실제 충돌을 분석한 뒤 더했습니다.</figcaption></figure>
</section>

{h("search", "수색 · 오차 20 m", "1초에 새 바닥을 가장 많이 볼 수 있는 자리부터 봅니다")}
<p>오차 20에서는 받은 좌표에 생존자가 없을 수 있습니다. 탐지기는 6 m 안, 좌우 60°만 봅니다. 코드는 여유를 두고 <b>5 m, 50°</b> 안에 들어온 칸만 ‘봤다’고 셉니다.</p>
{fig("sear", search_fig(), "가까운 A보다 먼 B가 1초당 새로 보는 칸이 많으면 B로 갑니다. 숫자는 설명용입니다.")}
{code("gain = cKDTree(un).query_ball_point", 3, "수색 자리 점수")}
<p>수색 범위 안에서는 1.2 rad/s로 계속 돌며 날아 사방을 봅니다. 아직 지도에 없는 쪽으로 열린 입구도 <code>_onward</code>가 같은 점수로 비교합니다.</p>
<h3>끝없이 맴돌지 않게 하는 포기 규칙</h3>
<div class="ve-table"><table><thead><tr><th>상황</th><th>하는 일</th><th class="num">기준</th></tr></thead><tbody>
<tr><td>수색 자리에 왔는데 안 보임</td><td>둘레 3 m를 후보에서 뺌</td><td class="num">7초</td></tr>
<tr><td>3 m 밖으로 못 벗어남</td><td>그 자리와 목표를 모두 포기</td><td class="num">20초</td></tr>
<tr><td>같은 자리를 다시 고름</td><td>그 방문 뒤 포기 (r32에서 추가)</td><td class="num">3번째</td></tr>
<tr><td>목표에 가까워지지 못함</td><td>그 프런티어를 영구 제외</td><td class="num">8초</td></tr>
<tr><td>생존자 옆에서 탐지 안 됨 (오차 0)</td><td>주변 수색으로 바꿈</td><td class="num">4초</td></tr></tbody></table></div>
<p>이 규칙들은 한 자리에 멈추거나 왕복하던 비행을 보고 더했습니다. 예를 들어 v86은 시드 58(오차 20)에서 한 자리에 약 405초 떠 있다가 실패했습니다.</p>
</section>

{h("home", "귀환과 착륙 · _global_home, _match, step", "지도를 굳히고, 그 지도에 자기 위치를 맞추며 돌아옵니다")}
<p>구조하는 순간 지도 갱신을 멈추고, 전체 지도에서 기지까지 <b>가장 빠른 길을 한 번</b> 계산합니다. 그래서 들어갈 때 헤맨 길을 그대로 되짚지 않습니다. 지나온 길에서 2 m 넘게 벗어나면 비용을 올려, 확실히 아는 곳을 고르게 합니다.</p>
{fig("mat", match_fig(), "비행할수록 위치가 틀어집니다. 지금 보이는 점이 굳힌 지도와 가장 잘 겹치는 쪽으로 위치를 조금씩 옮깁니다.")}
<p><code>_match</code>는 앞뒤좌우 1.5 m 안을 0.25 m 간격으로 169번 밀어 보고 가장 잘 맞는 곳을 찾습니다. 한 번에 절반만, 최대 0.5 m만 옮깁니다. 높이는 <code>_zfix</code>가 바닥 높이를 비교해 따로 고칩니다.</p>
{fig("landf", land_fig(), "같은 비행의 마지막 6초입니다. 바닥에 먼저 눌러 붙인 뒤에 착륙 명령을 내립니다.")}
<p><code>land</code>는 되돌릴 수 없고, 명령 뒤에는 위치를 잡아 주지 않습니다. 떠 있는 채로 명령하면 바닥 난류에 밀려 3 m 원을 벗어날 수 있습니다. 그래서 <b>직접 눌러 바닥에 닿은 것을 확인한 다음</b> 명령합니다.</p>
{code("if dxy < LAND_R and self.vxy < LAND_V and low:", 6, "누르기와 접촉 확인")}
</section>

{h("func", "함수 지도", "이 순서로 읽으면 코드가 이어집니다")}
<ol><li><code>step</code> ({line("def step(")}줄)을 위에서 아래로 한 번 읽습니다. 나머지는 모두 여기서 불립니다.</li><li><code>_map_update</code> → <code>integrate</code>로 지도를 봅니다.</li><li><code>Window</code> → <code>_remember</code> → <code>_plan</code>으로 목표 선택을 봅니다.</li><li><code>_carrot</code> → <code>_limit</code>으로 움직임을 봅니다.</li><li><code>_global_home</code>과 <code>step</code>의 <code>home</code> 부분으로 귀환을 봅니다.</li></ol>
<figure id="ftab">{fn_table()}<figcaption><span class="fig-n"></span>주요 함수입니다. 좌표 변환 같은 작은 보조 함수는 뺐습니다. 맨 위 상수({line("RES = 0.5")}~{line("NB6 = ")}줄)는 이 함수들이 쓰는 조절값입니다.</figcaption></figure>
<h3>코드를 읽다가 헷갈릴 수 있는 곳</h3>
<ul><li><b>안 쓰는 코드:</b> 함수 <code>_seen</code>과 상수 <code>CENTRE_W</code>, <code>GLOBAL_CENTRE_W</code>, <code>SEARCH_LOOK_M</code>, <code>TIGHT_CLEAR_V</code>, <code>TIGHT_X</code>, <code>SMOOTH_CLEAR_V</code>는 예전 버전에서 남은 것입니다.</li><li><b>맨 위 설명글:</b> 수색을 “지나온 길에서 먼 곳부터”라고 쓴 문장은 예전 방식입니다. 실제로는 1초당 새로 보는 바닥을 씁니다.</li><li><b><code>win.g</code>의 단위:</b> 시간에 3 m/s를 곱해 m로 바꾼 값입니다. 점수에서 거리와 더하려고 그렇게 했습니다.</li><li><b><code>self.P</code>와 <code>obs.pos</code>:</b> <code>obs.pos</code>는 틀어지는 원래 값이고, <code>self.P</code>는 귀환 중 보정을 더한 값입니다.</li></ul>
</section>

{h("qa", "예상 질문", "발표에서 나올 만한 질문입니다")}
{qa()}
</section>
<section class="sources" aria-label="출처"><p class="ve-label">출처</p><p><code>agents/team1.py</code> (sha256 dc9899ceb7c0270d), 맥북 비행 기록 <code>mr32_rescue_easy_s40308</code>, <code>docs/slam_개발기록/r32_채택.md</code>, <code>rebuild</code> 브랜치의 발전 방향 가이드(시드 58). 페이지 형식: nicobailon/visual-explainer.</p></section>
</main></body></html>"""
(HERE / "r32_코드설명.src.html").write_text(PAGE, encoding="utf-8")
print(len(PAGE), "bytes", sorted({m for m in re.findall(r"def (\w+)\(", "\n".join(SRC))} - {n for _, fs in FN for n, _ in fs}))
