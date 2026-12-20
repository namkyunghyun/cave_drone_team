"""비전공자용 설명(r32_쉬운설명.src.html)을 만든다: 장면 -> 문제 -> 생각 -> 코드 순서. 움직이는 그림은 easy_sim.js.
실제 비행 그림은 드론이 직접 그린 지도(mr32 시드 40308)와 그 비행 기록으로 그린다(정답 지도 아님)."""
import base64, csv, hashlib, html, json, re, struct, zlib
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent; ROOT = HERE.parents[1]
RAW = (ROOT / "agents/team1.py").read_bytes()
assert hashlib.sha256(RAW).hexdigest()[:16] == "dc9899ceb7c0270d", "team1.py가 바뀌었음: 줄 번호를 다시 맞출 것"
SRC = RAW.decode().splitlines(); FIRST = (HERE / "r32_코드설명.src.html").read_text(encoding="utf-8")
fig = lambda i: re.search(rf'<figure[^>]*id="{i}".*?</figure>', FIRST, re.S).group(0)

# ---- 실제 비행: 드론이 그린 지도를 위에서 본 그림 + 지나간 길
rows = list(csv.DictReader(open(ROOT / "runs/slam/mr32_rescue_easy_s40308.csv"))); T = [[float(r["t"]), float(r["x"]), float(r["y"]), float(r["z"]), r["phase"]] for r in rows[::5]]
m = np.load(ROOT / "runs/slam/mr32_rescue_easy_s40308_map.npz"); L, c0 = m["L"], m["c0"]
P = np.array([t[1:3] for t in T]); a = np.floor((P.min(0) - 14) / .5).astype(int) - c0[:2]; b = np.floor((P.max(0) + 14) / .5).astype(int) - c0[:2]
a = np.maximum(a, 0); b = np.minimum(b, L.shape[:2]); Q = L[a[0]:b[0], a[1]:b[1]]
free, rock = (Q <= -3).sum(2), (Q >= 8).sum(2); im = np.full((*free.shape, 3), 226, "u1"); im[free > 0] = (255, 255, 255); im[(rock > 0) & (free == 0)] = (88, 96, 110)
px = im.transpose(1, 0, 2)[::-1]; chunk = lambda k, d: struct.pack(">I", len(d)) + k + d + struct.pack(">I", zlib.crc32(k + d))
PNG = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">2I5B", px.shape[1], px.shape[0], 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(b"".join(b"\0" + r.tobytes() for r in px), 9)) + chunk(b"IEND", b"")
X0, Y1 = (a[0] + c0[0]) * .5, (b[1] + c0[1]) * .5
REAL = {"t": [[t[0], round(t[1], 1), round(t[2], 1), round(t[3], 1), t[4]] for t in T], "x0": float(X0), "y1": float(Y1), "w": im.shape[0], "h": im.shape[1], "man": None}


def code(where, rows):
    """줄마다 왼쪽 코드, 오른쪽 우리말."""
    ind = min(len(SRC[i - 1]) - len(SRC[i - 1].lstrip()) for i, _ in rows); out = []
    for i, ko in rows:
        s = SRC[i - 1][ind:].split("  #")[0].rstrip(); assert s.strip(), i
        out.append(f'<div class="cl"><pre><span class="n">{i}</span>{html.escape(s)}</pre><p>{ko}</p></div>')
    return f'<div class="code"><p class="cap">코드에서는 <code>{where}</code></p>{"".join(out)}</div>'


def box(k, t): return f'<div class="bx {k}"><b>{dict(q="문제", a="우리 전략", s="이렇게 말하면 됩니다")[k]}</b><p>{t}</p></div>'
QA = lambda q, a: f'<div class="qa">{box("q", q)}{box("a", a)}</div>'
CTL = '<div class="ctl"><button type="button" data-play>멈춤</button><button type="button" data-reset>처음부터</button>%s</div>'
RATE = '<label>속도 <input type="range" data-rate min="0.4" max="5" step="0.2" value="%s" aria-label="재생 속도"></label>'
S = []
def sec(i, nav, head, *p): S.append((i, nav, head, "".join(x if re.match(r"<(p|div|figure|ul|ol)\b", x) else f"<p>{x}</p>" for x in p)))

sec("story", "1. 어떤 임무인가", "깜깜하고 지도도 없는 동굴에서 사람을 찾아 돌아와야 합니다",
 "드론은 동굴 밖 기지에서 출발합니다. 안으로 들어가 생존자를 찾고, 다시 기지로 돌아와 착륙하면 성공입니다. 아무도 조종하지 않습니다.",
 '<div class="two"><div><h3>드론이 아는 것</h3><ul><li>생존자가 있는 <b>좌표</b>(도전 과제에서는 20 m까지 틀림)</li><li>동굴 입구까지 가는 길</li><li>지금 센서에 보이는 것</li></ul></div><div><h3>드론이 모르는 것</h3><ul><li><b>동굴 지도</b>: 어느 길이 이어지는지</li><li><b>정확한 내 위치</b>: 동굴 안에는 GPS가 없음</li><li>천장이 얼마나 가까운지: 바로 위는 안 보임</li></ul></div></div>',
 "좌표를 알아도 길을 모르면 갈 수 없습니다. 건물 안에서 “북동쪽 50 m”만 듣고 방을 찾는 것과 같습니다. 그래서 드론은 <b>날면서 지도를 그리고, 그 지도로 길을 찾습니다.</b>",
 '<figure id="f-real"><div class="frame"><img id="realmap" alt="" hidden><canvas width="%d" height="%d" role="img" aria-label="실제 비행에서 드론이 그린 지도와 지나간 길"></canvas></div>%s<p class="live" id="r-say"></p><figcaption><span class="fig-n"></span><b>실제 비행입니다.</b> 흰 곳은 드론이 직접 확인한 빈 공간입니다. 주황 선이 들어간 길, 파란 선이 돌아온 길, 초록 점이 구조한 곳입니다. 280초 동안 약 780 m를 날았습니다.</figcaption></figure>' % (im.shape[0] * 3, im.shape[1] * 3, CTL % (RATE % "3")))

DRONE = '''<figure id="f-drone"><div class="frame"><svg class="ve-svg" viewBox="0 0 900 400" role="img" aria-label="옆에서 본 드론과 센서가 보는 범위">
<path class="wl" d="M0 22H900M0 378H900"/><text class="td" x="20" y="48">천장</text><text class="td" x="230" y="366">바닥</text>
<path class="lf" d="M400 186L800 -0V372L400 190ZM400 186L0 -0V372L400 190Z" opacity=".5"/><path class="lb" d="M400 188L790 22M400 188L800 110M400 188L800 188M400 188L800 270M400 188L760 378M400 188L10 22M400 188L0 110M400 188L0 188M400 188L0 270M400 188L40 378"/>
<path class="dn" d="M400 196V376"/><path class="de" d="M410 180L560 130A165 165 0 0 1 560 232Z"/>
<g class="dr"><rect x="366" y="160" width="68" height="20" rx="6"/><path d="M330 158H470M338 158V148M462 158V148M306 146H370M430 146H494"/><rect class="ld" x="386" y="181" width="28" height="14" rx="3"/></g>
<text class="tx mid" x="400" y="72">바로 위는 안 보입니다</text><text class="td mid" x="400" y="92">프로펠러가 빛을 가립니다</text>
<text class="tx" x="610" y="178">① LiDAR</text><text class="td" x="610" y="200">빛으로 사방의 거리를 잽니다</text><text class="tx" x="412" y="322">② 아래 거리 센서</text><text class="td" x="412" y="344">바닥까지의 높이</text><text class="tx halo" x="500" y="252">③ 생존자 탐지기</text><text class="td halo" x="500" y="274">앞쪽 6 m 안의 사람</text></svg></div>
<figcaption><span class="fig-n"></span>드론의 ‘눈’은 세 개입니다. 여기에 기울기와 움직임을 느끼는 센서(IMU)가 더 있습니다. 카메라는 쓰지 않습니다.</figcaption></figure>'''
sec("eye", "2. 드론의 눈, LiDAR", "빛을 쏘고, 돌아오는 시간으로 거리를 잽니다",
 "LiDAR(라이다)는 눈에 안 보이는 빛을 사방으로 쏩니다. 빛이 벽에 맞고 돌아오는 시간을 재면 벽까지 거리를 알 수 있습니다. 산에서 “야호”를 외치고 메아리로 거리를 짐작하는 것과 같습니다.", DRONE,
 "아래 그림에서 빛을 한 줄기씩 쏴 보겠습니다. <b>빛이 지나간 곳은 비어 있고, 멈춘 곳에는 벽이 있습니다.</b> 한 바퀴 돌면 드론 둘레의 모양이 드러납니다.",
 '<figure id="f-lidar"><div class="frame"><canvas width="1120" height="728" role="img" aria-label="LiDAR가 빛을 한 줄기씩 쏘아 주변을 알아내는 장면"></canvas></div>%s<figcaption><span class="fig-n"></span>회색은 아직 모르는 곳, 흰색은 빈 곳, 검은색은 벽입니다. 위에서 본 설명용 그림입니다. 실제 드론은 위아래까지 4,096줄기를 0.1초마다 쏩니다.</figcaption></figure>' % (CTL % ""),
 box("s", "LiDAR는 빛이 벽에 맞고 돌아오는 시간으로 거리를 잽니다. 빛이 지나간 곳은 비어 있고 멈춘 곳은 벽이니까, 이걸 모으면 지도가 됩니다."))

LOOP = [("지도 그리기", "self._sense(obs)", 1241, "v-map"), ("갈 곳과 길 정하기 (2초마다)", "self._plan(obs, pos)", 1309, "v-goal"), ("길 위 조금 앞을 겨누기", "carrot = self._carrot(pos)", 1338, "v-carrot"), ("벽이 가까우면 줄이기", "v, fwd, near = self._limit(obs, v)", 1349, "v-lim"), ("속도 명령 내보내기", "return Command(vel=v, yaw_rate=yaw_rate)", 1458, "v-v")]
for _, s, i, _ in LOOP: assert s in SRC[i - 1], i
sec("all", "3. 전체가 움직이는 모습", "보고, 정하고, 움직이기를 1초에 열 번 되풀이합니다",
 "LiDAR 하나로 어떻게 사람을 찾는지 먼저 통째로 보겠습니다. 위쪽 길은 생존자와 가까워 보이지만 <b>막다른 길</b>입니다. 드론이 어떻게 하는지 보세요.",
 '<figure id="f-mission"><div class="frame"><canvas width="1400" height="728" role="img" aria-label="작은 동굴에서 탐사, 구조, 귀환하는 드론"></canvas></div><p class="live"><b id="m-t"></b> <span id="m-say"></span></p>' + CTL % (RATE % "1.4" + '<label><input type="checkbox" id="o-ray" checked> LiDAR 빛</label><label><input type="checkbox" id="o-truth"> 진짜 동굴 비춰 보기</label>')
 + '<div class="stp">' + "".join(f'<div data-st><b>{k + 1}. {t}</b><code>{html.escape(s)}</code><span class="n">{i}줄</span><em id="{v}"></em></div>' for k, (t, s, i, v) in enumerate(LOOP)) + '</div><figcaption><span class="fig-n"></span>주황 칸은 ‘모르는 곳과 맞닿은 경계’, 굵은 선은 계획한 길, 동그라미는 지금 겨누는 점입니다. 아래 다섯 줄이 실제 코드의 뼈대이고, 오른쪽 값이 지금 이 순간의 상태입니다. 실제 규칙을 줄여 만든 2차원 설명용 그림입니다.</figcaption></figure>',
 "코드는 1,491줄이지만 <b>뼈대는 이 다섯 줄</b>입니다. 나머지는 이 다섯 가지를 잘하기 위한 내용입니다. 이제 하나씩 보겠습니다.",
 box("s", "드론은 0.1초마다 LiDAR로 주변을 보고 지도를 고칩니다. 2초마다 갈 곳과 길을 다시 정하고, 매번 벽과의 거리에 맞춰 속도를 조절합니다."))

sec("map", "4. 지도 그리기", "한 번 본 것은 믿지 않고, 점수로 쌓습니다",
 QA("프로펠러 바람이 먼지를 일으킵니다. LiDAR 빛이 먼지에 맞으면 없는 벽이 있는 것처럼 보입니다. 실제로 이 가짜 벽 때문에 비행마다 수십 번씩 급하게 멈췄습니다.", "동굴을 50 cm 크기의 칸으로 나누고 칸마다 <b>점수</b>를 줍니다. 빛이 지나가면 3점을 빼고, 부딪히면 8점을 더합니다. 여러 번 본 결과를 모아서 판단합니다."),
 '<figure id="f-vox"><div class="frame vx"><div id="vx"></div><p class="live" id="vx-say"></p></div><div class="ctl"><button type="button" id="b-beam">빛 쏘기</button><button type="button" id="b-dust">먼지에 부딪히기</button><button type="button" id="b-clr">지우기</button></div><figcaption><span class="fig-n"></span>직접 눌러 보세요. 8점 이상이면 바위, −3점 이하면 빈 곳, 그 사이는 ‘모름’입니다. 먼지로 생긴 8점은 빛이 네 번 지나가면 지워집니다.</figcaption></figure>',
 code("VoxelMap.integrate", [(232, "빛이 지나간 칸은 −3, 부딪힌 칸은 +8로 정합니다."), (235, "한 번 둘러볼 때 같은 칸은 한 번만 셉니다."), (236, "점수를 더하고, −20~40을 넘지 않게 자릅니다. 그래야 틀렸을 때 고칠 수 있습니다.")]),
 "더하는 점수가 더 큰 이유는 안전 때문입니다. 벽이 있는데 없다고 믿으면 부딪히지만, 없는데 있다고 믿으면 잠깐 돌아갈 뿐입니다.",
 box("s", "한 번 본 것은 먼지일 수도 있어서, 칸마다 점수를 쌓아 여러 번 확인된 것만 믿습니다. 벽은 빨리 믿고, 지우는 것은 천천히 합니다."))

sec("goal", "5. 어디로 갈까", "아는 곳의 끝으로 가면 지도가 넓어집니다",
 QA("생존자 쪽으로 곧장 날면 벽에 막힙니다. 길이 어디로 이어지는지도 모릅니다. 처음에는 두 곳 사이를 오가거나 같은 방을 맴돌며 시간을 버렸습니다.", "지도에서 <b>‘빈 곳’과 ‘모르는 곳’이 맞닿은 경계</b>를 찾습니다. 이것을 <b>프런티어</b>라고 부릅니다. 여러 개면 점수를 매겨 가장 좋은 곳으로 갑니다."),
 '<figure id="f-goal"><div class="frame"><canvas width="1240" height="910" role="img" aria-label="갈림길에서 프런티어 후보를 비교하는 장면"></canvas></div><div class="ve-table"><table><thead><tr><th>후보</th><th>가는 비용</th><th>생존자까지 남은 거리</th><th>좁은 틈 벌점</th><th>합계</th></tr></thead><tbody id="g-tab"></tbody></table></div><figcaption><span class="fig-n"></span>갈림길에서 멈춰 본 장면입니다. 합계가 <b>가장 낮은</b> 곳으로 갑니다.</figcaption></figure>',
 "주유소를 고를 때와 비슷합니다. ‘여기서 주유소까지’와 ‘주유소에서 목적지까지’를 더해 짧은 쪽을 고르는 것입니다. 여기에 벌점을 더합니다. <b>천장 쪽 높은 곳, 좁은 틈, 이미 오래 머문 곳</b>은 헛걸음일 때가 많아서 뒤로 미룹니다.",
 code("_plan", [(768, "비용 + 남은 거리 + 높은 곳 벌점을 더합니다."), (769, "좁은 틈이면 벌점을 더합니다."), (772, "그 근처에서 60초 넘게 있었으면 벌점을 더합니다."), (785, "지금 목표보다 5점 넘게 좋을 때만 바꿉니다. 두 곳을 오가는 일을 막습니다.")]),
 "막다른 길에 들어가면 그 앞의 프런티어가 사라집니다. 그러면 <b>기억해 둔 다른 프런티어</b>가 가장 좋은 점수가 되어 저절로 되돌아 나옵니다. 3번 그림에서 본 장면입니다.",
 box("s", "아는 곳과 모르는 곳의 경계를 프런티어라고 하는데, 거기로 가면 지도가 넓어집니다. 가는 비용과 생존자까지 남은 거리를 더해서 가장 낮은 곳으로 갑니다."))

sec("path", "6. 어떤 길로 갈까", "짧은 길이 아니라 빨리 도착하는 길을 고릅니다",
 QA("가장 짧은 길은 대개 벽에 바짝 붙은 길입니다. 벽 옆에서는 속도를 줄여야 하니 오히려 늦습니다.", "길을 <b>거리 대신 걸리는 시간</b>으로 비교합니다. 벽과 가까운 칸은 시간이 최대 1.8배 걸린다고 계산합니다. 내비게이션이 막히는 지름길 대신 넓은 도로를 알려 주는 것과 같습니다."),
 fig("pathf"), "길을 찾는 방법은 <b>다익스트라</b>입니다. 물을 부으면 가까운 곳부터 차례로 젖듯이, 드론 자리에서 시작해 가까운 칸부터 ‘여기까지 몇 초’를 적어 나갑니다. 다 적으면 어느 프런티어든 몇 초 걸리는지 바로 알 수 있습니다.",
 code("slowdown, time_search", [(269, "벽까지 거리에 따라 몇 배 느려지는지 정합니다."), (291, "칸에서 칸으로 가는 비용 = 시간 × 느려지는 정도입니다."), (295, "다익스트라를 돌려 모든 칸까지의 시간을 구합니다.")]),
 box("s", "거리가 아니라 시간으로 길을 비교합니다. 벽 옆은 느리게 날아야 하니까 조금 돌아도 넓은 길이 더 빠를 수 있습니다. 계산에는 다익스트라를 씁니다."))

sec("fly", "7. 어떻게 따라갈까", "길 위의 4 m 앞을 계속 쫓아갑니다",
 QA("길의 점마다 들르면 매번 멈추게 됩니다.", "길 위에서 <b>항상 4 m 앞의 점</b>을 겨눕니다. 말 앞에 매단 당근처럼, 다가가면 점도 앞으로 갑니다. 그래서 멈추지 않고 부드럽게 납니다."),
 "속도는 <b>점까지 거리 × 0.8</b>입니다. 4 m면 3.2가 되어 최고 속도인 초속 3 m로 날고, 1 m 남으면 0.8로 느려집니다. 가까울수록 천천히 가는 이 방식이 <b>P 제어</b>입니다.",
 code("_carrot, step", [(1124, "4 m 앞을 먼저 겨누고, 안 되면 2 m, 1 m로 당깁니다."), (1126, "그 점까지 벽이 없는지 확인합니다. 굽은 길에서 벽을 자르고 가지 않게 합니다."), (1343, "속도 = 0.8 × (겨누는 점 − 내 위치)입니다.")]),
 box("s", "길 위의 4 m 앞을 계속 쫓아갑니다. 속도는 그 점까지 거리에 0.8을 곱해서, 멀면 빠르고 가까우면 느립니다. 이것이 P 제어입니다."))

sec("safe", "8. 부딪히지 않기", "멈출 수 있는 속도로만 납니다",
 QA("지도는 조금씩 틀릴 수 있습니다. 초속 2 m보다 세게 부딪히면 드론이 부서져 실패합니다.", "속도를 내보내기 직전에 <b>방금 본 LiDAR</b>로 한 번 더 확인합니다. 앞의 벽까지 거리 안에서 <b>멈출 수 있는 속도</b>까지만 냅니다. 운전할 때 앞차와 가까우면 속도를 줄이는 것과 같습니다."),
 '<figure id="f-brake"><div class="frame"><canvas width="1400" height="308" role="img" aria-label="벽에 다가가며 속도를 줄이는 드론"></canvas></div>%s<figcaption><span class="fig-n"></span>벽이 2.1 m보다 가까워지면 줄이기 시작해 0.6 m 앞에서 거의 멈춥니다. 실제 코드와 같은 식입니다.</figcaption></figure>' % (CTL % (RATE % "0.8")),
 code("_limit", [(1190, "앞 벽까지 거리로, 멈출 수 있는 최고 속도를 구합니다."), (1212, "옆에 벽이 있으면 그 벽으로 다가가는 속도만 뺍니다. 나란히 나는 것은 빨라도 됩니다."), (1220, "벽이 50 cm 안이면 반대쪽으로 밀어냅니다.")]),
 "<b>더 위험한 것은 천장입니다.</b> LiDAR는 바로 위를 못 봅니다. 게다가 천장 가까이 가면 프로펠러가 공기를 빨아들여 드론이 천장에 달라붙습니다. 개발하면서 겪은 추락은 대부분 이 때문이었습니다. 그래서 위아래 규칙을 따로 두었습니다.", fig("vert"),
 code("step", [(1364, "시킨 것보다 빨리 올라가면 천장에 빨려 가는 중입니다."), (1365, "바로 최대 속도로 내려갑니다."), (1395, "위가 비었는지 모르면 초속 0.3 m로만 올라갑니다.")]),
 box("s", "앞에 벽이 있으면 멈출 수 있는 속도로만 납니다. LiDAR가 바로 위를 못 보기 때문에, 위가 비었다고 확인되지 않으면 아주 천천히 올라갑니다."))

sec("search", "9. 좌표가 틀렸다면", "아직 안 본 바닥을 가장 많이 볼 수 있는 곳부터 갑니다",
 QA("도전 과제에서는 알려 준 좌표가 20 m까지 틀립니다. 가 봐도 사람이 없습니다. 탐지기는 앞쪽 6 m만 봅니다.", "탐지기로 <b>이미 본 바닥을 기억</b>합니다. 그리고 ‘<b>새로 볼 바닥 ÷ 걸리는 시간</b>’이 가장 큰 자리로 갑니다. 잃어버린 열쇠를 찾을 때, 아직 안 본 넓은 곳부터 보는 것과 같습니다."), fig("sear"),
 code("_plan", [(713, "자리마다 새로 볼 수 있는 바닥 칸을 셉니다."), (714, "가는 시간과 둘러보는 4초로 나눕니다."), (715, "값이 가장 큰 자리를 고릅니다.")]),
 "한 자리에서 7초가 지나거나 같은 자리를 세 번째 고르면 포기하고 다른 곳을 봅니다. 끝없이 맴돌다 실패한 비행을 보고 넣은 규칙입니다.",
 box("s", "이미 본 바닥을 기억해 두고, 시간당 새 바닥을 가장 많이 볼 수 있는 곳으로 갑니다. 같은 곳에서 맴돌면 포기하고 옮깁니다."))

sec("home", "10. 돌아오기", "그려 둔 지도로 내 위치를 고치며 돌아옵니다",
 QA("동굴에는 GPS가 없어서 움직임을 더해 위치를 짐작합니다. 눈을 감고 걸음 수로 위치를 맞히는 것과 같아서, 오래 날수록 몇 m씩 틀어집니다. 틀린 위치로 지도를 계속 그리면 같은 벽이 두 번 그려져, 돌아오는 길이 막힌 것처럼 보였습니다.", "생존자를 구조하면 <b>지도를 더 그리지 않습니다.</b> 대신 지금 보이는 벽을 지도의 벽에 겹쳐 봅니다. 가장 잘 겹치는 자리가 진짜 내 위치입니다. 투명 종이 두 장을 겹쳐 맞추는 것과 같습니다."), fig("mat"),
 code("step, _map_update, _match", [(1271, "생존자에게 2.7 m 안으로 가면 ‘귀환’으로 바꿉니다."), (533, "귀환 중이면"), (534, "지도를 그리지 않습니다."), (517, "밀어 본 자리마다 벽이 얼마나 잘 겹치는지 점수를 냅니다."), (528, "찾은 만큼 내 위치를 고칩니다.")]),
 "길은 구조한 순간 지도 전체에서 가장 빠른 길을 한 번 계산합니다. 6번과 같은 방법입니다. 올 때 들렀던 막다른 길은 빼고 바로 나옵니다.",
 box("s", "오래 날면 위치 짐작이 틀어집니다. 그래서 돌아올 때는 지도를 굳혀 놓고, 지금 보이는 벽을 지도에 겹쳐 보며 제 위치를 고칩니다."))

sec("land", "11. 착륙", "바닥에 닿은 것을 확인한 뒤에 착륙합니다",
 QA("착륙 명령을 내리면 그때부터 드론은 자리를 잡지 않습니다. 공중에서 명령했더니 옆으로 2 m까지 밀린 적이 있습니다.", "먼저 <b>스스로 아래로 눌러 앉습니다.</b> 바닥에 닿은 것을 두 번 연속 확인한 다음에 명령을 내립니다."), fig("landf"),
 code("step", [(1329, "누르는 중인데 바닥 거리 값이 없으면 닿은 것입니다. 너무 가까우면 센서가 값을 못 주기 때문입니다."), (1330, "연속으로 몇 번 닿았는지 셉니다."), (1332, "두 번이면 착륙을 명령합니다.")]),
 box("s", "착륙 명령 뒤에는 자리를 못 잡기 때문에, 먼저 눌러 앉아서 바닥에 닿은 것을 확인한 다음 명령합니다."))

sec("sum", "12. 한 장으로 정리", "문제마다 전략이 있고, 전략마다 코드가 있습니다",
 '<div class="ve-table"><table><thead><tr><th>문제</th><th>전략</th><th>코드</th></tr></thead><tbody>' + "".join(f"<tr><td>{a}</td><td><b>{b}</b></td><td><code>{c}</code></td></tr>" for a, b, c in [
  ("지도가 없다", "LiDAR로 칸마다 점수를 쌓아 그린다", "_sense, VoxelMap"), ("길을 모른다", "아는 곳의 끝(프런티어)으로 간다", "Window, _plan"), ("벽 옆은 느리다", "시간이 가장 짧은 길을 찾는다", "time_search"), ("멈칫거린다", "4 m 앞을 쫓아간다", "_carrot"), ("부딪히면 끝이다", "멈출 수 있는 속도로만 난다", "_limit"), ("천장이 안 보인다", "모르면 천천히 오르고, 빨리면 내려온다", "step"), ("좌표가 틀릴 수 있다", "안 본 바닥이 많은 곳부터 본다", "_faced, _plan"), ("내 위치가 틀어진다", "지도를 굳히고 벽을 겹쳐 맞춘다", "_match, _zfix"), ("착륙하다 밀린다", "눌러 앉은 뒤 확인하고 명령한다", "step")]) + "</tbody></table></div>",
 "<b>결과:</b> 첫 버전은 한 번 다녀오는 데 841~973초가 걸렸습니다. 지금은 좌표가 정확할 때 평균 약 291초입니다(윈도우에서 92번 비행). 좌표가 20 m 틀린 경우까지 모두 189번 날려 실패가 없었습니다. 빨리 나는 것보다 <b>헛걸음을 없앤 것</b>이 시간을 크게 줄였습니다.", fig("phase"),
 '<div class="bx s"><b>1분 설명</b><p>저희 드론은 지도 없이 동굴에 들어가 사람을 찾아옵니다. LiDAR로 사방의 거리를 재서 50 cm 칸마다 빈 곳인지 벽인지 점수로 쌓아 지도를 만듭니다. 아는 곳과 모르는 곳의 경계를 프런티어라고 하는데, 가는 비용과 생존자까지 남은 거리를 더해 가장 좋은 프런티어로 갑니다. 길은 거리가 아니라 시간이 가장 짧은 길을 다익스트라로 찾습니다. 날 때는 길 위 4 m 앞을 쫓아가고, 매 0.1초마다 지금 보이는 벽에 맞춰 멈출 수 있는 속도로 줄입니다. 구조한 뒤에는 지도를 굳히고, 보이는 벽을 지도에 겹쳐 위치를 고치면서 가장 빠른 길로 돌아와 착륙합니다.</p></div>',
 '<p>더 자세히 보려면: <a href="r32_코드설명.html">그림 중심 설명(다이어그램 14개)</a>, <a href="r32_코드읽기.html">핵심 코드 줄별 설명과 세부 전략 전체</a></p>')

CSS = re.search(r"<style>(.*?)</style>", FIRST, re.S).group(1) + """
canvas{display:block;width:100%;height:auto}#f-real .frame{background:#e2e2e2}#f-real canvas{max-height:72vh;width:auto;max-width:100%;margin:auto}
.two,.qa{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:var(--s-4);margin:var(--s-4) 0}.two>div,.bx{border:1px solid var(--border);border-radius:var(--r-2);background:var(--surface);padding:var(--s-4)}.two h3{margin:0 0 var(--s-2)}.two ul{margin:0;padding-left:1.2em}
.bx p{margin:0}.bx>b{display:block;margin-bottom:var(--s-1)}.bx.q>b{color:var(--risk)}.bx.a>b{color:var(--accent)}.bx.s{border-color:var(--border-bright);margin:var(--s-5) 0;max-width:75ch}
.ctl{display:flex;flex-wrap:wrap;align-items:center;gap:var(--s-3);margin:var(--s-3) 0;font-size:var(--t-small)}.ctl button{font:600 var(--t-small)/1 var(--font-body);padding:10px 16px;border:1px solid var(--border-bright);border-radius:var(--r-2);background:var(--surface);color:var(--text);cursor:pointer}.ctl label{display:flex;align-items:center;gap:var(--s-2)}
.live{min-height:1.7em;margin:var(--s-2) 0}
.stp{display:grid;gap:2px;margin:var(--s-3) 0}.stp>div{display:grid;grid-template-columns:minmax(190px,1.1fr) minmax(0,1.6fr) 4.5em minmax(130px,.8fr);gap:var(--s-3);align-items:baseline;padding:8px 12px;border-left:3px solid var(--border);background:var(--surface);font-size:var(--t-small)}.stp>.on{border-color:var(--accent);background:var(--accent-dim)}.stp code{overflow-wrap:anywhere}.stp em{font-style:normal;text-align:right}.n{color:var(--text-dim)}
.code{margin:var(--s-5) 0}.code .cap{margin:0 0 var(--s-2);font-weight:600}.cl{display:grid;grid-template-columns:minmax(0,1.25fr) minmax(0,1fr);gap:var(--s-4);border-top:1px solid var(--border);padding:var(--s-3) 0;align-items:center}.cl pre{margin:0;font-size:13px;line-height:1.6;white-space:pre-wrap;overflow-wrap:anywhere}.cl .n{margin-right:1em;user-select:none}.cl p{margin:0}
.vx{padding:var(--s-5)}#vx{display:grid;grid-template-columns:repeat(9,minmax(0,1fr));gap:4px}#vx i{font-style:normal;text-align:center;padding:14px 0;border:1px solid var(--border-bright);background:var(--border)}#vx b,#vx small{display:block}#vx small{font-size:14px}#vx .fr{background:var(--bg)}#vx .rk{background:var(--text);color:var(--bg)}#vx .hot{outline:3px solid var(--accent)}
.wl{stroke:var(--text);stroke-width:5;fill:none}.lf{fill:var(--accent-dim)}.lb{stroke:var(--accent);stroke-width:1.3;fill:none;opacity:.6}.dn{stroke:var(--ok);stroke-width:3;stroke-dasharray:7 5;fill:none}.de{fill:var(--warn);opacity:.28}.dr rect{fill:var(--surface);stroke:var(--text);stroke-width:2.5}.dr path{stroke:var(--text);stroke-width:3.5;fill:none}.dr .ld{fill:var(--accent)}
@media(max-width:760px){.cl{grid-template-columns:1fr;gap:var(--s-1)}.stp>div{grid-template-columns:1fr auto}.stp code{grid-column:1/-1;grid-row:2}.stp .n{display:none}#vx small{font-size:12px}}
"""
JS = (HERE / "easy_sim.js").read_text(encoding="utf-8")
PAGE = f"""<!doctype html>
<html lang="ko" data-register="blueprint"><head><title>동굴 구조 드론, 쉽게 이해하기</title><link rel="stylesheet" href="kit.css" data-ve-kit><style>{CSS}</style></head>
<body><nav class="ve-toc" aria-label="목차" data-layout="side"><div>{"".join(f'<a href="#s-{i}">{n}</a>' for i, n, *_ in S)}</div><span class="pos"></span></nav>
<main><header><p class="eyebrow">동굴 구조 드론 · 최종 r32</p><h1>드론은 어떻게 처음 보는 동굴에서 사람을 찾아올까요?</h1>
<p class="lead">코드를 몰라도 읽을 수 있습니다. <b>드론이 움직이는 모습을 먼저 보고</b>, 어떤 문제가 있었고 어떻게 풀었는지, 그 답이 코드 어디에 있는지 차례로 봅니다.</p></header>
{"".join(f'<section id="s-{i}"><p class="ve-label">{n}</p><h2>{h}</h2>{b}</section>' for i, n, h, b in S)}
</main><script>const REAL={json.dumps(REAL)};document.getElementById("realmap").src="data:image/png;base64,{base64.b64encode(PNG).decode()}";</script><script>{JS}</script></body></html>"""
(HERE / "r32_쉬운설명.src.html").write_text(PAGE, encoding="utf-8"); print(len(S), "장", im.shape, round(len(PAGE) / 1e6, 2), "MB")
