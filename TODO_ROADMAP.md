# 우리 팀 할 일 로드맵 (쉬운 버전)

> 처음 받은 가이드라인(메모)과 최종 코드/문서(README, `docs/student_guide.md`)를 합쳐서
> "지금 뭐부터 하면 되는지"를 순서대로 정리한 문서입니다.

---

## 0. 한눈에 보기

```
[준비]  STEP 0  환경 확인 + 데모 보기                 (30분)
[50점]  STEP 1  키보드로 완주하고 기록 남기기          (1~2시간)
        STEP 2  기록 → 경유점 → PID로 자동 비행         (반나절)
[50점]  STEP 3  GPS로 동굴 입구까지                     (SLAM 시작)
        STEP 4  LiDAR로 지도 만들기 (Mapping)
        STEP 5  벽 피하며 안전 비행 (Short-term planning)
        STEP 6  A*로 목표까지 + 귀환 (Long-term planning)
[마무리] STEP 7  여러 시드 테스트, 랩타임 줄이기, 뷰어 꾸미기, 보고서
```

**원칙: 한 단계가 "확인 기준"을 통과해야 다음 단계로 간다.**

---

## 1. 처음 메모 vs 최종 코드 — 뭐가 바뀌었나

| 처음 메모 | 최종 코드/가이드에서는 | 우리가 할 일 |
|---|---|---|
| Three.js 뷰어 만들기 | **이미 만들어져 있음** (`viewer/`) | 새로 만들 필요 없음. 우리 에이전트의 `debug()`로 경로/지도를 예쁘게 그리는 쪽으로 "미적 점수" 챙기기 |
| 동굴, 센서, 랩타임 채점 제공 | 그대로 제공됨 (`cavesim/`) | `cavesim/`은 **수정 금지**, 읽기만 |
| 물리(뒤집힘 등) 구현되어 있나? | **구현됨.** 2 m/s 넘게 박으면 추락, 75° 넘게 기울면 추락, 벽 근처 난류, 천장에 빨려 붙음 | 속도 욕심 내면 추락 → 속도와 벽 거리 조절이 핵심 |
| 드론 3대로 전략 비교 | **과제는 드론 1대** (`--drones 1`) | 전략 비교는 "같은 맵을 다른 코드/시드로 여러 번 돌려서" 함 |
| 출발/목적지 좌표 제공 | `info["base"]`, `info["target"]`로 제공 | 좌표는 알지만 길(지도)은 LiDAR로 직접 알아내야 함 |
| 맵 파일 읽어서 추천 좌표 뽑기 | **에이전트가 `maps/` 파일을 읽는 것은 금지** | 경로는 키보드로 직접 날려서 기록 (STEP 1~2), 이후는 실시간 SLAM |
| 반환점 찍고 원점 복귀 랩타임 | 생존자 3 m 안 접근 → 기지 3 m 안 **착륙**까지 시간 | 착륙(`land`)까지 해야 성공 |
| 배터리 제한 | 미션 1200 s / 배터리 1200 s | 빨리 날수록 배터리 더 닳음 |

**참고 기록:** 교수님 데모(vDEMO, `agents/planner.py`) 랩타임 중앙값 약 395 s. 읽고 아이디어만 얻고 **복사 금지**.

---

## 2. 현재 우리 상태 (2026-11-27 확인)

- [x] 코드 최신 상태: 로컬 `main`이 최신 커밋(`40ea3ba`)까지 받아져 있음
- [x] `cave-drone` conda 환경 설치되어 있음
- [ ] 키보드 완주 기록: `runs/`에 기록 28개가 있지만 **모두 26초 이하로 짧고, 생존자까지 간 기록이 없음** → STEP 1부터 다시
- [ ] `agents/pid_follower.py`의 PID TODO 아직 비어 있음 (`KP, KI, KD = 0`)

즉, **"1. 최근 push 돌아가게 만들기"는 거의 끝났고, 지금 할 일은 STEP 0 확인 → STEP 1(키보드 완주)입니다.**

---

## 3. 매번 실행 전에 (공통)

**Miniforge Prompt**를 열고:

```
cd /d C:\work\cave-drone-sim
conda activate cave-drone
```

- 줄 앞이 `(cave-drone)`이 되면 OK
- 끝낼 때는 항상 `Ctrl+C` (안 끄고 다시 실행하면 포트 오류)

---

## STEP 0. 환경 확인 + 데모 보기 (준비)

**목표:** 시뮬레이터가 잘 도는지, 최종적으로 뭘 만들어야 하는지 눈으로 보기.

```
python -m cavesim.check
python -m cavesim.run --agent agents.planner --map rescue_easy --drones 1 --lidar lite --wait
```

- 브라우저에 동굴 + 드론이 나오고, 드론이 혼자 들어갔다 나오면 OK
- 왼쪽 위 `시간`, 화면 가운데 최종 점수 확인
- 센서 창(LiDAR, IMU, 고도, 위치 추정)도 하나씩 열어 보기 → "드론이 받는 값"이 뭔지 감 잡기

✅ **확인 기준:** 데모가 `success: true`로 끝나는 것을 봄

---

## STEP 1. 키보드로 완주하고 기록 남기기 (50점 파트 ①)

**목표:** 사람이 직접 날려서 "날 수 있는 경로"를 파일로 남기기.

```
python -m cavesim.run --agent agents.manual --map rescue_easy --drones 1 --lidar lite --wait
```

| 키 | 동작 |
|---|---|
| ↑ / ↓ | 앞 / 뒤 |
| ← / → | 회전 |
| A / D | 옆으로 |
| W / S | 위 / 아래 |
| Shift | 2배 속도 (**좁은 곳에서는 쓰지 말 것**) |
| L | 착륙 (다시 못 뜸!) |

**팁**
- 먼저 뷰어 창을 한 번 클릭해야 키가 먹음
- `V` 키로 1인칭 화면을 크게 보면 조종이 쉬움
- 생존자(회색 팔면체) 근처까지 가면 기록의 `survivor`가 `true`가 됨
- 기지(출발점)로 돌아와서 `L`로 착륙
- **천천히** 날아도 됨. 여기서는 랩타임보다 "벽에 안 닿는 깨끗한 경로"가 중요

기록은 자동으로 `runs\manual_날짜_시각.jsonl`에 쌓입니다.

✅ **확인 기준:** 터미널에 `success: true` 1회. 그때의 jsonl 파일 이름을 메모해 두기

---

## STEP 2. 기록 → 경유점 → PID 자동 비행 (50점 파트 ②)

**목표:** STEP 1 경로를 사람 없이 PID로 따라가기.

### 2-1. 기록을 경유점으로 바꾸기
```
python -m agents.waypoints runs\manual_(STEP1에서 성공한 파일).jsonl
```
→ `runs\route.json` 생성 (2 m마다 점 하나, `--step 3`으로 간격 변경 가능)

### 2-2. 우리 팀 파일 만들기
```
copy agents\pid_follower.py agents\team1_pid.py
```

### 2-3. PID 채우기 (`agents/team1_pid.py`의 `PID.update()`)

PID를 한 줄로: **"목표까지 남은 거리(오차)를 보고 속도를 정한다."**

```python
def update(self, error, dt):
    p = self.kp * error                                   # P: 멀면 빠르게
    self.integral = np.clip(self.integral + error * dt,
                            -self.i_limit, self.i_limit)
    i = self.ki * self.integral                           # I: 계속 한쪽으로 밀리면 보정
    d = np.zeros(3)
    if self.prev_error is not None and dt > 0:
        d = self.kd * (error - self.prev_error) / dt      # D: 흔들림 줄이기
    self.prev_error = error
    return p + i + d
```

### 2-4. 게인 맞추기 (순서대로)
1. `KP`만 넣기 (예: 0.8) → `KI = KD = 0`
2. 경유점 근처에서 왔다 갔다 흔들리면 → `KD` 조금 추가
3. 한쪽으로 계속 밀리면 → `KI` 조금 추가
4. 매번 `runs\pid_log.csv`를 엑셀/matplotlib으로 그려서 오차가 줄어드는지 확인

```
python -m cavesim.run --agent agents.team1_pid --map rescue_easy --drones 1 --lidar lite
```

### 2-5. 다른 시드로 해 보기
```
python -m cavesim.run --agent agents.team1_pid --map rescue_easy --drones 1 --lidar lite --seed 1
```
→ 아마 실패하거나 벽에 긁힐 것. **왜?** 오도메트리(위치 추정) 오차가 시드마다 다르기 때문.
이 "왜 실패하는지"가 보고서 포인트이고, 그래서 STEP 3부터 SLAM이 필요함.

✅ **확인 기준:** 기록한 시드에서 `success: true` + pid_log 그래프 + 다른 시드 실패 이유 설명

---

## STEP 3~6. SLAM으로 만들기 (50점 파트)

이제부터는 **기록한 경로 없이**, 날면서 지도를 만들고 길을 찾습니다.
`agents/template.py`를 `agents/team1.py`로 복사해서 시작.

```
copy agents\template.py agents\team1.py
python -m cavesim.run --agent agents.team1 --map rescue_easy --drones 1 --lidar lite
```

처음 메모의 구조와 연결하면:

```
SLAM
 ├─ Localization (내 위치)  → obs.pos (오도메트리) + 동굴 밖에선 obs.gps
 ├─ Mapping (지도)          → STEP 4
 └─ Planning
      ├─ Short-term (주변 변화 대응, 벽 피하기) → STEP 5
      └─ Long-term  (처음~끝 전체 경로)        → STEP 6
```

### STEP 3. GPS로 동굴 입구까지
- 동굴 밖에서는 `obs.gps`가 나옴 → `info["entrance_route"]`를 따라 입구까지
- STEP 2의 PID를 그대로 재사용

✅ 시드 10개 모두 입구 도착, 충돌 0

### STEP 4. 지도 만들기 (Mapping)
- `body_to_odom(obs, obs.lidar)`로 LiDAR 점을 지도 좌표로 바꾸기
- 3D 격자(예: 0.3~0.5 m 칸)에 "벽이 있음/없음"을 쌓기
- 한 번 본 점을 바로 벽으로 확정하지 말고 **여러 번 관측해서 확률로** (먼지 가짜 점 때문)
- `debug()`로 뷰어에 그려 보기

✅ 뷰어의 동굴 벽과 내 지도가 겹쳐 보임

### STEP 5. 안전 비행 (Short-term planning)
- 가까운 벽까지 거리를 보고, 가까우면 속도를 줄이거나 반대로 밀어내기
- 벽에서 1.2 m 안은 난류 / 천장 0.8 m 안은 빨려 붙음 → 그 안으로 잘 안 들어가게
- 최대 속도 3 m/s이지만, 2 m/s 넘게 박으면 추락

✅ 입구에서 50 m 들어가는 동안 충돌 0

### STEP 6. 목표까지 가고 돌아오기 (Long-term planning)
- 지도 위에서 A*로 `info["target"]`까지 경로 찾기
- 아직 모르는 곳은 "프런티어(지도 끝)"를 향해 탐사
- **목표 방향으로 직진하지 말 것** (가까워 보이는 쪽이 막다른 길인 경우 많음)
- 생존자 3 m 안 → 지나온 길(breadcrumb) 또는 지도로 되돌아오기
- 동굴 밖으로 나오면 GPS로 위치 다시 맞추고 기지에 착륙

✅ `success: true`

---

## STEP 7. 마무리 (점수 올리기)

1. **여러 시드 테스트** — `docs/student_guide.md` 3장의 `eval.py`로 시드 0~9 돌리고 표 만들기
2. **랩타임 줄이기** — 넓은 곳은 빠르게, 좁은 곳은 느리게 (속도를 벽 거리에 맞춰 바꾸기)
3. **도전 과제** — `--target-error 20` (목표 좌표가 20 m 틀릴 수 있음 → `obs.detections`로 주변 탐색)
4. **뷰어 미적 점수** — `debug()`로 계획 경로, 지도, 현재 모드를 깔끔하게 표시. 시연 영상 녹화
5. **보고서** — 설계, 실패 사례(리플레이/로그 캡처), 시드별 결과표

**평가 예시 (교수님이 조정 가능)**

| 항목 | 비중 |
|---|---|
| 기본 성공률 (숨긴 시드 10개) | 40% |
| 랩타임 | 15% |
| 도전 과제 (오차 20 m) | 15% |
| 보고서 | 25% |
| 코드 가독성 | 5% |

---

## 4. 하면 안 되는 것 (감점/실격)

- 에이전트 코드에서 `maps/` 아래 파일 읽기 (`truth.json`, `mesh.npz` 등 — 정답 들어 있음)
- `cavesim/` 내부 접근/수정
- `agents/planner.py`(데모) 복사 — 읽고 아이디어만 OK, 쓴 아이디어는 보고서에 출처 표기

---

## 5. 지금 당장 할 일 (오늘)

1. Miniforge Prompt 열고 [3. 매번 실행 전에](#3-매번-실행-전에-공통) 실행
2. STEP 0: 데모 한 번 보기
3. STEP 1: 키보드로 생존자까지 갔다가 기지에 착륙 → 성공한 jsonl 파일 이름 메모
4. 그다음 STEP 2로
