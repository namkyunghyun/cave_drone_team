# 제출 파일 (Team1)

**제출할 파일은 `agents/team1.py` 하나입니다. 버전은 v86입니다.**
> **윈도우 현재 최종 모델: v86 (`agents/team1.py`) — `FINAL_WINDOWS.md` 참고.**


| 항목 | 내용 |
|---|---|
| 제출 파일 | `agents/team1.py` (클래스 `Team1Agent`, 끝에 `Agent = Team1Agent`) |
| 버전 | v86 = v83(오차 20일 때만 시간 비용 경로) + mac84(다가오는 바위 상승 제한은 수평 1 m/s 미만일 때만 새로 켬) |
| 기준 브랜치 | **`windows-stable`** (윈도우에서 검증된 것만 반영). `team1-slam`도 같은 커밋 |
| git 태그 | `slam-v86` |
| 시험 스냅샷 | `runs/slam/snapshots/team1_w86.py` (= `team1_mac86.py`, sha256 `f96a4bb887bbd7a1`; 제출본과 docstring만 다름) |
| sha256 앞 16자 | LF로 통일: `c1c41086542760b5` |
| 의존성 | numpy, scipy, `cavesim.api` (`environment.yml`에 있음) |
| 실행 | `python -m cavesim.run --agent agents.team1 --map rescue_easy --drones 1 --lidar lite [--target-error 20]` |

## 검증 (윈도우 1컴, 97개)

- 실패 0 / 97
- 오차 0 45개: 평균 310.0 s, 중앙값 307.2 s, 최대 363.4 s, 400 s 초과 0
- 오차 20 52개: 평균 320.1 s, 중앙값 315.8 s, 최대 412.6 s, 400 s 초과 2개(86301 412.6, 61389 407.1), 500 s 초과 0
- 최대 충돌 1.33 m/s
- v83을 제외했던 53133 오차 20(505.0 s)은 v86에서 400 s 안
- 자세히: `docs/slam_개발기록/v86_mac86_윈도우검증과_채택.md`

## 이전 제출본

- v74: 태그 `slam-v74`, `submission-v74`, 백업 `runs/slam/snapshots/team1_v74_final.py` (sha256 `cb26af7d18231fb1`). 74개 실패 0, 오차 0 중앙값 311.4 / 최대 346.5, 오차 20 중앙값 328.3 / 최대 436.3, 최대 충돌 1.66.

## 제출하지 않는 것

- v83 단독: 오차 20 시드 53133에서 505.0 s → 500 s 초과로 제외 (`HANDOFF.md` 17장)
- w87a(v86 + 재계획 1 s): 충돌 1.74·1.73 m/s, 검증 34개뿐 → 보류
- `mac-optimization` 브랜치의 나머지: 실험용. 윈도우에서 다시 검증하고 이 문서를 고치기 전에는 제출본이 아님
