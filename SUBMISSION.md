# 제출 파일 (Team1)

**제출할 파일은 `agents/team1.py` 하나입니다. 버전은 v74입니다.**
> **윈도우 현재 최종 모델: v74 (`agents/team1.py`) — `FINAL_WINDOWS.md` 참고.**


| 항목 | 내용 |
|---|---|
| 제출 파일 | `agents/team1.py` (클래스 `Team1Agent`, 끝에 `Agent = Team1Agent`) |
| 버전 | v74 = v72 + 수색 회전 1.2 rad/s |
| 기준 브랜치 | **`windows-stable`** (윈도우에서 검증된 것만 반영). `team1-slam`도 같은 커밋 |
| git 태그 | `slam-v74` (코드), `submission-v74` (이 문서가 들어간 제출 커밋) |
| 백업 | `runs/slam/snapshots/team1_v74_final.py` (31번째 줄부터 제출본과 같음) |
| sha256 앞 16자 | LF로 통일: `cb26af7d18231fb1` |
| 의존성 | numpy, scipy, `cavesim.api` (`environment.yml`에 있음) |
| 실행 | `python -m cavesim.run --agent agents.team1 --map rescue_easy --drones 1 --lidar lite [--target-error 20]` |

## 검증 (윈도우, 74개)

- 실패 0 / 74
- 오차 0 43개: 중앙값 311.4 s, 최대 346.5 s
- 오차 20 31개: 중앙값 328.3 s, 최대 436.3 s, 400 s 초과 2개
- 최대 충돌 1.66 m/s

## 제출하지 않는 것

- v83(오차 20일 때만 v79b 경로): 오차 20 시드 53133에서 505.0 s → 500 s 초과로 제외 (`HANDOFF.md` 17장)
- `mac-optimization` 브랜치의 모든 것: 실험용. 윈도우에서 다시 검증하고 이 문서를 고치기 전에는 제출본이 아님
