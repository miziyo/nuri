# 205 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/transmissions.jl`: `ScheduledClutch` (기어 입력 + 1차 작동기 상태를 가진
  마찰 클러치·브레이크, 한 포트면 케이스 브레이크), `CaseReference` (합성 부품 안의 케이스 마디),
  `DrivelineTransmission`과 변속기 6종 생성 함수, `transmission_schedule_row`, `transmission_clutch_count`.
- `packages/NuriNetwork/test/lib_driveline/transmissions.jl`: 표 행, 예약 클러치, 구성 시험.
- `benchmarks/lib_driveline/bench_transmissions.jl`: T1~T6 정상 기어비.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 통과.

| 모델 | 시험 기어 | 최대 상대 오차 |
|---|---|---|
| T1 10-Speed | 1, 6, 10, R | 5.2e-16 |
| T2 4-Speed CR-CR | 1, R | 7.5e-13 |
| T3 4-Speed Ravigneaux | 1, 4, R | 3.3e-15 |
| T4 6-Speed Lepelletier | 1, 6, R | 6.9e-15 |
| T5 7-Speed Lepelletier | 1, 7, R | 4.6e-15 |
| T6 8-Speed | 1, 8, R | 2.5e-15 |

Simscape 비교: 아직 없다 (변속 과도 응답 비교 스크립트는 다음 작업).

## 명세와 다른 점

- 기어 입력을 클러치 수만큼 받는다 (같은 신호 연결). Simscape는 입력 하나다.
- 9-Speed는 미뤘다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Simscape 연결 표의 포트가 connection1/2뿐이고 갈라진 선 끝점이 빠졌다 | 물리 선 기록 방식 | 포트별 선 나무로 연결망을 다시 뽑는 스크립트 (PR #19, #20) | 해결 |
| 합성 부품 안에서 케이스 (기준 절점)를 쓸 수 없다 | 안쪽 마디 이름이 "이름/마디"로 바뀐다 | 한 포트 브레이크 (포트 2 = 기준 절점)와 `CaseReference` | 해결 |
| 입력 속도원으로 구동하면 "dependent states driven by inputs" 오류 | 잠긴 클러치가 관성을 입력에 묶는다 | 시험 모델을 토크 구동으로 둠 | 우회 |
| 4-Speed CR-CR 2~4단에서 회로망이 특이해진다 | 미확인 (중립의 D 브레이크가 풀리는 순간, 직결 단에서 잠김이 겹치는 것으로 보임) | 1단, 후진만 시험 | 결정 대기 |

## 질문

없음
