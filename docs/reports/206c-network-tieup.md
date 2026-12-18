# 206c 보고: 변속 중 클러치 동시 잠김 (CR-CR 2~4단)

## 결과

- T2 4-Speed CR-CR 1, 2, 3, 4단, 후진이 DOPRI5, BDF 모두 끝까지 돈다. 정상 상태 기어비는 3, 1.6667, 1.0, 0.6667, −2다.
- bench_transmissions 42/42 통과.
- 바뀐 공통 파일: `packages/NuriODE/src/event_location.jl`, `packages/NuriNetwork/src/dependent_states.jl`.

## 고친 점

1. 사건 뒤 재시작 첫 걸음: 방향이 있는 감시 함수가 재시작 점과 δ 뒤 표본 사이에서 그 방향으로 교차하면,
   재시작 점의 값을 왼쪽 값으로 쓴다. 그래서 되맞춤이 만든 반올림 크기 미끄럼 (−3e-12)의 부호 바뀜도 사건으로
   잡는다. 처음 시작과 방향 0 감시 함수는 예전 그대로다 (넓게 쓴 첫 판은 가짜 사건으로 시험 12개를 깼다).
2. 종속 상태 줄이기: 줄인 식이 특이하면 겹친 구속 조합을 허용 오차 1e-8, 1e-6으로 다시 찾는다.
   클러치 A, B, D와 유성 기어 둘이 함께 잠긴 경우 겹친 조합의 상대 특이값이 5e-10이었다.

## 확인

- NuriODE, NuriSystem, NuriNetwork, NuriMultibody 전체 시험과 lib_driveline 벤치마크 (`test/run_changed.jl`).
- 처음 허용 오차로 풀리는 회로망은 계산 경로가 예전과 같다.

## 남은 일

- 4단 CR-CR 기준해는 손으로 세운 식이 아니라 정상 상태 기어비로만 본다. Simscape CSV 비교는 PC 큐 결과를 기다린다.
