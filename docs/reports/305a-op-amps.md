# 305a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/integrated_circuits.jl`: `FiniteGainOpAmp`, `BandLimitedOpAmp`, `EEMultiplier`, `EEComparator`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_305a.jl`: 케이스 파일 type `finite_gain_op_amp`, `band_limited_op_amp`,
  `multiplier_electrical`, `comparator_electrical`.
- `benchmarks/lib_electrical/integrated_circuits_fixtures.jl`, `bench_integrated_circuits.jl`: 시험 모델 A1~A4.
- `packages/NuriNetwork/test/lib_electrical/integrated_circuits.jl`.

## 테스트 결과

단위 시험 15개 통과. 기준해 상대 오차 (DOPRI5 / BDF): A1 5.3e-16 / 5.3e-16, A2 — / 3.6e-10, A3 2.0e-11 / 5.9e-11, A4 0 / 0.

## 명세와 다른 점

- A2는 BDF만 잰다 (아래 문제).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| A2 (기울기 제한)를 DOPRI5·NDF (rtol 1e-10, 기록 300개)로 풀면 출력 오차가 4 V | 미확인. 같은 식을 NuriODE DOPRI5로 직접 풀면 맞고, 회로망에서 기록 3000개면 2e-8, BDF는 3.6e-10. DOPRI5와 NDF가 같은 틀린 값을 낸다 | A2는 BDF만 잰다. 작업 폴더 밖 (NuriSystem 조밀 기록 또는 회로망 캐시) 조사 필요 | 결정 대기 |

## 질문

없음
