# 501l 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/partially_filled_pipe.jl`: `PartiallyFilledPipeIL`, `partially_filled_pipe_friction`.
- 시험 `packages/NuriNetwork/test/lib_fluid_systems/partially_filled_pipe.jl` (탐침 운동량 식, 매개변수, 모드, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/partially_filled_pipe_fixtures.jl`, `bench_partially_filled_pipe.jl` (PF1, PF2).
- 식 탐침과 Simscape 기록은 PC가 만들었다 (docs/reports/501l-partially-filled-pipe-probe.md).

## 테스트 결과

- 탐침 기록 11개 운동량 식 잔차 최대 < 1e-4 Pa (PC 측정 6.3e-6 Pa).
- 기준해와 Simscape 기록의 차이: PF1 5.1e-12, PF2 3.1e-9.
- Nuri와 Simscape (rtol 1e-10): PF1 5.1e-12, PF2 DOPRI5 8.3e-9, BDF 2.3e-8, NDF 1.6e-8.

| 모델 | DOPRI5 (1e-6, 1e-8, 1e-10) | BDF | NDF |
|---|---|---|---|
| PF1 | 5.5e-16 (대수) | 5.5e-16 | 5.5e-16 |
| PF2 | 1.1e-4, 1.2e-6, 1.0e-8 | 4.7e-5, 9.5e-7, 2.5e-8 | 4.4e-5, 8.7e-7, 1.8e-8 |

## 명세와 다른 점

ρ₀ 압력은 매개변수다 (명세 "Simscape와 다른 점"). 수위 검사 경고는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기준해가 PF2에서 Simscape와 0.19 차이 | PF2가 약 2.4 s에 넘치는데 기준해에 넘침이 없었다 | 기준해에 넘침 (l = H, ṁ_B > 0) 추가, RK4 간격 2e-5 s | 해결 |

## 질문

없음
