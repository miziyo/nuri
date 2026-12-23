# 501m 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/partially_filled_pipe_tl.jl`: `PartiallyFilledPipeTL`.
- `partially_filled_pipe.jl`: `partially_filled_pipe_friction`이 동점성 계수 ν를 인자로 받는다 (빼면 IL 물성).
- `case_registry_fluid_systems.jl`: 케이스 파일 type `partially_filled_pipe_tl`.
- 시험 `packages/NuriNetwork/test/lib_fluid_systems/partially_filled_pipe_tl.jl` (매개변수, 케이스 파일, 탐침 5개 재현).
- 벤치마크 `benchmarks/lib_fluid_systems/partially_filled_pipe_tl_fixtures.jl`, `bench_partially_filled_pipe_tl.jl` (TPF1, TPF2).
- 식 탐침, MATLAB 스크립트, Simscape 기록은 PC가 만들었다 (docs/reports/501m-partially-filled-pipe-tl-probe.md).

## 테스트 결과

- 탐침 재현 (BDF rtol 1e-10): ṁ_B 상대 최대 3.4e-9 (G4), 수위 2.4e-9 m, B 온도 1.5e-7 K (G1).
- 기준해 (BDF rtol 1e-12)와 Simscape: TPF1 4.9e-9 / 5.4e-7 K, TPF2 3.6e-8 / 3.2e-6 K (PC 독립 적분과 같은 크기).
- Nuri (rtol 1e-10)와 Simscape: TPF1 4.6e-9 / 5.5e-7 K, TPF2 3.7e-8 / 3.2e-6 K.

| 모델 | DOPRI5 (1e-6, 1e-8, 1e-10) | BDF | NDF |
|---|---|---|---|
| TPF1 유량 | 8.2e-6, 1.7e-7, 4.4e-10 | 1.3e-6, 2.6e-8, 3.7e-10 | 1.3e-6, 2.7e-8, 4.6e-10 |
| TPF2 유량 | 1.5e-4, 2.1e-6, 5.6e-9 | 7.8e-5, 1.8e-6, 3.8e-8 | 7.3e-5, 2.0e-6, 3.8e-8 |

## 명세와 다른 점

없음 (p̃ 시작 압력이 매개변수인 점은 명세 "Simscape와 다른 점").

## 겪은 문제

없음

## 질문

없음
