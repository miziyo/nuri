# 501c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_pipe.jl`: `FluidsPipeIL`, `fluids_pipe_cross_section`.
- `packages/NuriNetwork/test/lib_fluid_systems/il_pipes.jl`: 단위 시험 4묶음.
- `benchmarks/lib_fluid_systems/il_pipes_fixtures.jl`, `bench_il_pipes.jl`: 시험 모델 P1과 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_il_pipes.m`: Simscape 비교 모델 (PC 큐).

## 테스트 결과

`julia --project=. test/run_changed.jl`: 작업 폴더 시험, 벤치마크, 정리 규칙 통과.

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| P1 | DOPRI5 | 4.3e-6 | 3.4e-8 | 3.7e-10 |
| P1 | BDF | 1.0e-6 | 2.2e-8 | 5.6e-10 |
| P1 | NDF | 2.9e-6 | 2.2e-8 | 5.7e-10 |

## 명세와 다른 점

문서에 식이 없는 6가지를 추정했다 ([작업 문서](../tasks/501c-il-pipe.md)). 유연 벽과 EL, G 신호 입력은 501d에서 한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 관성 있는 3분할 관이 20 s에 정상에서 1e-9 남음 | 분할 사이 LC 진동이 천천히 줄어듦 | 시험 허용치 1e-8 | 해결 |
| 관성 관을 벤치마크에 넣으면 매우 굳음 | 액체 LC 진동 약 16 kHz | 단위 시험에서만 봄 | 받아들임 |

## 질문

없음.
