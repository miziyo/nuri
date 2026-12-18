# 501d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_pipe.jl`: `FluidsPipeIL`에 유연 벽 5방식, EL·G 입력, `fluids_pipe_static_wall`.
- `benchmarks/lib_fluid_systems/il_pipes_fixtures.jl`: 시험 모델 P2와 독립 기준해.
- `il_pipes.jl` 단위 시험, `bench_il_pipes.jl` (P1, P2), `simscape_lib_fluid_systems_il_pipes.m` (P2 추가).

## 테스트 결과

`julia --project=. test/run_changed.jl`: 7,179개 통과.

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| P2 | DOPRI5 | 4.5e-6 | 5.0e-8 | 1.2e-9 |
| P2 | BDF | 3.7e-6 | 9.7e-8 | 9.4e-10 |
| P2 | NDF | 1.5e-5 | 9.3e-8 | 1.7e-9 |

## 명세와 다른 점

문서에 없는 7가지를 추정했다 ([작업 문서](../tasks/501d-il-pipe-wall.md)). 최대 응력 검사는 하지 않는다.

## 겪은 문제

없음.

## 질문

없음.
