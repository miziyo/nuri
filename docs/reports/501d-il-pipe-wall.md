# 501d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_pipe.jl`: `FluidsPipeIL`에 유연 벽 5방식, EL·G 입력, `fluids_pipe_static_wall`.
- `benchmarks/lib_fluid_systems/il_pipes_fixtures.jl`: 시험 모델 P2와 독립 기준해.
- `il_pipes.jl` 단위 시험, `bench_il_pipes.jl` (P1, P2), `simscape_lib_fluid_systems_il_pipes.m` (P2 추가).

## 테스트 결과

`julia --project=. test/run_changed.jl`: 7,179개 통과.

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| P2 | DOPRI5 | 6.0e-6 | 1.1e-7 | 8.0e-9 |
| P2 | BDF | 4.9e-6 | 1.2e-7 | 9.9e-10 |
| P2 | NDF | 1.0e-5 | 8.6e-8 | 1.7e-9 |

## 명세와 다른 점

문서에 없는 7가지를 추정했다 ([작업 문서](../tasks/501d-il-pipe-wall.md)). 최대 응력 검사는 하지 않는다.

## 겪은 문제

없음.

## 질문

없음.

## 바꾼 점 (2026-12-18)

PC의 대화 상자 목록에서 Pipe (IL)에 주변 압력 매개변수가 없음을 확인했다. P2 관 1의 주변 압력을 1 bar에서 대기압으로 바꾸고 한도를 다시 쟀다. MATLAB 스크립트는 실제 매개변수 이름과 열거 값으로 고쳤다.
