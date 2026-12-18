# 501i 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_pipe.jl`: `FluidsPipeTL` (분할마다 Foundation `PipeTL`).
- `packages/NuriNetwork/test/lib_fluid_systems/tl_pipes.jl`: 매개변수, 분할, 단면, 안쪽 마디.
- `benchmarks/lib_fluid_systems/tl_pipes_fixtures.jl`, `bench_tl_pipes.jl`: T1 (분할 1), T3 (분할 3).
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_pipe_probe.m`: Simscape 기록 (PC).

## 테스트 결과

단위 시험 20개 통과. 손으로 이은 Foundation 관 회로와의 차이는 세 풀이기 모두 0이다.
Simscape 기록과의 상대 오차 (BDF rtol 1e-10): T1 4.9e-9, T3 1.1e-8. 한계는 5e-8이다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 문서에 분할 연결 방식이 없음 | 원본이 암호화 | Simscape 분할 1, 3 기록으로 Foundation 관 연결과 같음을 확인 | 해결 |
| 합성 부품 (`CompositeComponent`)이 열액체 에너지 마디 접미사를 다루지 않음 | 공통 코드는 포트 분야 수만큼 마디를 받음 | 작업 폴더 파일에 `add_component!` 메서드를 따로 둠 | 우회 |

## 질문

없음.
