# 503 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_displacement_machines.jl`: `FixedDisplacementPumpIL`, `FixedDisplacementMotorIL`, 손실 5방식.
- `packages/NuriNetwork/test/lib_fluid_systems/il_machines.jl`: 매개변수, 공칭 효율, 효율 방식 암시 식, 표 확장, 야코비안, 시험 모델.
- `benchmarks/lib_fluid_systems/il_machines_fixtures.jl`, `bench_il_machines.jl`: M1, M2와 독립 기준해.

## 테스트 결과

단위 시험 80개 통과. 기준해와의 상대 오차:

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| M1 | 모두 | 1.1e-14 | 1.1e-14 | 1.1e-14 |
| M2 | DOPRI5 | 1.5e-5 | 6.6e-7 | 1.2e-8 |
| M2 | BDF | 9.1e-7 | 1.7e-8 | 5.5e-9 |
| M2 | NDF | 1.9e-6 | 2.7e-8 | 5.5e-9 |

Simscape 비교는 블록 매개변수 이름을 PC에서 받은 뒤 한다.

## 명세와 다른 점

문서에 없는 4가지를 추정했다 ([작업 문서](../tasks/503-il-fixed-displacement.md)). 고장과 경고는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 차분 야코비안 시험이 어긋남 | 표 격자점 (꺾인 곳)과 tanh 문턱 (250 Pa)보다 넓은 차분 폭 | 시험 점을 격자점 밖, Δp 3 kPa로 옮김 | 해결 |

## 질문

없음.
