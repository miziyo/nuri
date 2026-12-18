# 503 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_displacement_machines.jl`: `FixedDisplacementPumpIL`, `FixedDisplacementMotorIL`, 손실 5방식.
- `packages/NuriNetwork/test/lib_fluid_systems/il_machines.jl`: 매개변수, 공칭 효율, 효율 방식 암시 식, 표 확장, 야코비안, 시험 모델.
- `benchmarks/lib_fluid_systems/il_machines_fixtures.jl`, `bench_il_machines.jl`: M1, M2와 독립 기준해.

## 테스트 결과

단위 시험 82개 통과. 기준해와의 상대 오차:

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| M1 | 모두 | 1.1e-14 | 1.1e-14 | 1.1e-14 |
| M2 | DOPRI5 | 1.5e-5 | 6.6e-7 | 1.2e-8 |
| M2 | BDF | 9.1e-7 | 1.7e-8 | 5.5e-9 |
| M2 | NDF | 1.9e-6 | 2.7e-8 | 5.5e-9 |

Simscape 기록 (`benchmarks/matlab/simscape_lib_fluid_systems_il_machines.m`, ode15s rtol 1e-10)과의 상대 오차 (rtol 1e-10):
M1 1.2e-12, M2 DOPRI5 9.4e-9, BDF·NDF 5.5e-9. 한계는 4e-8이다.

처음 비교에서 손실 표 방식의 토크만 어긋났다 (M1 3e-2, M2 8e-2). 역회전 (ω < 0)에서 Simscape 마찰 토크 부호가 Nuri와 반대였다.
마찰 손실 표를 ω에 홀함수로 펼치면 (|ω| < ω₁이면 0을 지나는 직선) 맞는다. 그러면 τ_fr = τ_loss(Δp, ω) tanh(4ω/ω_th)는
항상 0 이상이다. 문서는 "표의 부호가 작동 영역을 정한다"고만 쓴다. 누설 표는 처음 추정 (Δp에 홀함수)이 맞았다.

## 명세와 다른 점

문서에 없는 4가지를 추정했다 ([작업 문서](../tasks/503-il-fixed-displacement.md)). 고장과 경고는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 손실 표 방식 토크가 Simscape와 3e-2 다름 | 마찰 손실 표의 4사분면 확장 추정 (짝함수)이 틀림 | ω에 홀함수로 펼침 | 해결 |
| 차분 야코비안 시험이 어긋남 | 표 격자점 (꺾인 곳)과 tanh 문턱 (250 Pa)보다 넓은 차분 폭 | 시험 점을 격자점 밖, Δp 3 kPa로 옮김 | 해결 |

## 질문

없음.
