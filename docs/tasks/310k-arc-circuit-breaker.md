# 310k Electrical Circuit Breaker (with arc)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Circuit Breaker (with arc) | `ArcCircuitBreaker` | 1, 2 | vT |

## 식 (MathWorks 문서, Mayr 아크)

- x = ln g, i = g v.
- 닫힘 (vT < 문턱): dx/dt = 0. 여는 중·열림 (vT ≥ 문턱): dx/dt = (g v²/P − 1)/τ.
- 기본값: τ 0.3 µs, P 30.9 kW, g₀ 1e4 S, 문턱 0.5.

## 가정

- 처음 x는 ln g₀다.
- 다시 닫힐 때 x를 g₀로 되돌리지 않는다 (문서에 되돌림이 없다). Simscape 비교로 확인한다.
- 전기 제어 포트 선택지는 없다 (PS 제어 포트만).

## 시험 모델 (`benchmarks/lib_electrical/arc_breaker_fixtures.jl`)

교류 원천 → R → L → 차단기 ∥ C. A1, A2는 τ·P·g₀·여는 시각이 다르다. 아크는 전류 0 지남에서 꺼지고 과도 회복 전압이
생긴다. 기준해는 따로 쓴 상태 식 (i_L, v_C, x)을 BDF rtol 1e-12로 푼 것이다.

## 합격 기준

- BDF (rtol 1e-10)가 기준해와 상대 오차 1e-7 안. 닫힌 차단기와 C의 시간 상수가 1e-10 s라 DOPRI5는 쓰지 않는다.
