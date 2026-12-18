# 310i Electrical 자기 회로 소자 (Nonlinear Reluctance, Eddy Current)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Nonlinear Reluctance | `NonlinearReluctance` | N, S |
| Eddy Current | `EddyCurrent` | N, S |

## 식 (MathWorks 문서)

- Nonlinear Reluctance: mmf = l_eff H, φ = s_eff B. B(H) 표, 선형 B = μ₀ μ_r H, 포화점 B = B_sat + μ₀ (H − B_sat/(μ₀ μ_r)).
- Eddy Current: F = G_eddy dΦ_L/dt + R Φ_L, Φ = P F + Φ_L.

## 가정

- B(H) 표: 양수 자료는 원점 대칭, 표 밖은 끝 구간 기울기 (문서에 없음).
- 포화점 식은 음수 쪽에 원점 대칭으로 쓴다.

빠진 선택지: Jiles-Atherton 히스테리시스, Smooth 보간, Eddy Current 열 포트.

## 시험 모델 (`benchmarks/lib_electrical/magnetic_elements_fixtures.jl`)

Winding (310h)으로 구동한다. R1 B-H 표, R2 선형, R3 포화점, E1 맴돌이 기본값, E2 맴돌이 (G 0.1, R 1e3, P 1e-7).
기준해는 정방향 B(H)를 이분법으로 풀거나 맴돌이 상태 식을 DOPRI5 (rtol 1e-12)로 푼 것이다.

## 합격 기준

- 기준해와 상대 오차 1e-8 안. 맴돌이 DOPRI5만 강성 때문에 2e-6 안.
