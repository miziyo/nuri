# 320d Fuel Cell Equivalent Circuit (Simscape Battery)

| Simscape 블록 | Nuri | 포트 | 입력 | 출력 |
|---|---|---|---|---|
| Fuel Cell Equivalent Circuit | `FuelCellEquivalentCircuit` | p, n | (λ_a 또는 RH_a, λ_c 또는 RH_c), (T) | I, R_mem, λ₁…λ_N |

## 식 출처

MathWorks 문서 (fuelcellequivalentcircuit)의 식과, PC의 batt_lib 원본을 제 말로 옮긴 수학 명세
(원본 코드는 저장소에 넣지 않는다).

## 식

- I는 + 단자에서 나가는 전류 (발전)가 양. V = E₀ − b ln(I/I₀) − I R_mem − v_rc.
- τ dv_rc/dt = R_rc I − v_rc.
- 막을 N 조각 (Δ = δ/N)으로 나눈다. R_i = Δ/(σ(λ_i, T) A), R_mem = max(Σ R_i, 1e−6 Ω).
  σ = 100 (0.005139 λ − 0.00326) exp(1268 (1/303.15 − 1/T)) [S/m].
- a_s dλ_k/dt = W_in − W_out. a_s = AΔρ/M, a_d = Aρ/(MΔ), a_e = 1/(22F).
  면 k → k+1 흐름 = a_d D (λ_k − λ_{k+1}) + a_e n_d,k I λ_k. 양극 면은 확산만, 음극 면은 확산과 끌림.
- RH → λ (Springer): a ≤ 1이면 0.043 + 17.81a − 39.85a² + 36a³, a > 1이면 14.003 + 1.4(a − 1).
- n_d: 상수, λ_i 표, 경험식 배율·(0.0029λ² + 0.05λ). D: 상수, T 표,
  경험식 1e−10 exp(2416 (1/303.15 − 1/T)) (2.563 − 0.33λ̄ + 0.0264λ̄² − 0.000671λ̄³), λ̄ = 조각 평균.

## 시험 모델 (`benchmarks/lib_electrical/fuel_cell_fixtures.jl`)

전류 원천으로 I를 준다. F1 기본값 10 A, F2 λ 방식·조각 4·경험식·온도 입력·사인 전류,
F3 RH 입력 계단·표 방식·T 320 K.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해 (rtol 1e-12)와 상대 오차 2e-9 안.
