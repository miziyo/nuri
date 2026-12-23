# 503e 원심 펌프 (IL, TL)

## 목표

Simscape Fluids Centrifugal Pump (IL)와 Centrifugal Pump (TL)을 만든다 (해석, 1-D 표, 2-D 표 세 방식).

## 식 (PC가 Simscape 블록에 유량과 축 속도를 강제로 준 기록 19개로 확인, Δp·토크 상대 차이 5e-14 이하, 2026-12-23)

q = ṁ/ρ_A (A→B 양), ρ_A는 포트 A 밀도 (TL도 평균이 아니라 포트 A, 역류에서도), g = 9.81, ω_r 기준 속도, f 문턱 비율, r 지름 비율.
ω_s = (ω + √(ω² + (f ω_r)²))/2.

- 해석, 1-D 표: Q = (q/r³) ω_r/ω_s, Δp = ρ_A g H(Q) r² (ω_s/ω_r)², τ = c P(Q)/ω_r · r⁵ · ω √(ω² + (0.1 f ω_r)²)/ω_r²
  (c = 1 해석, ρ_A/ρ_ref 1-D 표). 토크의 매끈 폭은 f가 아니라 0.1 f다.
- 해석 곡선: s = −2(H_0 − H_n)/q_n, b = (−H_n − s(q_m − q_n))/(q_m − q_n)², m = s + 2b(q_m − q_n).
  - Q ≤ 0: H = H_0, P = P_n H_0/(2H_n).
  - 0 < Q ≤ q_n: H = H_0 − (H_0 − H_n)(Q/q_n)², e = 1 − (1 − Q/q_n)².
  - q_n < Q < q_m: H = H_n + s(Q − q_n) + b(Q − q_n)², e = 1 − ((Q − q_n)/(q_m − q_n))².
  - Q ≥ q_m: H = m(Q − q_m), P = P_n q_m |m|(q_m − q_n)/(2 q_n H_n).
  - 그 사이 P = P_n Q H/(q_n H_n e) (밀도 없음).
- 1-D 표: 선형 보간, 표 밖 양정은 끝 기울기로 직선 외삽, 일률은 끝 값 유지.
- 2-D 표: Q = q/r³ (ω로 나누지 않음), ω_c = max(ω, ω_min), k = min(ω/ω_min, 1).
  Δp = ρ_A g r² H(Q, ω_c) max(k, 0), τ = (ρ_A/ρ_ref) r⁵ T(Q, ω_c) k, T = 표 P/ω를 먼저 만든 뒤 보간.
  ω > ω_max는 ω 방향 직선 외삽. 유량 밖: T는 끝 값, H는 끝 기울기를 ω에 대해 사다리꼴 평균한 기울기 하나로 외삽.
- 방향이 음이면 ω와 τ의 부호를 함께 뒤집는다.
- TL 에너지: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0 (손실을 열로 넣는 선택지는 R2026a에 없다).

## 구현

`centrifugal_pump.jl`: `centrifugal_pump_curve`, `centrifugal_pump_pressure_torque`, `CentrifugalPumpIL`, `CentrifugalPumpTL`.
내부 미지수 ṁ, 식 p_B − p_A = Δp(q, ω). TL 포트·내부 미지수는 열액체 고정 용량 기계와 같다.

## 시험 모델

축 관성 0.05 kg·m²를 토크 u(t) = U_b + U_a sin(2πt)로 정지에서 돌린다. 펌프 출구는 층류 누설 (IL) 또는 흐름 저항 (TL)로
저장조에 돌아간다. 체적실은 두지 않는다 (곡선은 Q ≤ 0에서 평평해 역류하면 ṁ이 정해지지 않는다).
C1 IL 해석 (4, 2), C2 IL 1-D (6, 2), C3 IL 2-D (9, 2, 최소 속도 꺾임을 지남), C4 TL 해석 (4, 2).
기준해: IL은 상태 [ω, θ]와 이분법 유량의 독립 식 (DOPRI5 1e-12), TL은 같은 회로 BDF 1e-12.
