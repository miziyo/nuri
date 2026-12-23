# 503f 사판 (Swash Plate), 밸브판 오리피스 (Valve Plate Orifice (IL))

## 목표

Simscape Fluids의 액셜 피스톤 보조 부품 Swash Plate와 Valve Plate Orifice (IL)을 만든다.

## 식 (PC가 Simscape 블록에 운동·압력을 강제한 탐침 기록으로 확인, 2026-12-23. 원본은 암호화 .sscp)

사판: 포트 A (구동기, 직선), P (피스톤, 직선), S (축, 회전). 판 각도는 신호가 아니라 구동기 변위 x에서 나온다.
- 상태 θ (회전자 각), x (구동기 변위). θ̇ = ω_S, ẋ = v_A.
- c = h (x/L_a)/√(1 + (x/L_a)²)/L_a, a = −(r/L_a) cos θ − c, b = (r/L_a) x sin θ.
- v_P = a v_A + b ω, F_A = −a F_P, τ_S = −b F_P + μ r² ω (모두 부품으로 들어오는 방향). 판 각도 atan(|x|/L_a).

밸브판 오리피스: 포트 A, B와 회전각 입력 G [rad].
- α = mod(G + φ, 2π), W = 2 asin(d/(2R)), 열림 l_o = 1 − (θ_p + W/2 − α)/W, 닫힘 l_c = 1 − (α − (π − W))/W.
- 0~1로 자르고 매끈 함수 σ (c = 1 − f/2; l < f/2에서 l²/(f c), l > 1 − f/2에서 1 − (1 − l)²/(f c), 사이 (l − f/4)/c).
- z = 2R sin((1 − l)W/2)/d, g = (2/π)(acos z − z√(1 − z²)), S = S_leak + (πd²/4) min(g_o, g_c).
- ṁ = C_d S √(2ρ̄) Δp/(Δp² + Δp_c²)^(1/4), Δp_c = π/(8S) ρ̄ (ν Re_c/C_d)², ρ̄ = (ρ_A + ρ_B)/2.

## 구현

`pump_auxiliary.jl`: `SwashPlate`, `ValvePlateOrificeIL`, `swash_plate_kinematics`, `swash_plate_loads`, `swash_plate_angle`,
`valve_plate_orifice_area`, `valve_plate_mass_flow`, `pump_smooth_fraction` (압력 보상 펌프도 쓴다).

## 시험 모델

S1 (기본), S2 (L_a 0.08, r 0.03, h 0.012, μ 20): 구동기에 질량·스프링·감쇠와 힘 원천, 피스톤에 스프링·감쇠, 축에 각속도 원천.
V1 (기본), V2 (다른 기하, f 0.2): 2 MPa 저장조 → 오리피스 → 체적실 + 층류 누설 → 대기. 회전각은 3 rad/s 경사.
기준해: 같은 회로 BDF rtol 1e-12 (블록 식은 탐침 기록으로 따로 확인).
