# 311b Solenoid

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Solenoid | `Solenoid` | +, −, C, R |

## 식 출처

MathWorks 문서 (solenoid): 운동식 F_l + m ẍ + λ ẋ + k x = F_e, F_e = ½ i² dL/dx, dL/dx = −β/(α + β x)², 두 측정점 맞춤,
부호 (양 전류 → C에서 R로 음의 당김 힘), 권선 저항 V_dc/I_dc.

## 식

- 맞춤: r = √(F₁/F₂), β = i₀² (1 − r)²/(2 F₁ (X₁ − X₂)²), α = β (r X₁ − X₂)/(1 − r), 조건 X₂/X₁ > r.
- L(x) = 1/(α + β x), Ψ = L i, dΨ/dt = v − R i, F_e = −½ β Ψ².
- m du/dt = F_e − λ u − k (x − x_s) + F_c + f, x = x₀ + s (위치_R − 위치_C).
- 멈춤 (가정): x < 0이면 F_c = −k_c x − λ_c u, x > x_max이면 −k_c (x − x_max) − λ_c u.

## 시험 모델 (`benchmarks/lib_electrical/solenoid_fixtures.jl`)

전압 a (1 − cos 2π f t)/2. P1 문서 기본값, 50 V, 5 Hz (x = 0 멈춤에 닿음). Z1 질량 0, R이 멀어지는 방향, 30 V,
10 Hz, R에 바깥 질량 0.02 kg과 감쇠.

## 합격 기준

- 기준해 대비: DOPRI5 1.1e-10, BDF 2.2e-8 (rtol 1e-10).
- 케이스 파일 type `solenoid`.
