# 311a Piezo Bender

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Piezo Bender | `PiezoBender` | +, −, Ctr, Cro, Rtr, Rro |

## 식 출처

MathWorks 문서 (piezobender): Euler-Bernoulli 유한 요소, 일관 질량, Rayleigh 감쇠, 데이터시트 (외팔보) 대응 식.

## 식

- 요소 길이 l = L/N, I = w d³/12. 요소 강성 EI/l³ [12 6l −12 6l; …], 일관 질량 ρA l/420 [156 22l 54 −13l; …].
- M q̈ + (b_k K + b_m M) q̇ + K q = F + Γ v. Γ는 요소마다 φ 왼쪽 −w d e₃₁, 오른쪽 +w d e₃₁ (끝 모멘트 w d e₃₁ v).
- i = Γᵀ q̇ + C dv/dt, C = ε w L/d (전하 q = e₃₁ d w (φ₂ − φ₁) + C v).
- 데이터시트: e₃₁ = −2 L F_b/(3 d w V), E = −4 F_b L³/(y_f d³ w), ε = (d/(L w))(C + (4/3) F_b y_f/V²).
- 질량: 재료 m, 또는 2π f₀ = 1.855² √(EI/(m L³)).

## 시험 모델 (`benchmarks/lib_electrical/piezo_bender_fixtures.jl`)

사인 전압원 + 직렬 저항 → 압전. B1 데이터시트 기본, 요소 3개, 외팔보, 끝 속도·위치. B2 재료 기본, 요소 2개, 양끝
단순 지지, R 끝 회전 속도·각.

## 합격 기준

- 기준해 (따로 조립한 행렬의 축소 계, 행렬 지수) 대비: DOPRI5 4e-10, BDF 3.2e-8 (rtol 1e-10).
- 정적 자유 처짐 0.233 mm, 막힘 힘 0.414 N (데이터시트 기본값).
- 케이스 파일 type `piezo_bender`.
