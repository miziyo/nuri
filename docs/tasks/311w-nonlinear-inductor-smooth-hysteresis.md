# 311w Nonlinear Inductor·Transformer: Smooth 보간, Jiles-Atherton 히스테리시스

310g `NonlinearInductor`에 선택지 두 개를 더했다. 311v 변압기 두 종은 자화 가지로 이것을 쓰므로 같이 얻는다.
새 블록은 없다 (블록 수 그대로).

| 선택지 | Nuri 키워드 | 케이스 파일 키 (Nonlinear Inductor) |
|---|---|---|
| Interpolation option = Smooth | `interpolation=:smooth` | `interpolation_option` |
| Parameterization = Hysteresis | `parameterization=:hysteresis` | `parameterization` |
| dB/dH(0), B₁, H₁ | `anhysteretic_gradient_T_m_A`, `anhysteretic_flux_density_T`, `anhysteretic_field_strength_A_m` | `dBdH0`, `B1`, `H1` |
| c, K, α | `reversible_coefficient`, `bulk_coupling_A_m`, `interdomain_coupling` | `c`, `K`, `alpha` |
| 처음 B, H | `initial_flux_density_T`, `initial_field_strength_A_m` | `B0`, `H0` |

기본값 (MathWorks 문서): dB/dH(0) 0.005 T·m/A, B₁ 1.49 T, H₁ 1000 A/m, c 0.1, K 200 A/m, α 1e-4, B₀ 0, H₀ 0.

## 식 출처

MathWorks 문서 식과 PC Simscape (R2026a) 무부하 기록 (311v와 같은 스크립트, 사례 `*_smooth`, `hysteresis*`).
문서에 없는 세부는 PC가 정리하고 기록과 맞춰 정했다.

- Smooth: 원점 대칭으로 펼친 표에서 Φ → i_L 방향 modified Akima (makima). 표 밖은 끝 마디의 기울기로 직선 연장
  (마지막 구간 기울기로 늘리면 기록과 3 % 차이).
- Jiles-Atherton: 상태 H, M. B = μ₀(H + M), i_L = H l_e/N_w, dH/dt = v/[N_w μ₀ A_e (1 + dM/dH)], δ = sign(v).
  M_irr = (M − c M_an)/(1 − c). D δ > 0일 때만 비가역 항을 더한다 (아니면 dM/dH = c M').
  M_s, a는 χ = dB/dH(0)/μ₀ − 1, M₁ = B₁/μ₀ − H₁, a₀ = H₁/10, M_s = 3χa, a ← M₁/(3χ ℒ(H₁/a)) 반복 (상대 1e-3에서 멈춤).
  기본값이면 a = 111.7431 A/m.

## 시험 모델

311v 시험 모델 (`nonlinear_transformer_fixtures.jl`)에 사례 5개를 더했다: flux_current_smooth, bh_smooth, hysteresis,
hysteresis_minor (9 V 60 Hz + 40 V 420 Hz 원천 직렬, 작은 고리), hysteresis_other (α 2e-4, c 0.2, K 300, H₁ 600,
B₁ 1.3, dB/dH(0) 0.008). 기준해는 makima와 Jiles-Atherton 식을 블록 코드와 따로 썼다.

## 합격 기준

- 기준해 대 Simscape 기록 1e-4 (관측 Smooth 7.0e-6, 히스테리시스 5.0e-7).
- Nuri (BDF) 대 기준해 5e-7 (관측 1e-8 이하).
