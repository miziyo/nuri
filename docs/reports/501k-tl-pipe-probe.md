# 501k Fluids Pipe (TL) 남은 선택지 탐침 보고서

Simscape Fluids `Pipe (TL)`에서 501i, 501j가 쓰지 않은 선택지의 식이다 (R2026a): 열전달 4가지, 유연한 벽, 유체 관성, 압축성 없음.
Fluids 블록의 보호된 원본은 열지 않았다. 식은 압력과 온도를 강제한 기록에서 찾았다.
압축성 없음의 가설만 함께 배포되는 Foundation `Pipe (TL)`의 공개된 구조에서 얻고, 기록으로 확인했다. Nuri 구현은 아직 없다.

## 만든 것

- `benchmarks/matlab/simscape_lib_fluid_systems_tl_pipe_501k_probe.m`: 탐침 29개.
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_pipe_501k.m`: 동적 시험 모델 4개 (K1–K4).
- `benchmarks/data/simscape_lib_fluid_systems_tl_pipe_501k_K*.csv` 4개, `..._501k_probe_*.csv` 29개.

회로: 저장조 A (압력, 온도) – Pipe (TL) – 저장조 B, 열 포트에 온도 원천. 물성은 Nuri 물 표, 섞인 공기 0이다.
포트: LConn A, H, RConn B (501i와 같다). 압력은 모두 절대 압력이고, 벽 식의 p_g = p_I − p_atm이다.

## 기존 Nuri 코드에서 고칠 곳

구현할 때 함께 고쳐야 한다. 앞선 벤치마크가 이 경우를 시험하지 않아 드러나지 않았다.

1. **기본 거칠기**: 블록 기본값은 `CommercialPipe` = 1.52e-6 m다. `FluidsPipeTL`의 기본값은 15e-6 m다.
2. **Gnielinski의 거칠기**: 마찰 방식이 공칭이나 표이면 Gnielinski는 거칠기 1.52e-6 m를 쓴다. `FluidsPipeSegmentTL`은 관의 거칠기를 쓴다.
3. **비원형 단면의 층류 값**: 마찰 상수와 Nu가 모양마다 다르다 (아래 표). Nuri는 직사각형 마찰 상수만 있고 Nu는 늘 3.66이다.
4. **환형 단면의 Nu**: 0.86 (d_i/d_o)^(−0.16)을 곱해야 한다.

## 실제로 쓰이는 매개변수

방식을 섞으면 대화 상자의 값이 무시되고 기본값이 쓰이는 경우가 있다. 매개변수를 모두 바꾼 15개 조합 (마찰 3 × 열전달 5)에서 찾았다.

| 조합 | 실제 동작 |
|---|---|
| Haaland 마찰, Gnielinski | 고른 거칠기를 쓴다 |
| Haaland 마찰, 나머지 4가지 열전달 | `roughness_spec`과 `roughness`를 무시한다. 거칠기는 늘 15e-6 m다 |
| 공칭 또는 표 마찰, Gnielinski | 마찰 계수 f는 Haaland 식이고 거칠기는 늘 1.52e-6 m다 |
| 공칭 열전달 (마찰 방식과 무관) | UA의 `mdot_nominal`은 늘 기본값 [0.1, 1] kg/s다. 공칭 마찰은 준 값을 쓴다 |
| 공칭 마찰, 층류와 난류를 잇는 열전달 | Re_lam, Re_tur는 늘 2000, 4000이다 |
| 표 마찰 | 국부 저항이 없다 (501j와 같다) |

거칠기 이름의 값: CommercialPipe 1.52e-6, SteelWroughtIron 4.6e-5, GalvanizedSteelIron 1.52e-4, CastIron 2.59e-4 m.

## 열전달

모든 방식이 501i의 Gnielinski 틀을 그대로 쓴다. Nu만 다르다.

- 입구 물성과 관 안 물성의 평균, NTU = Nu (4L/D_h)/(Re Pr) ≤ 30, Q = ṁ c_p (T_H − T_in)(1 − e^(−NTU)) (c_p = Pr k/μ).
- 두 방향의 Q를 |Re_avg| < Re_lam/100에서 3차로 잇는다. 전도 k_I S_H/D_h (T_H − T_I)를 더한다. S_H = 4 S L/D_h.
- "층류와 이음"은 |Re| 기준으로 Nu_lam과 난류 Nu를 Re_lam ~ Re_tur에서 3차로 잇는 것이다.

| 방식 (`heat_transfer_spec`) | 번호 | Nu | 층류와 이음 |
|---|---|---|---|
| Gnielinski | 1 | 501i의 식 | 예 |
| TabulatedColburn | 2 | j(Re) √(Re² + Re_1²) Pr^(1/3) | 아니오 |
| TabulatedNusselt | 3 | 표 Nu(Re, Pr) | 아니오 |
| DittusBoelter | 4 | a Re^b Pr^c | 예 |
| Nominal | 5 | UA = K \|ṁ\|^0.8에서 구한 값 | 예 |

- j(Re)는 선형 보간, 끝값 연장이다. Re_1은 `Re_Colburn_TLU`의 첫 값이다. 보간에는 √가 아니라 Re를 쓴다.
- Nu(Re, Pr)는 두 방향 선형 보간, 끝값 연장이다.
- 공칭: 점 k마다 f_k = ln((T_wall − T_in)/(T_wall − T_out)), 최소 제곱으로
  K = Σ f_k c_p(T_in,k, p) ṁ_k^1.8 / Σ ṁ_k^1.6. ṁ_k는 위 표대로 늘 [0.1, 1] kg/s다. c_p의 압력은 0.101325 MPa다.
  NTU = K |ṁ|^0.8/(ṁ c_p)이고, 분할이 N개이면 K/N이다. 공칭 벡터는 길이 2여야 한다 (스칼라와 길이 3은 컴파일 오류).
- 공칭 + 유연한 벽: K에 (S_N/S)^0.4 (4 S_N/(π D_N²))^1.4를 곱한다. S_N, D_N은 공칭 단면이다. 원형 관이면 둘째 항은 1이다.
  단단한 벽에는 이 항이 없다. 그래서 비원형 관은 벽을 유연하게만 바꿔도 열전달이 달라진다.

## 단면 모양별 층류 값

비율 표의 선형 보간이다. 비율은 0과 1 사이이고, 범위 밖은 끝값이다. 층류 마찰 상수는 shape_factor, 층류 Nu는 Nu_lam 자리에 들어간다.

| 모양 | 비율 | 마찰 상수 | Nu |
|---|---|---|---|
| 직사각형 (짧은 변/긴 변) | 0, 1/8, 1/6, 0.2, 1/4 | 96, 82.32, 78.80, 76.28, 72.92 | 비율 0.01, 1/16, 0.1에서 7.3848, 6.57, 5.988. 1/8부터 5.60, 5.14, 4.86, 4.44 |
| | 1/3, 0.4, 1/2, 1 | 68.36, 65.896, 62.20, 56.92 | 3.96, 3.732, 3.39, 2.98 |
| 타원 (짧은 축/긴 축) | 1/16, 1/8, 1/4, 1/2, 1 | 78.16, 76.60, 72.96, 67.28, 64 | 3.65, 3.72, 3.79, 3.74, 3.66 |
| 이등변 삼각형 (꼭지각 °) | 10, 30, 60, 90, 120 | 50.80, 52.28, 53.32, 52.60, 50.96 | 1.61, 2.26, 2.47, 2.34, 2.00 |
| 환형 (d_i/d_o) 마찰 | 0, 0.05, 0.1, 1/4, 1/2, 3/4, 1 | 64, 86.268, 89.372, 91.577, 95.252, 95.868, 96 | |
| 환형 (d_i/d_o) Nu | 0.05, 0.1, 1/4, 1/2, 1 | | 17.46, 11.56, 7.37, 5.74, 4.86 |

환형은 층류, 난류, 이음 구간 모두에서 Nu에 0.86 (d_i/d_o)^(−0.16)을 곱한다. 벽 면적은 다른 모양처럼 4 S L/D_h다.
환형의 비율 0.05 아래 Nu는 비율 0.01 하나만 재었다 (끝값과 1e-3, 전이 구간이라 정확히 가리지 못했다).
Nuri의 직사각형 표 (0, 0.125, 0.25, 0.5, 1)는 비율 0.125–0.5 사이에서 최대 약 1.5 % 다르다. 위 표로 바꾸면 된다.

## 유연한 벽

벽 변수는 면적 방식이면 S, 나머지는 D다. ΔT = T_I − T_ref (관 안 액체 온도. 벽 온도 T_H가 아니다), α = alpha_L_wall, τ = wall_time_constant다.

| `vol_expansion_spec` | 번호 | 정적 값 |
|---|---|---|
| Area | 1 | S = S_N + K_ps p_g + 2 α S_N ΔT |
| AreaTLU | 2 | S = S_N + 표(p_g) + 2 α S_N ΔT |
| Diameter | 3 | D = D_N + K_pd p_g + α D_N ΔT |
| Material | 4 | D = D_N (1 + ε(p_g, D)) + α D_N ΔT |

- τ dX/dt = 정적 값 − X. X는 시작 압력과 시작 온도의 정적 값에서 시작한다.
- 다른 단면 값은 닮은꼴로 따라간다: D = D_N √(S/S_N) 또는 S = S_N (D/D_N)².
- ε (선형, 다중 선형)은 `FluidsPipeIL`의 식과 같다. 둘레 응력에 현재 지름을 쓴다.
- 마찰, 열전달, 상대 거칠기는 현재 S, D를 쓴다. 공칭 마찰의 손실은 (S_N/S)²을 곱한다.
- 질량: ρV(ṗ/β − αṪ) + ρV̇ = Σṁ, V = S L/N.
- 에너지: d(ρVu)/dt = ΣΦ + Q − p_I V̇ − ṁ_avg g Δz/N. **−p_I V̇ (벽이 하는 일)이 있다.**

**Pipe (IL) 501d와 비교**: 벽 식 5가지, 시작값, 현재 단면 사용이 같다. 다른 점과 확인할 점은 다음과 같다.

- TL에는 열팽창 항이 있다.
- 면적 표에서 p_g가 첫 압력보다 낮으면 (0, 0)과 첫 점을 잇는 직선을 쓴다. 음수이면 그 직선을 연장한다.
  `FluidsPipeIL`은 첫 두 점의 직선을 연장한다. IL 블록도 같은지는 확인하지 않았다.
- 마지막 압력 위에서는 끝 두 점의 직선을 연장한다.

`stress_assert_action`은 기본값 (none)만 썼다.

## 유체 관성

운동량: p_port − p_I = δ(ṁ) ± ρ g δz + (L/(2N S)) dṁ/dt. **S는 현재 단면적**이다 (공칭으로 계산하면 20 % 다르다).
에너지에는 운동 에너지 E_k = (ṁ_A² + ṁ_B²) L/(4 N S ρ)의 변화율이 있다. 여기서도 현재 S를 쓴다. 나머지는 `PipeTL`의 관성 식과 같다.
모든 포트 유량은 mdot0에서 시작한다. `FluidsPipeIL`의 관성은 공칭 단면을 쓴다 (501d에서 확인하지 못한 항목이다).

## 압축성 없음

- 분할 수, 관성, 유연한 벽을 무시한다. 관은 늘 분할 하나다. 켜도 결과가 바뀌지 않는다.
  p0_vec과 T0_vec은 스칼라여야 한다. p0_vec은 결과에 영향이 없다.
- ṁ_A + ṁ_B = 0, p_I = (p_A + p_B)/2. 마찰과 열전달은 501i, 501j와 같은 식이다 (물성은 T_I, p_I).
- 에너지와 높이 항에는 **밀도를 유지하는 숨은 압력 p\*** 를 쓴다. 상태는 T_I와 p\*다.
  - ṗ\* = α β Ṫ_I (T_I, p\*의 물성), 시작값은 시작 시각의 p_I다.
  - [(ρ\*h\*/β\* − T_I α\*) ṗ\* + (c_p\* − h\*α\*) ρ\* Ṫ_I] V ρ_nom/ρ\* = Φ_A + Φ_B + Q − ṁ g Δz.
  - ρ_nom = ρ(T_nominal, p_nominal) (기본 293.15 K, 0.101325 MPa). 별표는 (T_I, p\*)의 값이다.
  - 높이 압력은 ρ\* g Δz/2다.

p\*는 온도가 오르면 크게 오른다 (320 K 근처 물 20 K에 약 20 MPa). 물성을 표 밖 압력에서 읽을 수 있으므로 범위를 확인해야 한다.
Pipe (IL)은 압축성이 없으면 상태가 없다. TL은 온도 상태가 남는다.

## 매개변수 (이름 = 기본값)

열거 이름은 `fluids.thermal_liquid.pipes_fittings.enum.` 뒤에 붙는다. 501i, 501j에 있는 것은 뺐다.

- 열전달: `heat_transfer_spec` = HeatTransferSpec.Gnielinski, `Nu_lam` = 3.66.
  - Dittus-Boelter: `a_coeff` = 0.023, `b_Re_power` = 0.8, `c_Pr_power` = 0.4.
  - Colburn: `Re_Colburn_TLU` = [100, 150, 1000], `Colburn_factor_TLU` = [.019, .013, .002].
  - Nu 표: `Re_Nu_TLU` = [100, 150, 1000], `Pr_Nu_TLU` = [1, 10], `Nu_TLU` = [3.72, 4.21; 3.75, 4.44; 4.21, 7.15].
  - 공칭: `mdot_nominal` = [.1, 1] kg/s, `T_in_nominal` = [293.15, 293.15], `T_out_nominal` = [300, 300], `T_wall_nominal` = [303.15, 303.15] K.
- 벽: `wall_spec` = wall_spec.rigid (rigid 1, flexible 2), `vol_expansion_spec` = VolumeExpansionSpec.Area,
  `area_pressure_gain` = 1e-6 m²/MPa, `static_pressure_TLU` = [.1, 1] MPa, `area_pressure_gain_TLU` = [1e-5, 1.1e-5] m²,
  `diameter_pressure_gain` = 1e-6 m/MPa, `material_behavior_spec` = PipeMaterialBehavior.Linear (Linear 1, Multilinear 2),
  `wall_thickness` = 0.05 m, `elastic_modulus` = 69 GPa, `poisson_ratio` = 0.33, `stress_TLU` = [276, 310] MPa, `strain_TLU` = [.004, .02],
  `stress_assert_action` = none, `stress_max` = 400 MPa, `wall_time_constant` = 0.01 s,
  `thermal_expansion` = false, `alpha_L_wall` = 24 um/(m·K), `thermal_expansion_Tref` = 293.15 K.
- 동특성: `dynamic_compressibility` = true, `inertia` = false, `mdot0` = 0.1 kg/s, `p0_vec` = 0.101325 MPa, `T0_vec` = 293.15 K,
  `p_nominal` = 0.101325 MPa, `T_nominal` = 293.15 K.
- 거칠기: `roughness_spec` = RoughnessSpec.CommercialPipe (Commercial 1, Steel 2, Galvanized 3, Cast 4, Custom 5), `roughness` = 15e-6 m.

p0_vec과 T0_vec은 길이가 같아야 한다 (둘 다 스칼라이거나 분할마다 하나).

## 확인

차이는 기록 최댓값으로 나눈 최대 차이다. "적분"은 회로 전체를 따로 적분한 값 (Radau 5차, 저장조와 포트 온도 포함)과의 비교다. 나머지는 식에 기록 값을 넣은 결과와의 비교다.

| 탐침 | 방법 | 최대 차이 |
|---|---|---|
| heat 12개 (열전달 5가지, 층류–난류) | 식 | 마찰 7.4e-15, Q 2.0e-13 |
| shapes 마찰 상수 (54개 단면 중 전이 구간인 5° 삼각형 빼고) | 식 | 9.5e-15 |
| shapes 층류 Nu (비율 0.01 환형 빼고) | 식 | 4.5e-9 |
| wall_nominal1 | 식 | 2.4e-14 |
| wall 면적 1, 면적 표 3, 지름, 선형 | 적분 | 1.5e-8 |
| wall 면적 표 1 (첫 압력 아래) | 적분 | 1.5e-7 |
| wall 면적 표 2, 다중 선형 1, 2 (표가 꺾임) | 적분 | 6.4e-6 |
| inertia 1 | 적분 | 5.0e-6 |
| inertia 2, 3 (유연한 벽, 분할 2) | 적분 | 5.9e-9 |
| incompressible 1 (높이 300 m, 온도 사인) | 적분 | 1.4e-5 |
| incompressible 2, 3, 4 | 적분 | 1.6e-9 |

| 동적 모델 (모두 적분) | 내용 | 최대 차이 |
|---|---|---|
| K1 | 분할 2, 관성, 탄성 벽, Dittus-Boelter, 높이 +2 m | 1.8e-8 |
| K2 | 분할 2, 공칭 마찰·열전달, 면적 벽 + 열팽창 | 5.9e-8 |
| K3 | 압축성 없음, Colburn, 높이 −3 m | 2.7e-10 |
| K4 | 분할 3, 표 마찰, Nu 표, 지름 벽 | 5.8e-6 |

- 포트 온도는 위 차이에서 뺐다. 최대 4e-4 다르다. wall_area1에서 보니 유량이 0인 시작 시각에만 2e-4 다르고, 다른 시각에는 1.0e-8이다.
- K4의 차이는 표가 꺾이는 점에서 생긴다. 적분 걸음을 1/8로 줄이면 5.0e-5에서 5.8e-6으로 준다.
- 위 두 표에서 1e-6보다 큰 나머지 항목은 적분 걸음을 줄여 보지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 열전달 방식만 바꿨는데 유량이 다르다 | 거칠기가 무시되고 15e-6 m가 쓰인다 | 15개 조합에서 실제 값을 찾아 표로 정리 | 해결 |
| 압축성 없음의 열용량이 시작 온도에 따라 바뀐다 | 밀도를 유지하는 숨은 압력 상태가 있다 | Foundation 관의 구조를 가설로 삼아 확인 | 해결 |
| K2가 3 % 다르다 | 공칭 방식이 유연한 벽에서 단면적에 따라 바뀐다 | 수력 지름과 단면적을 따로 바꾼 탐침 7개 | 해결 |
| 환형의 Nu가 표 모양이 아니다 | 0.86 (d_i/d_o)^(−0.16)이 곱해진다 | 난류 구간의 비율에서 찾음 | 해결 |
| 공칭 마찰 모델이 시작에서 멈춘다 | 시작 유량이 0이고 문턱 유량이 1e-6 kg/s다 | 시작 압력을 두 저장조 압력 사이에 둔다 | 우회 |
| 큰 관의 층류 풀이가 끝나지 않는다 | 흐름이 뒤집히며 포트 온도가 뛴다 | 치수를 줄이고 국소 풀이기를 쓴다 (shapes만) | 우회 |

시험하지 않은 것: 높이·중력 신호 입력, `stress_assert_action`, 섞인 공기가 있는 액체, 유연한 벽과 비원형 단면 모양의 조합 (사용자 지정 단면만 썼다).

Nuri 패키지 코드는 바꾸지 않았다. 그래서 Julia 테스트는 실행하지 않았다.

## 질문

Simscape가 매개변수를 무시하는 조합 (위 "실제로 쓰이는 매개변수" 표)을 Nuri도 똑같이 따를지 정해야 한다.
똑같이 따르면 기록과 맞지만, 사용자가 준 값이 말없이 무시된다. 준 값을 쓰면 물리적으로 자연스럽지만 Simscape와 다르다.
