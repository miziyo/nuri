# 505k 저압 블록, 관로, 유압 유체 (SH) 탐침 보고서

Simscape Fluids (Hydraulics) `sh_lib`의 블록 12개다 (R2026a): Low-Pressure Blocks 8개, Pipelines 3개, Hydraulic Utilities의 Hydraulic Fluid.
보호된 원본은 열지 않았다. 식은 압력, 유량, 높이를 강제한 기록과 simlog 내부 변수에서 찾았다. Nuri 구현은 아직 없다.
**IL과 다름**은 Nuri의 IL 블록 코드와 식이 다르다는 뜻이다. 압력은 계기 압력, 유량은 부피 유량 [m³/s], p_atm = 101325 Pa다.

## 만든 것

- `benchmarks/matlab/simscape_lib_fluid_systems_sh_low_pressure_probe.m`: 탐침 29개. 변형의 매개변수는 각 탐침 함수에 있다.
- `benchmarks/matlab/simscape_lib_fluid_systems_sh_low_pressure.m`: 동적 시험 모델 8개 (블록 11개).
- `benchmarks/data/simscape_lib_fluid_systems_sh_low_pressure_*.csv`: 동적 기록 8개, `..._probe_*.csv`: 탐침 기록 29개.
- 505i의 `simscape_lib_fluid_systems_sh_pumps_motors_probe.m`: 회로에 Hydraulic Fluid 블록을 쓸 수 있게 고쳤다 (예: `{'Hydraulic Fluid', 'SelFluid', '2'}`).

Hydraulic Fluid의 물성 표는 저장소에 없다. MathWorks 자료이기 때문이다. 아래 "Hydraulic Fluid"에 만드는 방법이 있다.

## 구성 요약

| 블록 | 안의 구성 (A에서 B로) | 상태 |
|---|---|---|
| Resistive Pipe LP, Resistive Pipe LP with Variable Elevation | 저항 관 + 높이 차 | 없음 |
| Hydraulic Pipe LP, Hydraulic Pipe LP with Variable Elevation | 저항 관 (반), 체적실, 저항 관 (반). 높이 차도 반씩 | p, (유연한 벽) Δd |
| Hydraulic Pipeline | 위와 같고 높이 차가 없다 | p, (유연한 벽) Δd |
| Segmented Pipe LP | (관성, 저항 관) N + 1개와 그 사이의 체적실 N개. 높이 차는 N + 1로 나눈다 | p_i, q_j, (유연한 벽) Δd_i |
| Segmented Pipeline | 위와 같고 높이 차가 없다 | p_i, q_j, (유연한 벽) Δd_i |
| Rotating Pipe | 원심 압력원, 고정 오리피스 | 없음 |
| Constant Head Tank, Tank | 정수압 + 국부 손실 | 체적 V |
| Partially Filled Vertical Pipe LP | 식 하나 | 관 수위 l |

저항 관, 체적실, 관성은 Foundation 블록과 식이 같다. Nuri의 `HydraulicResistiveTube`, `ConstantVolumeHydraulicChamber` (`:cylinder`), `FluidInertia`를 그대로 쓸 수 있다.

## 포트

SourceFile은 `sh.` 뒤의 이름이다.

| 블록 | SourceFile | LConn | RConn |
|---|---|---|---|
| Constant Head Tank | low_pressure_blocks.tank_const_head | | V (신호) T |
| Hydraulic Pipe LP | low_pressure_blocks.pipe_low_press | A | B |
| Hydraulic Pipe LP with Variable Elevation | low_pressure_blocks.pipe_low_press_var_elevation | el_A (신호) A | el_B (신호) B |
| Partially Filled Vertical Pipe LP | low_pressure_blocks.vert_pipe_partially_filled | V (신호) A | L (신호) B |
| Resistive Pipe LP | low_pressure_blocks.pipe_res_low_press | A | B |
| Resistive Pipe LP with Variable Elevation | low_pressure_blocks.pipe_res_low_press_var_elevation | el_A (신호) A | el_B (신호) B |
| Segmented Pipe LP | low_pressure_blocks.pipe_low_press_segm | A | B |
| Tank | low_pressure_blocks.tank_var_head | | V (신호) T |
| Hydraulic Pipeline | pipelines.pipeline_hyd | A | B |
| Rotating Pipe | pipelines.rotating_pipe | B | W (신호) A |
| Segmented Pipeline | pipelines.pipeline_hyd_segm | A | B |
| Hydraulic Fluid | utilities.hydraulic_fluid | | G |

el_A, el_B의 단위는 m, W는 rad/s, 관의 V와 L은 m³와 m, 탱크의 V는 m³다.

## 관로 (7개 블록)

q는 A에서 B로 흐르면 양이다. z_A, z_B는 포트 높이, L은 길이, L_add는 추가 길이다.

- 저항 관 하나: p_from − p_to = Δp_f(q, L_t) − ρ g Δz_t.
  Δp_f는 `pipe_friction_loss`와 같다: 층류 f_s ν L_t ρ q/(2 D_h² A), 난류 f_H L_t/D_h ρ q|q|/(2A²) (Haaland), Re_lam과 Re_turb 사이는 두 압력 손실의 3차 이음.
- 저항만 있는 관: L_t = L + L_add, Δz_t = z_A − z_B.
- 체적실 1개인 관: L_t = (L + L_add)/2, Δz_t = (z_A − z_B)/2, 체적 A L (추가 길이는 넣지 않는다).
- 구간 N개인 관: 저항 관 N + 1개는 L_t = (L + L_add)/(N + 1), Δz_t = (z_A − z_B)/(N + 1), 체적실 N개는 길이 L/N.
  관성 N + 1개는 Δp = ρ L/((N + 1) A) dq/dt (추가 길이는 넣지 않는다). 순서는 A, 관성, 저항 관, 체적실, 관성, 저항 관, …, B다.
- 단단한 벽: q_in − q_out = (V/β(p)) dp/dt.
- 유연한 벽: dΔd/dt = (K p − Δd)/τ, V = π (d + Δd)² L_c/4,
  q_in − q_out = (V/β) dp/dt + (π (d + Δd) L_c/2)(1 + p/β) dΔd/dt. K = pr_r_coef, τ = time_const.

시작값:

- 체적실 압력은 p0, initial_pressure, 또는 구간마다의 벡터 (p0_vec, initial_pressure_vector)다. 관성의 유량은 모두 q0 (initial_flow_rate)다.
- **Hydraulic Pipeline만** Δd가 K p₀에서 시작한다. 다른 관은 Δd = 0에서 시작한다.
- Segmented Pipe LP의 p0_vec은 길이 N인 벡터로만 확인했다. Segmented Pipeline은 init_pr_option이 same이면 스칼라, custom이면 벡터를 쓴다.

**IL과 다름** (Pipe (IL)): 관성은 구간 관에만 있다. 압축성을 끌 수 없다 (저항 관 블록을 쓴다). 유연한 벽은 지름 증가 Δd의 1차 지연 하나뿐이다. 밀도는 상수다.

매개변수 (기본값). 원형이 아닌 단면은 구간 관에 없다.

| 이름 | 뜻 | 기본값 | 쓰는 블록 |
|---|---|---|---|
| cs_type | 단면: 1 원형, 2 비원형 (Hydraulic Pipeline은 `foundation.enum.pipeCrossSection`) | 1 (circular) | 구간 관 밖의 관 |
| d_in | 지름 | 0.01 m | 모두 |
| area, D_h, s_factor | 비원형 단면적, 수력 지름, 층류 상수 | 1e-4 m², 1.12e-2 m, 64 | 구간 관 밖의 관 |
| length, length_ad | 길이, 추가 길이 | 5 m, 1 m | 모두 |
| roughness, Re_lam, Re_turb | 거칠기, 임계 Reynolds 수 | 15e-6 m, 2000, 4000 | 모두 |
| elevation_A, elevation_B | 포트 높이 | 0, 0 m | LP 관 (높이 입력 방식은 신호) |
| g | 중력 | 9.80665 m/s² | LP 관 |
| segm_num | 구간 수 | 1 | 구간 관 |
| wall_type | 1 단단함, 2 유연함 (Hydraulic Pipe LP 2종). 나머지는 `foundation.enum.chamber_spec` (rigid, flexible) | 단단함 | 저항 관 밖의 관 |
| pr_r_coef | K | 2e-12 m/Pa (구간 관 2e-10) | 저항 관 밖의 관 |
| time_const | τ | 0.01 s (구간 관 8e-3) | 저항 관 밖의 관 |
| k_sh | 공기 비열비 | 1.4 | 저항 관 밖의 관 |
| p0, initial_pressure | 시작 압력 (Hydraulic Pipe LP 2종, Hydraulic Pipeline) | 0 Pa | |
| p0_vec, q0 | 시작 압력, 시작 유량 (Segmented Pipe LP) | 0 Pa, 0 m³/s | |
| init_pr_option, initial_pressure, initial_pressure_vector, initial_flow_rate | 시작값 (Segmented Pipeline). `sh.pipelines.enum.pipelinePresSpec` (same, custom) | same, 0 Pa, 0 Pa, 0 m³/s | |

저항 관 2종의 변수 `pressure_drop`, `flow_rate`는 우선순위가 None이다.

## 회전 관

- 원심 압력: P = ρ (W r_B)²/2. A 쪽에 더한다 (A는 회전축, B는 반지름 r_B).
- 오리피스: Δp = p_A + P − p_B, q = C_d A √(2/ρ) Δp/(Δp² + p_cr²)^(1/4), p_cr = ((p_A + P + p_B)/2 + p_atm)(1 − 0.999).

**대화 상자와 다름**: 임계 Reynolds 수 Re_cr는 결과에 영향이 없다 (505j의 쿠션과 같다).
**IL과 다름** (`rotating_channel_flow`): IL은 임계 Reynolds 수로 층류 경계를 정하고 질량 유량을 쓴다. SH는 압력비 0.999를 쓴다.

기본값: area 1e-4 m², r_B 0.03 m, C_d 0.6, Re_cr 12.

## 탱크 2종

q는 탱크로 들어가면 양이다. dV/dt = q이고 출력은 V다.

- 포트 압력: p_T = press + ρ g h + Δp(q). Δp는 505h의 국부 저항 식을 거꾸로 푼 값이다
  (K = loss_coeff, A = π d²/4, d = pipe_diam, p_cr = K (ρ/2)(15 ν/d)²). 505j의 저장조와 같다. 양쪽 방향에 같은 K를 쓴다.
- Constant Head Tank: h = fluid_level (일정). V는 h와 관계없이 적분만 한다.
- Tank: h = max(h(V), min_level). level_spec 1은 h(V) = V/tank_area, 2는 표 (fluid_volume_tab, fluid_level_tab)다.
  보간 1 선형, 2 수정 Akima. 외삽 1 끝 기울기, 2 끝값.

**빈 탱크를 막지 않는다**: 액체가 없어도 V가 0 아래로 계속 내려간다. h는 min_level에 머문다. 다시 채우면 V가 양수가 될 때까지 h가 오르지 않는다.
`fluid_level_check`는 기본값 0만 시험했다.

**IL과 다름** (`TankIL`): 입구가 하나다. 입구 높이가 없다. 나가는 흐름에만 있는 동압 대신 양쪽 방향의 손실 계수를 쓴다. 상태가 질량이 아니라 체적이다. 빈 탱크 모드가 없다.

| 이름 | 기본값 | 블록 |
|---|---|---|
| press | 0 Pa | 둘 다 |
| fluid_level | 1 m | Constant Head Tank |
| level_spec, tank_area | 1, 0.8 m² | Tank |
| fluid_volume_tab, fluid_level_tab | 16점 표 (0에서 0.0727 m³, 0에서 0.3 m, 0.02 m 간격) | Tank |
| interp_method, extrap_method | 1, 1 | Tank |
| pipe_diam, loss_coeff, g | 0.02 m, 1.2, 9.80665 m/s² | 둘 다 |
| min_level, fluid_level_check | 1e-3 m, 0 | Tank |

시작값은 변수 `volume`이다 (우선순위 High): Constant Head Tank 0.2 m³, Tank 20 L. Tank에는 우선순위 None인 `level` (0.025 m)도 있다.
표 방식에서는 기본 시작 체적 20 L 대신 다른 값을 쓰려면 `volume_specify`를 on으로 둔다.

## 부분 충전 수직관

A가 B보다 높이 H = elevation_A − elevation_B만큼 위에 있다. 입력 V는 A 위 탱크의 액체 체적, 출력 L은 관 수위 l이다.
q는 A에서 B로 흐르면 양이고, ρ와 g (9.80665 m/s², 매개변수 없음)는 일정하다.

- 운동량: p_A − p_B + ρ g l = f(Re) (L + L_add)(l/H)/D_h ρ q|q|/(2A²). 관성은 없다. q는 q_B다.
- 마찰 계수: Re ≤ Re_lam이면 s_factor/Re, Re ≥ Re_turb이면 f_H(Re) (Haaland).
  사이는 **s_factor/Re_lam과 f_H(Re_turb)를 잇는 직선**이다. 다른 관의 3차 이음과 다르다.
- 관의 액체 체적 V_p = A L l/H, dV_p/dt = q_A − q_B.
- 모드:
  1. 잠김 (V > minimum_volume): q_A = q_B. 수위는 그 값에 멈춘다. 관이 다 차지 않아도 그렇다.
  2. 넘침 (V ≤ minimum_volume, l = H, q_B < 0): q_A = q_B.
  3. 빈 관 (V_p = minimum_volume이고 q_B가 양이 될 상태): q_A = q_B = 0. 수위는 minimum_volume H/(A L)에 멈춘다.
  4. 그 밖: q_A = 0, 수위가 바뀐다.
- 시작 상태는 가득 찬 관이다 (l = H). 매개변수가 없다. 시작 시각 0의 기록은 넘침이어도 q_A = 0이다.

기록 변수 fr_coefficient는 Re를 10 아래로 내려가지 않게 자른 값이다. 압력 손실은 자르지 않은 Re의 층류 식을 따른다.

**IL과 다름** (`PartiallyFilledPipeIL`): 잠김 조건이 액위가 아니라 탱크 체적이다 (minimum_volume과 비교). 빈 관에서 유량이 0이다 (IL은 계속 흐른다).
수위 비 l/H의 아래 한계 0.01이 없다. 이음이 다르다. 시작 수위 매개변수가 없다.

주의: 빈 관에 유량 원천으로 액체를 빼면 풀리지 않는다.

기본값: cs_type 1 (1 원형, 2 비원형), d_in 0.1 m, area 0.08 m², D_h 0.1 m, s_factor 64, length 100 m, length_ad 50 m, minimum_volume 1e-4 m³,
Re_lam 2000, Re_turb 4000, roughness 5e-5 m, elevation_A 50 m, elevation_B 0 m.

## Hydraulic Fluid

포트 G가 연결된 회로의 유체를 정한다. 회로에는 상수 4개를 준다. 풀이 중에 온도는 바뀌지 않는다.

- ρ = ρ_i(T), ν = ViscDerFactor ν_i(T), β_l = β_i(T), 섞인 공기 비율 α = TrapAir. i는 유체 번호, T는 SysTemp다.
- 섞인 유체의 체적 탄성 계수는 Custom Hydraulic Fluid와 같다 (p_a = 절대 압력, k = 블록의 k_sh):
  β = β_l (1 + α r)/(1 + α r β_l/(k p_a)), r = (p_atm/p_a)^(1/k).
- ρ_i는 T의 1차식이다 (유체 1-22, 차이 1e-15). 물-글리콜과 물은 2차식이다.
- β_i는 유체 23, 24에서 3차식이다 (차이 1e-15). 나머지는 3차식으로 0.3-5 %까지만 맞는다. 정확한 식은 찾지 않았다.
- ν_i는 간단한 식 (Walther, 4차 log)으로 맞지 않는다. 표로 써야 한다.

그래서 Nuri에는 새 물성 식이 필요하지 않다. 온도에서 상수 4개를 정하는 함수만 있으면 `HydraulicFluid`로 충분하다.

**물성 표는 저장소에 넣지 않았다.** 이 저장소는 공개이고, 지금까지 MathWorks 기본 물성 표는 git이 무시하는 `local/`에만 두었다.
MATLAB에서 다음 명령이 24가지 유체의 5 K 간격 표 (1435줄)를 만든다: `simscape_lib_fluid_systems_sh_low_pressure_probe('fluids', 폴더)`.

SelFluid 번호와 온도 범위 (모두 위 한계는 250 °C):

| 번호 | 유체 | 아래 한계 °C | 번호 | 유체 | 아래 한계 °C |
|---|---|---|---|---|---|
| 1 | Skydrol LD-4 | −62 | 13 | ATF (Dexron III) | −46 |
| 2 | Skydrol 500B-4 | −62 | 14 | ISO VG 22 | −48 |
| 3 | Skydrol-5 | −62 | 15 | ISO VG 32 | −42 |
| 4 | HyJet-4A | −62 | 16 | ISO VG 46 | −39 |
| 5 | MIL-F-83282 | −52 | 17 | Brake fluid DOT 3 | −50 |
| 6 | MIL-F-5606 | −52 | 18 | Brake fluid DOT 4 | −50 |
| 7 | MIL-F-87257 | −62 | 19 | Brake fluid DOT 5 | −50 |
| 8 | Oil-10W | −54 | 20 | Gasoline | −52 |
| 9 | Oil-30W | −43 | 21 | Diesel fuel | −35 |
| 10 | Oil-50W | −36 | 22 | Jet fuel | −60 |
| 11 | Oil SAE-30 | −38 | 23 | Water-Glycol 60/40 | −32 |
| 12 | Oil SAE-50 | −36 | 24 | Water | 0 |

범위 밖의 온도를 주면 모델을 컴파일할 때 오류가 난다.

기본값: SelFluid 1, SysTemp 60 °C, TrapAir 0.005, ViscDerFactor 1, range_error 2 (절대 0 아래 압력의 처리, 시험하지 않음), suppress_warning false.

## 확인

기록 최댓값으로 나눈 최대 차이다. "적분"은 회로 전체를 따로 적분한 값 (RK4)과의 비교이고, 나머지는 식에 기록 값을 넣은 결과와의 비교다.

| 탐침 | 확인한 것 | 최대 차이 |
|---|---|---|
| resistive_pipe 1, 2, resistive_pipe_variable 1 | 압력 차 (층류, 전이, 난류) | 6.3e-15 |
| rotating_pipe 1, 2 | 원심 압력, 유량 | 7.2e-15 |
| constant_head_tank 1, 2, tank 1, 2, tank_empty 1 | 압력 | 1.8e-11 |
| tank_level 1-4 | 수위 (보간과 외삽 조합 4개) | 5.2e-15 |
| tank_empty 1 | 체적 (유량의 적분) | 5.6e-10 |
| pipe_lp, pipeline 단단한 벽, pipe_lp_variable 1 | 압력, 유량 (적분) | 1.2e-10 |
| pipe_lp 2, pipeline 2 (유연한 벽) | 압력, 유량, Δd (적분) | 1.0e-8 |
| segmented_pipe_lp, segmented_pipeline 1, 2 | 압력, 유량, Δd (적분) | 7.3e-8 |
| vertical_pipe 1-4 | 운동량 식, 마찰 계수 | 6.8e-11 |
| vertical_pipe 1, 2, 4 | 수위, 유량 (적분) | 1.7e-7 |
| vertical_pipe 3 (비우는 중에 잠김) | 수위, 유량 (적분) | 3.2e-6 (걸음을 줄이면 1.5e-4, 1.5e-5, 3.2e-6으로 준다) |
| Hydraulic Fluid 24가지, 60 °C와 100 °C | ρ, ν, β (TrapAir와 ViscDerFactor도 바꿈) | 8.9e-16 (물성 함수의 값과 비교) |

| 동적 기록 (모두 적분) | 내용 | 최대 차이 |
|---|---|---|
| pipe_lp | 두 탱크 사이의 관 | 2.0e-7 |
| pipe_lp_variable | 유연한 벽, 높이가 바뀜 | 4.9e-9 |
| resistive_pipes | 저항 관 2종과 체적실 | 3.6e-10 |
| segmented_pipe_lp | 구간 3개, 단단한 벽 | 4.3e-8 |
| pipeline | 단단한 벽 | 7.2e-9 |
| segmented_pipeline | 구간 3개, 유연한 벽, 다른 시작 압력 | 2.2e-9 |
| rotating_pipe | 회전 관과 체적실 | 3.7e-9 |
| vertical_pipe | 비우고 채워 넘침 | 2.4e-9 (시작 시각의 q_A는 빼고. 모드 설명 참고) |

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 유연한 벽의 유량이 V/β dp/dt + dV/dt와 4e-4만큼 다르다 | 벽 항에 (1 + p/β)가 곱해진다 | Nuri 체적실 식을 쓴다 | 해결 |
| Hydraulic Pipeline의 유연한 벽만 14 % 다르다 | Δd의 시작값이 K p₀다 | 블록별 시작값을 따로 적는다 | 해결 |
| 회전 관의 유량이 임계 Reynolds 수 식과 0.3 % 다르다 | 블록이 압력비 0.999를 쓴다 | 두 변형에서 확인 | 해결 |
| 빈 수직관에서 유량 원천이 액체를 빼면 멈춘다 | 빈 관은 유량이 0이다 | 압력 원천으로 비운다 | 우회 |
| 유체 4가지의 점성 확인이 틀린다 | 확인용 관이 난류였다 | 압력을 10 Pa로 낮춘다 | 해결 |
| 유체 물성 표를 공개 저장소에 둘 수 없다 | MathWorks 자료다 | `local/`에 두고 만드는 명령을 남긴다 | 결정 대기 중 |

시험하지 않은 것: range_error 1, fluid_level_check 1, elevation_A가 elevation_B보다 낮은 수직관, 구간 4개 이상인 관.

Nuri 패키지 코드는 바꾸지 않았다. 그래서 Julia 테스트는 실행하지 않았다.

## 질문

Hydraulic Fluid의 물성을 Nuri에 어떻게 넣을지 정해야 한다. 공개 규격과 제조사 자료로 표를 새로 만들거나, 사용자가 상수 4개를 직접 주게 할 수 있다.
