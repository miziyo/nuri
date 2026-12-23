# 505j 실린더, 축압기, 저장조 (SH) 탐침 보고서

Simscape Fluids (Hydraulics) `sh_lib`의 블록 13개다 (R2026a): Hydraulic Cylinders 10개, Accumulators 2개, Hydraulic Utilities의 Reservoir.
보호된 원본은 열지 않았다. 식은 압력, 유량, 속도를 강제한 기록과 simlog 내부 변수에서 찾았다. Nuri 구현은 아직 없다.
**IL과 다름**은 Nuri의 IL 블록 코드와 식이 다르다는 뜻이다. 압력은 계기 압력, 유량은 부피 유량 [m³/s], p_atm = 101325 Pa다.

## 만든 것

- `benchmarks/matlab/simscape_lib_fluid_systems_sh_cylinders_probe.m`: 탐침 40개. 변형의 매개변수는 각 탐침 함수에 있다.
- `benchmarks/matlab/simscape_lib_fluid_systems_sh_cylinders.m`: 동적 시험 모델 9개.
- `benchmarks/data/simscape_lib_fluid_systems_sh_cylinders_*.csv`: 동적 기록 9개, `..._probe_*.csv`: 탐침 기록 40개.
- 회로를 만드는 함수는 505i의 `simscape_lib_fluid_systems_sh_pumps_motors_probe('run', ...)`를 쓴다.

## 구성 요약

| 블록 | 안의 구성 | 상태 |
|---|---|---|
| Single-Acting Hydraulic Cylinder | Foundation 유압 변환기 (압축성 켬) + 정지 장치 + 위치 센서 | p, x (변환기, 정지 장치, 센서가 같은 x를 따로 적분) |
| Double-Acting Hydraulic Cylinder | 변환기 2개 + 정지 장치 | p_A, p_B, x |
| Single-, Double-Acting Rotary Actuator | 회전 변환기 1개 또는 2개 + 회전 정지 장치 + 선형 누설 저항 | p, θ |
| Double-Acting Actuator (H-G) | 유압 변환기 (A) + Foundation 기체 변환기 Translational Mechanical Converter (G) (B) + 정지 장치 | p_A (압축성 켬), 기체 p·T, x |
| 단순 (Simple) 실린더 2개 | 압력 × 면적 + 점성 꼴 정지 힘 | x |
| Cylinder Cushion | 고정 오리피스, 가변 오리피스, 체크 밸브 (A와 B 사이 병렬) + 플런저 변환기 (A, 압축성 끔) + 위치 센서 | x |
| Cylinder Friction, Centrifugal Force | 식 하나 | 없음 |
| Gas-Charged, Spring-Loaded Accumulator | 식 하나 | 체적 V |
| Reservoir | 일정 압력 + 돌아오는 관의 국부 손실 | 체적 V |

완전한 실린더에는 쿠션과 마찰이 없다. 따로 달아야 한다. 유압 변환기의 식은 Nuri의 `hydraulic_converters.jl`과 같다 (`hydraulic_density_ratio`, 시작 압력이 기준 밀도에 들어간다).
**IL과 다름**: IL 작동기의 방은 질량 유량과 IL 물성을 쓴다. SH는 부피 유량과 밀도 비 ρ/ρ₀를 쓴다.

## 포트

SourceFile은 `sh.` 뒤의 이름이다.

| 블록 | SourceFile | LConn | RConn |
|---|---|---|---|
| Gas-Charged Accumulator | accumulators.accumulator_gas | | A |
| Spring-Loaded Accumulator | accumulators.accumulator_spr | | A |
| Centrifugal Force in Rotating Cylinder | cylinders.rotating_cylinder_force | W (신호) C | R |
| Cylinder Cushion | cylinders.cylinder_cushion | C A | R B |
| Cylinder Friction | cylinders.cylinder_friction | A C | B R |
| Double-Acting Actuator (H-G) | cylinders.double_actuator_H_G | C A | p_out (신호) H R B |
| Double-Acting Hydraulic Cylinder | cylinders.cylinder_da | C A | R B |
| Double-Acting Hydraulic Cylinder (Simple) | cylinders.cylinder_da_simple | C A | R B |
| Double-Acting Rotary Actuator | cylinders.rotary_actuator_da | A B | S |
| Single-Acting Hydraulic Cylinder | cylinders.cylinder_sa | C A | R P (신호) |
| Single-Acting Hydraulic Cylinder (Simple) | cylinders.cylinder_sa_simple | C A | R P (신호) |
| Single-Acting Rotary Actuator | cylinders.rotary_actuator_sa | A | S |
| Reservoir | utilities.reservoir | V (신호) P R | |

위치 입력 방식 (`displacement_spec` = InputSignal)을 고르면 두 완전한 실린더에 신호 포트 `p_in`이 생기고, 단동 실린더의 출력 P는 없어진다.
회전 작동기의 축 포트는 S 하나이고 기준은 회전 기준이다.

## 공통: 정지 장치

완전한 실린더, 회전 작동기, H-G는 Foundation Hard Stop과 같은 힘을 쓴다 (Nuri `hard_stops.jl`).
침투 g, 침투 속도 v에서 F = K g + D v다.

- hardstop_model 1 (smooth): F에 y²(3 − 2y)를 곱한다 (y = min(|g|/transition, 1)). 당기는 힘은 0으로 자른다.
- hardstop_model 2: 침투가 깊어질 때만 D v를 더한다 (full undamped).
- hardstop_model 3: 늘 D v를 더하고 자르지 않는다 (full damped).

H-G는 이름 (simscape.enum.hardstop의 smooth, fullundamped, fulldamped, modechart)으로 고른다. smooth만 확인했다.

## 완전한 실린더

s = ±1은 `or` (Positive, Negative), v = v_R − v_C, z = s x는 덮개 A에서 잰 피스톤 거리다 (z(0) = init_pos).

- 방 A: 피스톤 거리 z, V_A = max(V_dead,A + S_A z, V_dead,A). 힘 s S_A p_A.
- 방 B: 피스톤 거리 L − z, V_B = max(V_dead,B + S_B (L − z), V_dead,B). 힘 −s S_B p_B.
- 유량: q = (ρ/ρ₀) S dz/dt + V d(ρ/ρ₀)/dp dp/dt (B는 dz/dt의 부호가 반대).
- 정지 장치: 0 ≤ z ≤ L. 단동 실린더의 출력 P는 센서의 x다.
- 위치 입력 방식: x = p_in을 그대로 쓴다 (z = s p_in). init_pos는 쓰지 않는다. 정지 장치도 p_in을 쓴다.

**IL과 다름**: 환경 압력 매개변수가 없다. 압축성을 끌 수 없다. 반발 계수 방식 (impact)이 없다.

| 매개변수 | 단동 | 복동 |
|---|---|---|
| 면적 | area 1e-3 m² | area_A 1e-3, area_B 0.5e-3 m² |
| 행정 | stroke 0.1 m | stroke 0.1 m |
| 사체적 | dead_vol 1e-4 m³ | dead_vol_A, dead_vol_B 1e-4 m³ |
| 시작 위치 | init_pos 0 m | init_pos 0 m |
| 시작 압력 | init_pressure 0 Pa | init_pressure_A, init_pressure_B 0 Pa |
| 그 밖 (공통) | k_sh 1.4, stiff 1e6 N/m, D 150 N·s/m, hardstop_model 1, transition 0.1 mm, or, displacement_spec | |

`or`는 `sh.cylinders.enum.MechOrientationTranslational`, `displacement_spec`은 `foundation.enum.DisplacementSpec` (Calculate, InputSignal)이다.

## 회전 작동기

z = s θ (θ는 축 각), z(0) = init_ang, D = displ이다. 식은 실린더에서 S를 D로, L을 stroke로 바꾼 것이다. 두 방의 D가 같다. 여기에

- 누설: 복동은 q = leak_coeff (p_A − p_B) (A에서 B로), 단동은 q = leak_coeff p_A (A에서 대기로).

**IL과 다름**: 누설이 있다. 방 B의 D를 따로 주지 않는다. 시작 압력 매개변수가 없다 (시작 압력 0).

기본값: displ 4.5e-5 m³/rad, stroke 5.1 rad, init_ang 0 rad, dead_vol (복동 dead_vol_A, dead_vol_B) 1e-4 m³, leak_coeff 1e-14 m³/(s·Pa),
k_sh 1.4, stiff 1e6 N·m/rad, damp 150 N·m·s/rad, hardstop_model 1, transition 0.001 rad, or 1 (1 정방향, 2 역방향).

## 단순 실린더

v = v_R − v_C, x는 그대로 적분한 위치 (x(0) = s init_pos), z = s x, w = s v다.

- 유량: q_A = s S_A v (들어오면 양), 복동의 기록 변수 flow_rate_B = s S_B v (B에서 나가면 양).
- 힘 (C에서 R로 미는 힘): F = s (S_A p_A − S_B p_B + F_stop).
- F_stop = −K_p (z − L) w (z > L이고 w > 0), K_p z w (z < 0이고 w < 0), 그 밖에는 0. K_p는 `penetr_coeff` [N·s/m²]다.

정지 힘은 침투와 침투 속도의 곱이라서, 멈춘 피스톤을 밀어내지 않는다. 힘이 계속 걸리면 천천히 더 들어간다.
단동의 출력 P는 부호를 바꾸지 않은 x다.

기본값: 복동 area_A 1e-3, area_B 0.5e-3 m², 단동 area 5e-4 m², stroke 0.1 m, init_pos 0 m, penetr_coeff 1e12 N·s/m², or 1.

## H-G 작동기

- 방 A (액체): compressibility 끔이면 q = s S_A v, 켬이면 실린더 방과 같다 (시작 압력 p0_A).
- 방 B (기체): V_B = V_dead,B + S_B (L − z). 기체가 피스톤에 주는 힘은 S_B (p_B − p_env)이고 방 A의 반대쪽이다. 열 포트 H가 있다.
  Foundation 기체 변환기가 그대로 들어 있다 (포트 B의 면적 area_B, 시작값 p0_B, T0_B).
- z(0) = x0. 정지 장치 0 ≤ z ≤ L. 기체 체적이 최소보다 작아지면 시뮬레이션이 멈춘다.
- 출력 p_out: FromA는 x, FromZero는 x − x(0) (시작 위치에서 잰 변위). 방향이 반대여도 부호를 바꾸지 않는다 (Negative는 FromZero로만 확인했다).

IL의 Double-Acting Actuator (G-IL) (`DoubleActingActuatorGIL`)과 구성이 같다. **다른 점**은 방 A가 유압 변환기라는 것이다 (A의 환경 압력은 대기압으로 고정).

기본값: piston_area_A 0.01 m², piston_area_B 0.01 m², stroke 0.1 m, x0 0 m, compressibility false, dead_volume_A 1e-4 m³, k_sh 1.4, p0_A 0 Pa,
area_B 1e-3 m², dead_volume_B 1e-4 m³, p0_B 0.101325 MPa (절대), T0_B 293.15 K, environment_spec atmospheric, p_environment 0.101325 MPa,
hardstop_model smooth, stiff_coeff 1e6 N/m, damping_coeff 150 N·s/m, transition 0.1 mm, coeff_rest 0.7, v_tol 0.001 m/s, f_tol 0.001 N.

## 쿠션

A에서 B로 흐르는 병렬 유량 3개다. 세 저항 모두 505h와 같은 식이다:
q = C_d A √(2/ρ) Δp/(Δp² + p_cr²)^(1/4), p_cr = ((p_A + p_B)/2 + p_atm)(1 − 0.999).

**문서와 다름 (대화 상자와 다름)**: 임계 Reynolds 수 3개 (orifice_Re, var_orif_Re, check_Re)는 결과에 영향이 없다. 층류 경계는 늘 압력비 0.999다.

1. 고정 오리피스: A = orifice_area.
2. 가변 오리피스: A = max(표(x), var_orif_leak). 표는 opening [mm], area [cm²]다. 보간 1 선형, 2 수정 Akima. 외삽 1 끝 기울기, 2 끝값.
3. 체크 밸브: A = clamp(A_leak + (A_max − A_leak)(p_A − p_B − p_crack)/(p_open − p_crack), A_leak, A_max). 매끈 함수가 없다.

위치 x는 x(0) = piston_init_pos에서 v = v_R − v_C를 적분한 값이다.
**방향 2 (`orient`)에서도 표는 부호를 바꾸지 않은 x로 읽는다.** 이때 piston_init_pos는 0 이하여야 한다. 그래서 방향 2에서는 표의 위치를 음수로 주어야 한다. 기본 표를 그대로 두면 쿠션 구간이 맞지 않는다.

플런저: 압축성 없는 유압 변환기가 포트 A에 달려 있다. 힘 s S p_A가 C에서 R로 밀고, 유량 s S v가 A로 들어간다 (S = piston_area).

**IL과 다름**: 플런저 힘과 밀어낸 유량이 있다 (IL 쿠션은 힘을 내지 않는다). 플런저 틈 대신 면적 표를 쓴다. 층류 경계가 압력비다.

기본값: piston_area 1e-4 m², piston_init_pos 0 m, orient 1, orifice_area 1e-6 m², orifice_C_d 0.7, orifice_Re 10, opening [−2 10 11 89 90 102] mm,
area [.004 .006 9 9 9 9] cm², var_orif_interp 1, var_orif_extrap 1, var_orif_C_d 0.7, var_orif_Re 10, var_orif_leak 1e-12 m², check_area 1e-4 m²,
check_cr_pr 0.5e5 Pa, check_op_pr 1.5e5 Pa, check_C_d 0.7, check_Re 10, check_leak_area 1e-12 m².

## 마찰

F_c = frc_preload + fr_coef (max(p_A, 0) + max(p_B, 0)), v = v_R − v_C, R의 움직임을 막는 힘:

- |v| ≥ vel_thr: F = sign(v) [F_c (1 + (frc_brkwy_coef − 1) exp(−trans_coef |v|)) + visc_coef |v|].
- |v| < vel_thr: F = v F(vel_thr)/vel_thr.

A, B로는 유량이 흐르지 않는다. **IL과 다름**: Stribeck 식과 tanh 대신 위 식을 쓴다 (모서리가 있다). 환경 압력 매개변수가 없다. F_c의 꼴은 같다.

기본값: frc_preload 10 N, fr_coef 1e-6 N/Pa, frc_brkwy_coef 1, visc_coef 100 N·s/m, trans_coef 10 s/m, vel_thr 1e-4 m/s.

## 회전 실린더의 원심력

F = s (π/4) ρ W² (r_o² − r_i²)(r_o² + r_i² − 2 r_p²). s = +1 (or 1)이면 R을 C에서 + 방향으로 민다. W는 신호 [rad/s]다.
식은 `rotating_cylinder_force`와 같다. **IL과 다름**: ρ를 매개변수로 직접 준다. 액체 포트가 없다.
기본값: r_o 0.1 m, r_i 0.05 m, r_p 0.06 m, density 880 kg/m³, or 1.

## 축압기

상태는 액체 체적 V, dV/dt = q다 (액체 압축성 없음). p는 V와 q의 함수다.

- 가스: p = (p_pre + p_atm)(V_T/(V_T − V))^k − p_atm + p_stop, V_C = V_T − V_dead.
- 스프링: p = p_pre + (p_max − p_pre) V/V_C + p_stop.
- p_stop = K_s (V − V_C) + K_d (V − V_C) max(q, 0) (V ≥ V_C), K_s V − K_d V min(q, 0) (V ≤ 0), 그 밖에는 0.
  K_s는 stiff_coeff [Pa/m³], K_d는 penetr_coeff [Pa·s/m⁶]다.

**IL과 다름**: 정지 항에 감쇠 K_d가 있다. 압력이 계기 압력이다. 액체 압축성이 없다.
V ≥ V_T이거나 압력이 절대 0보다 낮아지면 시뮬레이션이 멈춘다.

시작값은 변수 목표값이다: 가스 `liquid_volume`, 스프링 `fluid_volume` (둘 다 5e-3 m³, 우선순위 High). 유량과 압력 (`flow_rate`, `liquid_pressure` 또는 `fluid_pressure`)의 우선순위는 None이다.
스크립트로 바꾸려면 `<이름>_specify`를 on으로 두어야 한다. 이름만 바꾸면 무시된다.

기본값: capacity 8e-3 m³, dead_volume 4e-5 m³ (가스), pr_preload 10e5 Pa, pr_max 30e5 Pa (스프링), k_sh 1.4 (가스), stiff_coeff 1e10 Pa/m³, penetr_coeff 1e10 Pa·s/m⁶.

## 저장조

- 포트 P: p_P = press (일정).
- 포트 R: p_R = press + Δp, Δp는 505h의 국부 저항 식을 거꾸로 푼 값이다: K = loss_coeff, A = π d²/4 (d = ret_diam), 임계 Reynolds 수 15
  (p_cr = K (ρ/2)(15 ν/d)²). 역류에도 같은 K를 쓴다.
- dV/dt = q_P + q_R, 출력 V. V(0) = init_volume.

IL의 Tank (IL)과 다르다: 액체 높이와 단면적이 없다.
기본값: press 0 Pa, init_volume 0.02 m³, ret_diam 0.02 m, loss_coeff 1.

## 확인

기록 최댓값으로 나눈 최대 차이다. 압력은 따로 적분한 값 (RK4)과, 나머지는 식에 기록 값을 넣은 결과와 비교했다.

| 탐침 | 확인한 것 | 최대 차이 |
|---|---|---|
| friction 1, 2 | 힘 | 2.5e-15 |
| reservoir 1, 2 | 압력 차 | 2.2e-12 (유량 1e-8 m³/s 근처에서 상대 4e-3) |
| centrifugal_force 1, 2 | 힘 | 4.6e-15 |
| cushion 1, 2 | 유량 3개, 플런저 힘 | 3.0e-14 |
| cushion_motion 1-5 | 가변 오리피스 유량 | 4.8e-14 |
| gas_accumulator 1-3, spring_accumulator 1-3 | 압력 (양쪽 정지 포함) | 3.0e-14 |
| 단순 실린더 4개 | 힘, 유량 | 2.4e-14 |
| single_acting, double_acting 1-3 | 방 압력 (적분) | 9.5e-11 |
| single_acting, double_acting 4 (위치 입력) | 방 압력 (적분) | 4.3e-8 |
| 실린더 1-4 | 정지 힘 | 2.3e-14 |
| 회전 작동기 6개 | 방 압력 (적분), 정지 토크 | 1.3e-9, 6.4e-15 |
| hydraulic_gas 1-3 | 두 방의 힘, 기체 체적, 정지 힘 | 1.1e-13 |
| hydraulic_gas 2, 3 | 방 A 압력 (적분) | 5.3e-8 |

기체 방의 압력과 온도는 따로 적분하지 않았다. Foundation 기체 변환기의 내부 변수가 그대로 보이는 것으로 구성을 확인했다.

동적 모델은 회로 전체를 따로 적분했다 (표시한 것은 예외).

| 동적 기록 | 내용 | 최대 차이 |
|---|---|---|
| gas_accumulator | 3.0-8.9 MPa | V 2.3e-10 |
| spring_accumulator | 가득 찬 뒤 0.3 L 더 들어감 | V 5.8e-10 |
| single_acting | 위쪽 정지 장치에 닿음 | p 2.3e-8, x 2.2e-9, v 1.8e-8 |
| double_acting_friction_reservoir | 마찰, 저장조로 돌아오는 관 | p 7.0e-8, x 4.5e-9, v 1.1e-7 |
| rotary_actuators | 복동과 단동을 한 축에 묶음 | p 4.0e-9, θ 2.4e-11, ω 1.4e-9 |
| centrifugal_force | 질량과 용수철 | x 9.9e-11, v 2.1e-8 |
| hydraulic_gas | 기체 압력은 기록을 보간해 씀 | p 1.2e-4, x 2.1e-6, v 1.0e-4 |
| double_acting_cushion | 적분하지 않음. 유량 3개와 정지 힘을 식과 비교 | 1.4e-9 |
| simple_cylinders | 적분하지 않음. 힘을 식과 비교 | 1.4e-7 |

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 압력 원천에 체적실을 바로 달면 풀리지 않는다 | 압력의 시간 미분이 필요하다 | 사이에 저항을 둔다 | 해결 |
| 쿠션 유량이 임계 Reynolds 수 식과 맞지 않는다 | 블록이 압력비 0.999를 쓴다 | Reynolds 수와 면적이 다른 두 변형의 비가 같은 것으로 확인 | 해결 |
| 방향 2의 쿠션이 닫히지 않는다 | 표를 부호를 바꾸지 않은 위치로 읽는다 | 동적 모델의 표를 음의 위치로 준다 | 해결 |
| 체크 밸브가 여는 압력에서 시뮬레이션이 멈춘다 | 영교차가 되풀이된다 | 유지하는 탐침에서 영교차 검출을 끈다 | 우회 |
| 축압기 시작 체적이 바뀌지 않는다 | 변수 목표값은 `_specify`를 켜야 한다 | 켠다 | 해결 |
| 쿠션 동적 모델의 비교 적분이 발산한다 | 큰 오리피스 때문에 아주 뻣뻣하다 (RK4) | 기록 압력에 유량 식을 넣어 비교 | 받아들임 |

시험하지 않은 것: H-G의 smooth 아닌 정지 방식, H-G의 열 포트로 드나드는 열, 단동·복동 실린더의 위치 입력과 정지 방식 2, 3의 조합.

Nuri 패키지 코드는 바꾸지 않았다. 그래서 Julia 테스트는 실행하지 않았다.

## 질문

없음.
