# 505i Pumps and Motors (SH) 탐침 보고서

Simscape Fluids (Hydraulics) 라이브러리 `sh_lib/Pumps and Motors`의 블록 10개다 (R2026a, 11번째 블록은 없다).
보호된 원본은 열지 않았다. 식은 포트의 압력, 속도, 신호를 강제한 Simscape 기록에서 찾았다. Nuri 구현은 아직 없다.
비교 대상은 Nuri의 Isothermal Liquid (IL) 블록 코드다. **IL과 다름**은 그 코드의 식과 다르다는 뜻이다.

## 만든 것

- `benchmarks/matlab/simscape_lib_fluid_systems_sh_pumps_motors_probe.m`: 정적 탐침. 변형의 매개변수는 각 탐침 함수에 있다.
- `benchmarks/matlab/simscape_lib_fluid_systems_sh_pumps_motors.m`: 동적 시험 모델 9개. 포트판과 각 센서는 한 모델에 있다.
- `benchmarks/data/simscape_lib_fluid_systems_sh_pumps_motors_*.csv`: 동적 기록 9개 (0-1 s, 0.005 s 간격).
- `benchmarks/data/simscape_lib_fluid_systems_sh_pumps_motors_probe_*.csv`: 정적 기록 10개.

| 정적 기록 (probe_ 뒤) | 강제한 것 | 변형 | 줄 |
|---|---|---|---|
| machines, machines_fluid2 | 두 압력, 속도, 제어 위치 | 18 | 555 |
| centrifugal, centrifugal_fluid2 | 유량, 속도 | 8 | 346 |
| centrifugal_2d, centrifugal_2d_fluid2 | 유량, 속도 (ω > 0) | 4 | 250 |
| displacement | 제어 위치 | 8 | 121 |
| jet_pump | 세 압력 | 2 | 30 |
| porting_plate | 각도, 압력 차 | 6 | 620 |
| swash_plate_angle_sensor | 속도 둘, 피스톤 힘 (시간 기록) | 2 + 2 | 301 |

유체는 Custom Hydraulic Fluid 기본값 (ρ = 850 kg/m³, ν = 18e-6 m²/s)이다. fluid2는 ρ = 700, ν = 40e-6이다.

## 블록과 포트

SourceFile은 `sh.pumps_motors.` 뒤의 이름이다. 압력은 계기 압력, 유량은 부피 유량 [m³/s]이다. 축 포트는 S 하나이고 기준은 회전 기준 (0)이다 (IL은 R, C 둘).

| 블록 | SourceFile | LConn | RConn |
|---|---|---|---|
| Fixed-Displacement Pump | fx_displ_pump | S | P T |
| Fixed-Displacement Motor | hydraulic_motor | A B | S |
| Variable-Displacement Pump | pump_var_displ | C S | P T |
| Variable-Displacement Motor | motor_var_displ | A C B | S |
| Variable-Displacement Pressure-Compensated Pump | pump_var_displ_p_comp | S | P T |
| Centrifugal Pump | centrifugal_pump | S | P T |
| Jet Pump | jet_pump | A S | P |
| Swash Plate | swash_plate | A P | S |
| Porting Plate Variable Orifice | porting_plate_variable_orifice | G A | B |
| Angle Sensor | angle_sensor | W | A (신호) |

## 공통: 물성

밀도는 유체의 상수 ρ다. 압력과 섞인 공기로 바뀌지 않는다. **IL과 다름** (IL은 두 포트 밀도의 평균 ρ̄를 쓴다).
모든 블록에 체적과 압축성이 없다.

## 고정·가변 용량 펌프와 모터

펌프: Δp = p_P − p_T, q는 T에서 P로 흐르는 유량, τ는 축이 받는 토크. q = Dω − q_leak, τ = DΔp + τ_fr.
모터: Δp = p_A − p_B, q는 A에서 B로 흐르는 유량, τ는 축에 내는 토크. q = Dω + q_leak, τ = DΔp − τ_fr.
가변 용량에서 D_n = D_max, 고정 용량에서 D_n = D다.

`loss_spec`: 1 해석, 2 효율 표, 3 손실 표. IL의 입력 방식 두 가지 (EV·EM, LV·LM)는 없다.

- 해석 (1):
  - q_leak = K Δp, K = D_n ω_nom e/Δp_nom · (ρ_nom ν_nom)/(ρ ν). 펌프 e = 1 − η_v, 모터 e = 1/η_v − 1.
    **IL과 다름**: 점성 배율 (ρ_nom ν_nom)/(ρν)가 있다.
  - τ_fr = (τ₀ + k_p |Δp D/D_n|) tanh(4ω/(5e-5 ω_nom)). **IL과 다름**: 기계 효율이 없고 k_p (`torque_pressure_coeff`)를 직접 준다. tanh의 문턱은 같다.
- 효율 표 (2): 식은 IL과 같다. a = tanh(4Δp/Δp_th) tanh(4ω/ω_th), 가변 용량은 여기에 tanh(4D₀/D_th)를 곱한다.
  D₀는 매끈하게 만들기 전의 용량이다. 효율의 최소·최대 제한 매개변수는 없다.
- 손실 표 (3): q_leak은 Δp에 홀함수, τ_fr은 ω에 홀함수로 펼친다. 첫 절점 안쪽은 원점을 지나는 직선이다.
  **IL과 다름**: 고정 용량에도 tanh(4ω/ω_th)를 곱하지 않는다.
- 표는 이중 선형 보간, 축 밖은 끝값이다 (IL과 같다).

IL 코드 `displacement_machine_flows`의 손실 표 방식은 ω에 홀함수인 값에 tanh(4ω/ω_th)를 곱한다. 그러면 ω < 0에서도 τ_fr이 양이다.
IL 블록이 정말 그런지는 이번에 보지 않았다. ω < 0인 IL 기록으로 확인할 것을 권한다.

### 가변 용량의 D

s(x) = +1 (x ≥ 0), −1 (x < 0). D_th는 `displacement_threshold`다.

- mdl_type 1 (최대 용량과 행정): D₀ = clamp(C/stroke_max, −1, 1) √(D_max² − D_th²), D = s(D₀) √(D₀² + D_th²).
- mdl_type 2 (용량 표): D₀ = 표(C), D = clamp(s(D₀) √(D₀² + D_th²), −D_max, D_max). 표의 값은 D_max 이하여야 한다 (검사).
- interp_method 1 선형, 2 수정 Akima. extrap_method 1 끝 기울기로 직선 외삽, 2 끝값.

**IL과 다름**: IL은 용량을 입력으로 받는다. SH는 제어 위치 [m]를 받는다. C가 0을 지날 때 D가 −D_th에서 +D_th로 뛴다. 용량은 0이 되지 않는다.

### 기본값

| 매개변수 | 펌프, 모터 공통 기본값 |
|---|---|
| D (고정), D_max (가변) | 30 cm³/rev |
| stroke_max | 0.005 m |
| cntrl_mem_tab, displ_tab | [−.0075 −.0025 0 .0025 .0075] m, [−30 −19 0 19 30] cm³/rev |
| loss_spec, mdl_type, interp_method, extrap_method | 1 |
| w_nominal, pr_nominal | 188 rad/s, 100e5 Pa |
| visc_nominal, dens_nominal | 18 cSt, 900 kg/m³ |
| efficiency_vol | 0.92 |
| no_load_torque, torque_pressure_coeff | 0.05 N·m, 0.6e-6 N·m/Pa |
| p_diff_eff_TLU, p_diff_loss_TLU | [1e5 1e6 2e6] Pa |
| omega_eff_TLU, omega_loss_TLU | [25 50 100 200 300 400] rad/s |
| displacement_eff_TLU, displacement_loss_TLU | [−30 −19 19 30] cm³/rev |
| pressure_threshold, omega_threshold, displacement_threshold | 1e5 Pa, 10 rad/s, 0.5 cm³/rev |
| quadrant_check (가변: octant_check), pressure_check, min_valid_pressure | 0, 0, 0 Pa |

효율 표와 펌프 손실 표의 값은 IL 기본 표와 같다. 모터의 손실 표는 다르다 (행 Δp, 열 ω):

    vol_loss_TLU  = 1e-3 * [.0282 .0253 .0241 .0235 .0291 .0325; .2596 .1271 .1017 .0917 .1216 .1142; .7874 .1901 .141 .1211 .1797 .1978]  [m³/s]
    mech_loss_TLU = [.002 .002 .002 .002 .002 .002; .06 .055 .055 .055 .055 .05; .19 .19 .18 .18 .17 .16]  [N·m]

가변 용량의 표는 같은 표를 용량 4쪽에 되풀이한 것이다.

## 압력 보상 펌프

Δp = p_P − p_T.

- D = D_max clamp(1 − (Δp − p_set)/p_reg, 0, 1). 모서리에 매끈 함수가 없다.
- q = Dω − K Δp, K = D_max ω_nom (1 − η_v)/Δp_nom · (ρ_nom ν_nom)/(ρν).
- τ = D Δp η_v/η_tot. ω와 Δp의 부호에 상관없이 같은 식이다. Δp < 0이면 τ < 0이고 크기도 η_v/η_tot배다.

**IL과 다름**: 제어 포트 X, Y와 최소 용량, 매끈 함수, 속도에 따르는 마찰, 표 방식이 모두 없다. 용량은 0까지 줄어든다.

기본값: D_max 5e-6 m³/rad, pr_set 100e5 Pa, pr_reg 6e5 Pa, efficiency_vol 0.85, efficiency_tot 0.75, pr_nominal 100e5 Pa,
w_nominal 188 rad/s, visc_nominal 18 cSt, dens_nominal 950 kg/m³.

## 원심 펌프

q는 T에서 P로 흐르는 유량, Δp = p_P − p_T, ω_r = `ref_velocity`, ρ_r = `ref_density`, a = ω/ω_r다.
**IL과 다름**: 해석 방식의 식이 전혀 다르다 (양정이 아니라 압력 다항식, 누설 저항, 축 마찰).

### mdl_type 1: 다항식

ω > 0일 때 x = q/a이고

- 이상 압력 p_i(q) = ρ a² k (c₁ − c₂ x). k는 `c_f`다.
- 실제 압력 p(q) = ρ a² (k (c₁ − c₂ x) − c₃ x² − c₄ (q_D − x)²). q_D는 `design_del`이다.
- 0 ≤ q ≤ q_max: Δp = p(q), τ = T₀ + k_p Δp + p_i(q) q/ω. q_max는 p(q_max) = 0인 양의 유량이다.
- q < 0: Δp = p(0) − R q, τ = T₀ + k_p Δp. R은 `leak_resistance`다.
- q > q_max: Δp = −R (q − q_max), τ = T₀.

ω ≤ 0이면 Δp = −R q, τ = T₀다. 정지해도 τ = T₀ (양)이다. `omega_threshold`는 이 방식에 영향이 없다.
누설 저항은 곡선이 끝난 뒤의 직선 기울기로만 쓰인다. 곡선 안의 누설 유량은 없다.

### mdl_type 2: 1-D 표

ω_s = s(ω) √(ω² + ω_th²), ω_th = `omega_threshold` (1e-9 rad/s), x = q ω_r/ω_s:

- Δp = (ρ/ρ_r)(ω/ω_r)² p_표(x), τ = (ρ/ρ_r)(ω/ω_r)² P_표(x)/ω_r.

ω < 0에서도 같은 식이다 (Δp의 부호가 바뀌지 않는다). **IL과 다름**: IL은 속도 문턱이 ω_r의 비율이고, 양정 표와 다른 매끈 식을 쓴다.

### mdl_type 3: 2-D 표

- Δp = (ρ/ρ_r) p_표(q, ω), τ = (ρ/ρ_r) P_표(q, ω)/ω. ω → 0에서 토크가 발산하고 ω = 0에서 풀이가 멈춘다. `omega_threshold`는 영향이 없다.
- 압력 표는 `press_diff_2D`, 일률 표는 `power_2D`다. **IL과 다름**: IL은 표의 가장 작은 속도 아래에서 따로 처리한다.

### 보간

- interp_method 1 (이중) 선형, 2 수정 Akima. extrap_method 1 직선 외삽, 2 끝값.
- 2-D 수정 Akima는 쌍삼차 Hermite다. 1차 기울기는 각 격자선의 수정 Akima다.
  혼합 기울기는 절점 둘레의 혼합 차분 4개를 두 방향의 Akima 가중치로 평균한 값이다. 표 가장자리의 혼합 차분은 직선으로 늘린다.
  한 방향씩 차례로 보간하면 맞지 않는다 (상대 차이 1e-4).
- 2-D 수정 Akima의 직선 외삽 (표 밖)은 기록만 있고 식을 맞추지 않았다.

### 기본값

| 매개변수 | 기본값 |
|---|---|
| c_1, c_2, c_3, c_4 | 326.8 Pa·m³/kg, 3.104e4 Pa·s/kg, 1.097e7, 2.136e5 Pa·s²/(kg·m³) |
| c_f | 0.8 |
| design_del, ref_velocity, ref_density | 130 lpm, 1770 rpm, 920 kg/m³ |
| leak_resistance, T_const, trq_press_coeff | 1e8 Pa·s/m³, 0.1 N·m, 1e-6 N·m/Pa |
| pump_del_1D, press_diff_1D | [0 28 90 130 154 182] lpm, [2.6 2.4 2 1.6 1.2 .8] bar |
| pump_del_power_1D, power_1D | [0 20 … 160] lpm, [220 280 310 360 390 420 480 500 550] W |
| pump_vel_2D | [3200 3300 3400 3500] rpm |
| pump_del_2D, pump_del_power_2D | [0 50 … 350] lpm |

    press_diff_2D = [8.3 8.8 9.3 9.9; 7.8 8.3 8.8 9.4; 7.2 7.6 8.2 8.7; 6.5 7 7.5 8; 5.6 6.1 6.6 7.1; 4.7 5.2 5.7 6.2; 3.4 4 4.4 4.9; 2.3 2.7 3.4 3.6]  [bar]
    power_2D = [1223 1341 1467 1600; 1414 1551 1696 1850; 1636 1794 1962 2140; 1941 2129 2326 2540; 2224 2439 2660 2910; 2453 2691 2947 3210; 2757 3024 3307 3608; 2945 3230 3533 3854]  [W]

## 제트 펌프

A 구동, S 흡입, P 출구. p_N은 목 입구 압력, b = A_n/A_th, M = q₂/q₁이다. 출구 유량은 q₁ + q₂다.

- 노즐: q₁ = A_n √(2 max(p_A − p_N, 10 Pa)/(ρ(1 + K_n))).
- 흡입: q₂ = (A_th − A_n) s(e) √(2|e|/(ρ(1 + K_en))), e = p_S − p_N.
- 목과 확산부: p_P − p_N = (ρ/2)(q₁/A_n)² [2b + 2M²b²/(1 − b) − (1 + K_th + K_di + a²) b² (1 + M)²].
- 기록 변수 efficiency = (p_P − p_S) q₂/((p_A − p_P) q₁).

**IL과 다름**: 층류 매끈 함수가 없다. 구동 유량은 거꾸로 흐르지 않고 바닥값 (10 Pa)에 머문다. 압력 하한이 없어서 p_N이 절대 진공보다 낮아진다.
제곱 손실은 IL과 같은 꼴이다. 목 면적 A_th를 직접 준다 (IL은 면적비).
세 압력이 같으면 q₁ = q₂ 자리에서 0으로 나누어 시뮬레이션이 멈춘다. 기본값 변형을 시간에 따라 넓게 바꾸면 노즐 바닥값에서 영교차가 되풀이되어 멈췄다.

기본값: A_n 1e-4 m², A_th 4e-4 m², a 0.224, K_n 0.05, K_en 0.005, K_th 0.1, K_di 0.1.

## 사판

상태는 회전자 각 θ (시작값 `phase_angle`)와 구동기 변위 x (시작값 `act_init_disp`)다. c = h (x/L_a)/√(1 + (x/L_a)²)/L_a일 때

- v_P = −((r/L_a) cos θ + c) v_A + (r/L_a) x sin θ · ω. IL과 같다.
- τ_S = −(r/L_a) x sin θ F_P + μ r² ω. IL과 같다.
- F_A = ((r/L_a) cos θ − c) F_P. **IL과 다름**: c의 부호가 반대다.

h ≠ 0이면 SH 블록의 일률이 보존되지 않는다 (2 c F_P v_A만큼 어긋난다). h의 기본값은 0이므로 기본값에서는 드러나지 않는다.

기본값: act_arm 0.065 m, pitch_rad 0.05 m, h_off 0 m, phase_angle 0 rad, act_init_disp 0 m, mu_visc 50 N·s/m.

## 포트판 가변 오리피스

γ = G + `phase_angle`, W = d/R (d `orifice_diam`, R `piston_pitch_radius`), γ_p = `pressure_angle`, γ_s = `tr_slot_angle`이다.
−2π ≤ γ < 0이면 2π를 더하고, 2π ≤ γ < 4π이면 2π를 뺀다. 그 밖의 각도에서는 면적이 A_leak뿐이다 (포트가 다시 열리지 않는다).
각 센서의 출력은 [0, 2π)라서 함께 쓰면 문제가 없다.

- 면적 A = A_leak + A_slot λ(γ) + (πd²/4) min(ℓ(γ_p + W/2 − γ), ℓ(γ − π + W)).
- ℓ(δ) = (2/π)(acos z − z√(1 − z²)), z = clamp(2R sin(max(δ, 0)/2)/d, 0, 1).
- λ는 슬롯이 여는 비율이다. γ_p − W/2 − γ_s에서 γ_p − W/2까지 0에서 1로 직선으로 늘고, γ_p + W/2까지 1이고,
  그 뒤 0.01 rad 동안 0으로 직선으로 준다. 이 0.01 rad는 고정값이다 (γ_s를 바꿔도 같다). 닫히는 쪽에는 슬롯이 없다.
- 유량: q = C_d A √(2/ρ) Δp/(Δp² + p_cr²)^(1/4), p_cr = (ρ/2)(Re_cr ν/(C_d D_H))², D_H = √(4A/π).

**IL과 다름** (Valve Plate Orifice): 전이 슬롯이 있다. 매끈 함수 σ가 없다. W는 2 asin(d/(2R))가 아니라 d/R다. 유량 식의 꼴은 같다.
검사: 0 < γ_s ≤ γ_p − W/2, γ_p ≤ 3W/2.

기본값: piston_pitch_radius 0.05 m, orifice_diam 0.005 m, pressure_angle 0.06 rad, phase_angle 0 rad, tr_slot_angle 0.01 rad,
tr_slot_area 1e-6 m², C_d 0.65, Re_cr 12, A_leak 1e-9 m².

## 각 센서

dθ/dt = ω, θ(0) = `phase_angle` (기본값 0), 출력 A = mod(θ, 2π) [rad]. 토크는 0이다.

## 확인

위 식을 기록의 모든 줄에 넣어 비교했다. 표는 기록 최댓값으로 나눈 최대 차이다.

| 기록 | 변형 | 최대 차이 |
|---|---|---|
| machines (두 유체) | 펌프·모터 16개, 유량과 토크 | 8.0e-14 |
| machines (두 유체) | 압력 보상 펌프 2개 | 3.6e-14 |
| displacement | 8개 | 1.4e-15 |
| centrifugal (두 유체) | 다항식 3개 | 1.2e-12 |
| centrifugal (두 유체) | 1-D 표 5개 | 4.2e-15 |
| centrifugal_2d (두 유체) | 선형 2개 | 1.2e-14 |
| centrifugal_2d (첫 유체) | 수정 Akima, 끝값 (전체), 직선 외삽 (표 안 153점) | 4.1e-15 |
| jet_pump | 2개 | 유량 6.3e-17 m³/s, 출구 압력 식 1.5e-8 Pa |
| porting_plate | 6개, −2π ≤ γ < 4π | 1.8e-14 |
| swash_plate_angle_sensor | 사판 2개, 센서 2개 | 5.6e-15, 5.3e-14 rad |

동적 기록에서는 포트의 압력, 속도, 신호를 위 식에 넣어 유량과 토크를 비교했다. 회로 전체를 따로 적분하지는 않았다.

| 동적 기록 | 내용 | 최대 차이 |
|---|---|---|
| fixed_pump | 최고 5.4 MPa | 2.6e-15 |
| fixed_motor | 손실 표, 최고 65 rad/s | 1.4e-15 |
| variable_pump | 효율 표, 제어 위치 변화 | 2.5e-13 |
| variable_motor | 용량 표, 해석 손실 | 4.3e-15 |
| pressure_compensated_pump | 최고 10.07 MPa (용량이 12% 준다) | 1.2e-12 |
| centrifugal_pump | 다항식, 최고 1.6e5 Pa | 6.8e-12 |
| jet_pump | p_A 1-3 MPa | 출구 압력 식 2.1e-6 Pa |
| swash_plate | h = 0.02 m | 1.3e-11 |
| porting_plate_angle_sensor | 축 0 → 30 rad/s | 1.9e-11 |

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 원심 펌프 2-D 토크가 점마다 다르게 어긋난다 | 점 사이에서 τ = P/ω가 직선이 아니어서 출력 보간이 틀린다 | 점마다 0.9 s 동안 값을 유지하고 그 끝 값을 쓴다 | 해결 |
| 원심 펌프 2-D가 ω = 0에서 멈춘다 | 토크 = 일률/ω | ω > 0만 기록 | 받아들임 |
| 제트 펌프가 시작에서 멈춘다 | 유량이 모두 0이면 0으로 나눈다 | 압력을 다르게 하고 점마다 따로 푼다 | 우회 |
| 사판 세 개를 한 힘 원천에 달면 특이 행렬이 된다 | 운동이 다른 피스톤을 한 절점에 묶었다 | 힘 원천을 나눈다 | 해결 |
| 용량이 0 부근에서 비례하지 않는다 | 용량 문턱의 매끈 식 | 제어 위치를 1e-9 m까지 줄여 식을 찾았다 | 해결 |
| 포트판 슬롯 면적이 슬롯 각과 맞지 않는다 | 줄어드는 폭이 고정값 0.01 rad다 | 슬롯 각 5개로 확인 | 해결 |

시험하지 않은 것: 경고와 오류 옵션 (quadrant_check, octant_check, pressure_check), 2-D 수정 Akima의 직선 외삽.

Nuri 패키지 코드는 바꾸지 않았다. 그래서 Julia 테스트는 실행하지 않았다.

## 질문

없음.
