# 작업 505k: Hydraulics (SH) 저압 블록, 관로, Hydraulic Fluid

작업 폴더 lib_fluid_systems. 블록: sh_lib/Low-Pressure Blocks 8개, Pipelines 3개, Hydraulic Utilities의 Hydraulic Fluid.
원본은 .sscp다. 식과 내부 구성은 PC Simscape 탐침에서 찾았다 ([505k 탐침 보고](../reports/505k-sh-low-pressure-probe.md)).
결과는 [505k 보고](../reports/505k-sh-low-pressure.md).

## 파일

- packages/NuriNetwork/src/lib_fluid_systems/sh_low_pressure.jl: 블록 12종과 식 함수.
- packages/NuriNetwork/test/lib_fluid_systems/sh_low_pressure.jl: 식 탐침, 동적 기록 8개 회로망, 빈 탱크 기록.
- 케이스 파일 type: hydraulic_resistive_pipe_lp, hydraulic_resistive_pipe_lp_variable_elevation, hydraulic_pipe_lp,
  hydraulic_pipe_lp_variable_elevation, hydraulic_pipeline, hydraulic_segmented_pipe_lp, hydraulic_segmented_pipeline,
  hydraulic_rotating_pipe, hydraulic_constant_head_tank, hydraulic_tank, hydraulic_partially_filled_vertical_pipe_lp,
  hydraulic_fluid_sh.

## 블록과 포트

압력은 계기 압력, 흐름량은 부피 유량 [m³/s]다. 유체는 회로망의 Custom Hydraulic Fluid (`with_domain_parameters`)다.

| Nuri 이름 | Simscape 블록 | 포트 | 입력, 상태, 출력 |
|---|---|---|---|
| HydraulicResistivePipeLP | Resistive Pipe LP | A, B | 내부 미지수 q |
| HydraulicResistivePipeLPVariableElevation | Resistive Pipe LP with Variable Elevation | A, B | 입력 z_A, z_B [m] |
| HydraulicPipeLP | Hydraulic Pipe LP | A, B | 상태 p (유연한 벽이면 Δd) |
| HydraulicPipeLPVariableElevation | Hydraulic Pipe LP with Variable Elevation | A, B | 입력 z_A, z_B |
| HydraulicPipeline | Hydraulic Pipeline | A, B | 상태 p (Δd) |
| HydraulicSegmentedPipeLP | Segmented Pipe LP | A, B | 상태 q_j (N + 1개), p_i (N개), (Δd_i) |
| HydraulicSegmentedPipeline | Segmented Pipeline | A, B | 같음 |
| HydraulicRotatingPipe | Rotating Pipe | A, B | 입력 W [rad/s] |
| HydraulicConstantHeadTank | Constant Head Tank | T | 상태 V, 내부 미지수 q, 출력 V |
| HydraulicTank | Tank | T | 상태 V, 내부 미지수 q, 출력 V |
| HydraulicPartiallyFilledVerticalPipeLP | Partially Filled Vertical Pipe LP | A, B | 입력 V [m³], 상태 l, 출력 l |
| HydraulicFluidSH | Hydraulic Fluid | G | `CustomHydraulicFluid`를 돌려준다 |

관 7종은 한 부품 `SHPipe{E}` (E: 높이 입력)의 생성 함수다. 탱크 2종은 `SHTank`, 수직관은 `SHVerticalPipe`다.
Simscape 포트 순서는 탐침 보고의 표와 다르다 (Nuri는 A, B 순, 신호는 입력).

## 식

### 관 (`SHPipe`)

체적실이 N개이면 A에서 B로 저항 관 N + 1개와 체적실 N개가 번갈아 있다. 저항 관만 있는 관은 N = 0, LP 관과 관로는 N = 1이다.

- 저항 관 j: P_{j−1} − P_j = Δp_f(q_j, L_t) − ρ g Δz_t, L_t = (L + L_add)/(N + 1), Δz_t = (z_A − z_B)/(N + 1).
  Δp_f는 `pipe_friction_loss`다 (층류 f_s ν L_t ρ q/(2 D_h² S), 난류 Haaland, Re_lam과 Re_tur 사이 3차 이음).
- 구간 관은 같은 식의 왼쪽에 ρ L/((N + 1) S) dq_j/dt를 더한다 (관성에는 추가 길이를 넣지 않는다).
- 체적실 i (길이 L/N): 단단한 벽 q_i − q_{i+1} = (S L_c/β(p)) dp/dt.
  유연한 벽 dΔd/dt = (K p − Δd)/τ, V = π (d + Δd)² L_c/4, q_i − q_{i+1} = (V/β) dp/dt + (π (d + Δd) L_c/2)(1 + p/β) dΔd/dt.
- 시작값: 체적실 압력은 스칼라 또는 체적실마다의 벡터, 관성 유량은 모두 q₀. Δd는 Hydraulic Pipeline만 K p₀, 나머지는 0.
- 유연한 벽은 원형 단면만 받는다. 저항 관에는 벽이 없다.

### 회전 관

P = ρ (W r_B)²/2, q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^¼, Δp = p_A + P − p_B, p_cr = ((p_A + P + p_B)/2 + p_atm)(1 − 0.999).
대화 상자의 Re_cr는 결과에 영향이 없다.

### 탱크

T로 들어가는 q에 대해 p_T = p_press + ρ g h + Δp(q), dV/dt = q.
Δp는 국부 저항 식 q = C Δp/(Δp² + p_cr²)^¼ (C = S √(2/(ρ K)), S = π d²/4, p_cr = K ρ/2 (15 ν/d)²)을 거꾸로 푼
Δp = q √((q² + √(q⁴ + 4 C⁴ p_cr²))/(2 C⁴))다. h는 Constant Head Tank에서 일정, Tank에서 max(V/S_tank, h_min)
또는 max(표 h(V), h_min)다. 빈 탱크를 막지 않는다 (V < 0이어도 계속 적분).

### 부분 충전 수직관

p_A − p_B + ρ g l = f(Re) (L + L_add)(l/H)/D_h ρ q|q|/(2 S²), g = 9.80665. f는 층류 f_s/Re, 난류 Haaland,
그 사이는 f_s/Re_lam과 f_H(Re_tur)를 잇는 직선이다. S L/H dl/dt = q_A − q.
모드: 0 부분 충전 (q_A = 0), 1 잠김 (V > V_min, q_A = q, l 멈춤), 2 넘침 (l = H, q < 0, q_A = q),
3 빈 관 (l = l_min = V_min H/(S L), q = q_A = 0). 감시 함수는 docstring에 있다. 시작은 가득 찬 관 (l = H)이다.

### Hydraulic Fluid

Simscape는 유체 24가지의 ρ(T), ν(T), β(T) 표를 쓴다. 표는 MathWorks 자료라 저장소에 넣지 않는다.
`HydraulicFluidSH`는 사용자가 준 ρ, ν, β에 점성 보정 계수를 곱한 ν와 섞인 공기 비율로 `CustomHydraulicFluid`를 만든다.

## 합격 기준

- 식 탐침: 저항 관 3변형 압력 차, 회전 관 2변형 유량과 원심 압력, 탱크 4변형 포트 압력과 수위, 수직관 4변형 운동량 식.
- 동적 기록 8개 (관 LP와 두 탱크, 높이가 바뀌는 유연한 관, 저항 관 2종과 체적실, 구간 관 LP, 관로, 유연한 구간 관로,
  회전 관, 수직관)와 빈 탱크 기록을 회로망으로 1e-7 안에서 맞춘다.
- 케이스 파일로 12종을 모두 만든다.
