# 작업 505h: Hydraulics (SH) 국부 저항 6종

작업 폴더 lib_fluid_systems. 블록: Elbow, Local Resistance, Gradual Area Change, Sudden Area Change, T-junction, Pipe Bend
(sh_lib/Local Hydraulic Resistances). 원본은 모두 .sscp (암호화)다. 식은 PC Simscape 탐침에서 찾았다
([505h 탐침 보고](../reports/505h-sh-local-resistances-probe.md)). 결과는 [505h 보고](../reports/505h-sh-local-resistances.md).

## 파일

- packages/NuriNetwork/src/lib_fluid_systems/sh_local_resistances.jl: 공통 저항 식, 표 방식, 앞의 5종.
- packages/NuriNetwork/src/lib_fluid_systems/sh_pipe_bend.jl: Pipe Bend (압축성 있음·없음).
- packages/NuriNetwork/test/lib_fluid_systems/sh_local_resistances.jl: Simscape 기록 대조, 회로망, 케이스 파일.
- 케이스 파일 type: hydraulic_elbow, hydraulic_local_resistance, hydraulic_gradual_area_change,
  hydraulic_sudden_area_change, hydraulic_t_junction, hydraulic_pipe_bend (case_registry_fluid_systems.jl).

## 공통 저항 식 (`sh_resistance_flow`)

Δp = p_A − p_B, A = 면적, D_h = √(4A/π), K̄ = (K_d + K_r)/2.

- 층류 경계 압력 p_cr: `:pressure_ratio`이면 ((p_A + p_B)/2 + p_atm)(1 − B_lam), `:reynolds`이면 K̄ ρ/2 (Re_cr ν/D_h)².
- K = K̄ + (K_d − K_r)/2 · tanh(3 Δp/p_cr).
- q = A √(2/(ρK)) Δp / (Δp² + p_cr²)^(1/4).

## 블록별 손실 계수

- Elbow: `:smooth` K = 30 f_T(D) g(θ), g(θ) = 0.0148 θ − 3.9716e-5 θ² (θ deg), `:miter` K = f_T(D) m(θ).
  f_T는 SH Crane 표 (IL 표와 다름). K_d = K_r. 5 mm ≤ D ≤ 100 mm.
- Local Resistance: 상수 K_d, K_r, 또는 표 방식.
- Gradual Area Change (A가 작은 쪽, r = A_s/A_l): α < 45°이면 확대 K_d = k 2.6 sin(α/2)(1 − r)²,
  α ≥ 45°이면 k (1 − r)². 축소 K_r = k 0.5 (1 − r)^0.75 · (α < 45°이면 1.6 sin(α/2), 아니면 √(sin(α/2))). 표 방식은 k를 곱하지 않는다.
- Sudden Area Change: K_d = k (1 − r)², K_r = k 0.5 (1 − r)^0.75.
- T-junction: 공통 저항 3개 A→B (주관), A→A1 (가지), A1→B (가지). 내부 절점 없음.
- Pipe Bend: 곧은 관 (길이 Rθ, 층류 64/Re, Re 2000–4000 3x²−2x³ 섞기, Haaland) + 굽힘 저항 K = f_T k_b(R/D) g(θ)
  (`:reynolds`, Re_cr). 압축성 있음이면 저항 K/2, 관 L/2, 부피 AL, 관 L/2, 저항 K/2. 체적 탄성 E(p)는 섞인 공기 식 (n = 1.4).

## 표 방식 (`sh_table_pressure_drop`)

Re = q D_h/(A ν), K(Re)는 표 (보간 linear 또는 smooth = makima, 외삽 linear 또는 nearest).
|q| ≥ 1e-6 m³/s이면 Δp = K ρ/(2A²) q|q|. 그보다 작으면 Δp는 ±1e-6 사이 직선이다. 내부 미지수는 q다.

## 미룬 것

- 압축성 Pipe Bend의 공기 섞임 이외 체적 탄성 방식.
- SH 다른 블록 (관, 펌프, 밸브 밖 장치) 은 다음 묶음.
