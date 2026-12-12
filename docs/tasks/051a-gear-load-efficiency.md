# 051a — 부하 의존 효율 기어 (Simple Gear·Harmonic Drive의 `loadDependent`, `temperatureLoad`), Simple Gear with Variable Efficiency

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/051-gear-losses.md`(통합 손실 식, 열 처리 구조, 표 구간 모드, CLI 규칙), `packages/NuriNetwork/src/gears.jl`(`SimpleGear`), `packages/NuriNetwork/src/gear_loss.jl`(`GearLoss`, 공용 도우미), `packages/NuriNetwork/src/gear_assemblies.jl`(`ThermalGear`, `HarmonicDrive`), `packages/NuriNetwork/src/network_case.jl`(CLI 키 표), `packages/NuriNetwork/test/gear_losses.jl`(051 테스트), `benchmarks/gear_fixtures.jl`, `benchmarks/bench_gears.jl`를 읽는다. 참고: `prototypes/051a-gears/notes.md`(Simscape 시험 결과), `prototypes/051a-gears/models.jl`(시험 모델), `prototypes/051a-gears/nuri_proto.jl`(시제품 부품 `LoadGearP`, `VarGearP`와 모델 조립 `nuri_system`), `prototypes/051a-gears/reference.jl`(독립 기준해), `prototypes/051a-gears/measure.jl`(오차 측정), `prototypes/051a-gears/static.jl`(단위 테스트 1의 기대값), `prototypes/051a-gears/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_gears_load.m`(Simscape 시험 모델), `benchmarks/matlab/simscape_gears_load_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~051의 규칙은 그대로 둔다.

## 목표

1. `SimpleGear`와 링 고정 `HarmonicDrive`에 효율 모델 두 개 (`:load_dependent`, `:temperature_load`)를 더한다.
2. 새 부품 `SimpleGearVariableEfficiency` (Simscape Simple Gear with Variable Efficiency)를 만든다.
3. 시험 모델 7개를 독립 기준해와 Simscape에 비교하고, 같은 정확도의 속도를 Simscape와 비교한다.

## 배경

기호 (051과 같다): g = ratio, s = −1 (`:opposite`), +1 (`:same`). 제약 ω_B = s g ω_F. 내부 미지수 t_B (B의 맞물림 토크)와 λ. F의 맞물림 토크는 t_F = −s g λ다. 포트 흐름 (마디에서 부품으로 들어가는 값): B에 t_B + μ_B ω_B, F에 t_F + μ_F ω_F. 내부 식 1은 속도 제약 ω_B − s g ω_F = 0 (051 `SimpleGear` 손실 모델과 같다). 아래는 내부 식 2 (손실 식)다.

### 부하 의존 효율 (`:load_dependent`, Simscape `loadDependent`, `notes.md` 1절)

매개변수: τ_i 무부하 입력 토크 [N·m] (`T_noload`), T_n 정격 출력 토크 [N·m] (`T_nom`), η 정격 효율 (`efficiency_nom`), ω_th 속도 문턱 [rad/s] (`w_thr`).

    th = tanh(4 ω_F / ω_th),   a = σ_ω th
    F 출력 (σ_ω σ_t < 0):  c = 1 / (1 − a (1 − η_o)),   1/η_o = 1/η − g τ_i / T_n
    F 입력 (σ_ω σ_t > 0):  c = 1 / (1 + a (1/η_i − 1)),  η_i = η + g τ_i / T_n
    손실 식:  R = t_B − c λ − s τ_i th = 0

- σ_ω, σ_t는 모드가 정하는 ω_F, t_F의 부호다 (아래 "모드"). 모드가 맞으면 a = |th|다.
- Simscape 식 (`notes.md` 1절)은 t_id = −s g t_B, t_id = c t_F − g τ_i th다. t_F = −s g λ를 넣으면 위 R이 된다.
- 시험 잔차: 7개 시험 모델 (LD1~LD7) 최대 1.9e-8. Harmonic Drive 링 고정 (HL1, HL2)은 g = n_E/(n_C − n_E), `:opposite`인 Simple Gear와 같은 식이다.
- c 자체는 t_F = 0에서 두 분기의 값이 다르다. 그러나 λ = t_F/(−s g)가 0이므로 손실 식의 항 c λ는 연속이고 기울기만 불연속이다 (Codex 질문 3, 2026-12-12). a = σ_ω th는 ω_F = 0에서 기울기가 불연속이다. 그래서 사분면이 모드다. c는 두 분기식 그대로 쓴다 (시제품과 같다).

### 온도·부하 의존 효율 (`:temperature_load`, Simscape `temperatureLoad`, `notes.md` 2절)

- 위 식에서 τ_i = 0, η_o = η_i = η(T, t_B)로 둔다: R = t_B − c λ = 0.
- η(T, L)은 2차원 표의 쌍선형 보간이다. 행은 온도표 `temperature_table_K` (n_T개), 열은 부하표 `load_table_N_m` (n_L개), 효율 행렬 `efficiency_matrix` (n_T × n_L).
- 부하 L = t_B (B의 맞물림 토크, **부호 그대로**). 음의 부하는 표의 첫 열 값이 된다 (|t_B|, −t_B, |t_F|로는 0.05 이상 틀림. TL1, TL2).
- 표 밖은 끝값이다 (온도와 부하 모두. TL3).
- 열: Q = (t_B − λ) ω_B + μ_B ω_B² + μ_F ω_F² [W] (051 `SimpleGear` `:temperature`와 같은 식). H의 유입 흐름은 −Q다.
- T는 H의 온도다. 열 질량은 051과 같이 부품 밖 (`ThermalGear`, `HarmonicDrive` 안)에 둔다.

### 가변 효율 (`SimpleGearVariableEfficiency`, `notes.md` 3절)

- 051 통합 손실 식 그대로, 손실 포트 B: R = t_B c(x) − λ = 0, x = 4 t_B ω_B / p_th, c(x) = η (1 + tanh x)/2 + (1/η)(1 − tanh x)/2.
- η = clamp(E, η_min, 1). E는 부품의 물리 신호 입력 1이다 (Simscape LConn(1)).
- 모드 (아래)가 자름을 맡는다: 모드 0이면 η = η_min, 모드 1이면 η = E, 모드 2이면 η = 1.
- 열 포트 (`thermal_port=true`): 효율은 온도와 무관하다. 열 Q는 위 `:temperature_load`와 같은 식이다.
- 시험 잔차: VE1 9.1e-10 (위쪽 자름), VE2 2.2e-10 (아래쪽 자름, 점성, 열 포트).
- 모드 1에서는 자르지 않은 E를 그대로 쓴다 (모드 안에서 늘려 쓰기). 모드 1에서도 clamp를 쓰면 사건 위치를 찾는 걸음 안에 꺾임이 들어가서 VE1 DOPRI5 rtol 1e-10 오차가 2.0e-11에서 9.8e-10으로 나빠진다 (시제품 시험).
- **시작 풀이의 한계 (051 식과 같다)**: 효율이 낮고 동력이 큰 점에서 0부터 시작하는 회로망 Newton이 수렴하지 못한다. t_B c(x)가 t_B에 대해 단조가 아니기 때문이다. 예: 가변 효율 E 0.15 (또는 051 `SimpleGear` η 0.15), ω_B 2, u 1 → "network Newton iteration did not converge at t = 0.0". 시험 모델은 속도 0에서 시작하므로 이 문제가 없다. 이 작업에서 고치지 않는다 (단위 테스트 1은 시작 풀이가 되는 점만 쓴다).

### 모드와 감시 함수 (시제품 `nuri_proto.jl`과 같다)

`SimpleGear`의 `:load_dependent`, `:temperature_load`:

- 감시 함수 순서: g₁ = ω_F, g₂ = t_F (= −s g λ), 그다음 `:temperature_load`이면 T − T_k (k = 1..n_T), t_B − L_k (k = 1..n_L). 방향은 모두 0 (양쪽).
- `component_guards`: `:load_dependent` 2, `:temperature_load` 2 + n_T + n_L.
- 모드 번호: m = b_ω + 2 b_t + 4 (i_T + (n_T + 1) i_L). b_ω = 1이면 σ_ω = +1, 0이면 −1. b_t도 같다 (σ_t). i_T = T 이하인 온도표 점의 수 (0..n_T), i_L = t_B 이하인 부하표 점의 수 (0..n_L). `:load_dependent`이면 i_T = i_L = 0.
- `initial_mode` = 3 (σ_ω = σ_t = +1, i_T = i_L = 0). 시작에서 `settled_mode`가 고친다.
- `next_mode`: g₁이면 σ_ω를 뒤집는다. g₂이면 σ_t를 뒤집는다. T − T_k이면 i_T가 k − 1이면 k로, k이면 k − 1로 (051 표 구간과 같다). t_B − L_k이면 i_L을 같은 규칙으로.
- `settled_mode`: σ_ω = sign(ω_F) (0이면 그대로), σ_t = sign(t_F) (0이면 그대로). i_T, i_L은 051의 구간 규칙: 값 v가 [P_i − tol, P_{i+1} + tol] 안이면 그대로, 아니면 `searchsortedlast(P, v)`. tol = 1e-9 max(1, |v|).
- 구간 안의 효율: 모드의 칸 (i_T, i_L)의 쌍선형 식을 칸 밖으로 늘려 쓴다. i_T = 0이면 첫 행, i_T = n_T이면 마지막 행을 상수로 쓴다 (부하도 같다). 즉 각 축마다 051 `gear_table_efficiency`와 같은 규칙이다. 시제품 `table_eta`.
- 시작에서 감시 함수 값이 정확히 0이면 (SL2: ω_F = t_F = 0에서 시작) 기존 `start_mode!`의 탐침이 모드를 정한다. 새 코드는 필요 없다 (SL2 사건 수가 기준해와 같다).
- `:none`, `:constant`, `:temperature`의 모드와 감시 함수는 바꾸지 않는다.

`SimpleGearVariableEfficiency`:

- 감시 함수: g₁ = E − η_min, g₂ = E − 1. 방향 0.
- 모드 0 (E < η_min), 1 (사이), 2 (E > 1). `initial_mode` = 1.
- `next_mode`: g₁이면 0 ↔ 1, g₂이면 1 ↔ 2 (다른 모드는 그대로).
- `settled_mode`: E < η_min이면 0, E > 1이면 2, η_min < E < 1이면 1, 경계와 같으면 그대로.
- 0 < η_min < 1이므로 두 감시 함수가 같은 값에서 0이 되지 않는다 (아래 "검사").

### Jacobian (시제품 `evaluate!`)

`:load_dependent`, `:temperature_load` (R = t_B − c λ − s τ_i th):

- dth/dω_F = (1 − th²) 4/ω_th. F 출력: ∂c/∂a = (1 − η_o) c², ∂c/∂η = −a c². F 입력: ∂c/∂a = −(1/η_i − 1) c², ∂c/∂η = a c²/η_i².
- ∂R/∂t_B = 1 − λ (∂c/∂η) (∂η/∂L), ∂R/∂λ = −c, ∂R/∂ω_F = −λ (∂c/∂a) σ_ω dth/dω_F − s τ_i dth/dω_F, ∂R/∂T = −λ (∂c/∂η)(∂η/∂T). `:load_dependent`이면 η 미분은 0이다.
- ∂η/∂T, ∂η/∂L은 칸의 쌍선형 식의 기울기다 (끝 구간은 그 축으로 0).

가변 효율 (R = t_B c − λ): ∂R/∂t_B = c + t_B c_x 4 ω_B/p_th, ∂R/∂λ = −1, ∂R/∂ω_B = t_B c_x 4 t_B/p_th. c_x = (η − 1/η)(1 − tanh² x)/2. 입력 E는 미지수가 아니다.

열 흐름 −Q의 미분은 051 `stamp_gear_heat!`와 같다.

### 시험 모델 (`models.jl`, `simscape_gears_load.m`, 2026-12-12, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

바깥 포트마다 관성 J [kg m²] (처음 속도 0), 기준으로 가는 감쇠 b, 토크 τ = bias + amp sin(w t)를 둔다 (051과 같다). 4 s, 기록 201개. 열 모델은 H → 열저항 2 K/W → 온도 원천 295 K이고, H의 온도를 함께 출력한다. 온도표는 모두 [280, 300, 320, 340] K이고, 효율 행렬은 모두 M = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6] (행 온도, 열 부하)다.

| 모델 | 블록과 매개변수 | 바깥 포트 (J, b, bias, amp, w) |
|---|---|---|
| SL1 | `SimpleGear` g 3, opposite, `:load_dependent` τ_i 0.05, T_n 5, η 0.85, ω_th 0.05, μ [0.01, 0.02] | B (0.01, 0, 0, 2, 3), F (0.05, 0.2, −0.5, 0.3, 2) |
| SL2 | `SimpleGear` g 2, same, `:load_dependent` τ_i 0.1, T_n 3, η 0.8, ω_th 0.1, μ 0 | B (0.02, 0, 0, 1.5, 2.5), F (0.1, 0.1, 0, 2, 1.7) |
| ST1 | `SimpleGear` g 2, opposite, `:temperature_load` 부하표 [0.5, 2, 5], M, ω_th 0.1, μ [0.01, 0.02], `ThermalGear` m 2 J/K, T₀ 299 K | B (0.01, 0, 0, 4, 3), F (0.05, 0.2, −1, 0.5, 2) |
| HL1 | `HarmonicDrive` 100/102, 링 고정, `:load_dependent` τ_i 0.002, T_n 5, η 0.85, ω_th 0.05, μ [0.001, 0.01] | B (0.0011, 0, 0, 0.2, 5), F (0.5005, 2, −5, 0, 0) |
| HT1 | `HarmonicDrive` 100/102, 링 고정, `:temperature_load` 부하표 [0.02, 0.1, 0.2], M, ω_th 0.05, μ [0.001, 0.01], m 1, T₀ 299 | B (0.001, 0, 0, 0.3, 5), F (0.5, 2, −5, 0, 0) |
| VE1 | `SimpleGearVariableEfficiency` g 2, opposite, η_min 0.15, p_th 0.5, μ [0.01, 0.02], E = 0.6 + 0.5 sin 2t | B (0.01, 0, 0, 2, 3), F (0.05, 0.2, −0.5, 0.3, 2) |
| VE2 | `SimpleGearVariableEfficiency` g 3, same, η_min 0.3, p_th 0.5, μ [0.01, 0.02], 열 포트, `ThermalGear` m 2, T₀ 299, E = 0.55 + 0.35 sin 1.5t | B (0.01, 0, 0, 3, 3), F (0.05, 0.2, −0.5, 0.5, 2) |

- SL2는 두 원천이 순수 사인이라 ω_F와 t_F가 모두 0에서 시작한다 (시작 탐침 시험).
- VE1의 E는 위 (E > 1)와 아래 (E < 0.15)로 모두 잘린다. VE2의 E는 아래로만 잘린다.
- HL1, HT1은 `HarmonicDrive`의 관성 옵션을 쓰지 않는다 (`inertia=false`).
- 출력: 바깥 포트의 속도 (B, F), 열 모델은 끝에 T_H [K]. 시제품 `nuri_columns`.
- 기준해 (`reference.jl`): 상태 ω_F (와 T). 우변마다 손실 식을 Newton으로 풀어 가속도를 구한다. 모드를 고정하고 기록 간격을 적분한 뒤 감시 함수 부호가 바뀌면 이분법으로 교차를 찾고 다시 시작한다. NuriODE DOPRI5 rtol 1e-13 (atol 1e-15). 기준해 자체 오차 (rtol 1e-12 해와 비교): 최대 1.8e-12 (VE2).
- Simscape 대 기준해: SL1 5.6e-10, SL2 5.0e-10, ST1 1.2e-9, HL1 6.2e-10, HT1 4.8e-10, VE1 5.5e-10, VE2 3.1e-10.
- 파일 (검수 에이전트가 넣었다): `benchmarks/data/gears_load_reference_<이름>.csv`, `benchmarks/data/simscape_gears_load_<이름>.csv`. 열: `t_s`, `w_b`, `w_f`, (`temperature_k`).

## 구현할 것

1. `SimpleGear` (`gears.jl`)에 효율 모델 두 개를 더한다.
   - 새 `friction_model` 값: `:load_dependent`, `:temperature_load`.
   - 새 키워드 (기본값은 아래 "Simscape 기본값"): `no_load_torque_N_m`, `nominal_output_torque_N_m`, `nominal_efficiency`, `speed_threshold_rad_s`, `load_table_N_m`, `efficiency_matrix`. `temperature_table_K`는 `:temperature`와 함께 쓴다.
   - 내부 미지수 2개 (t_B, λ). 내부 식 1은 기존 손실 모델과 같다. 내부 식 2는 위 R이다.
   - `:temperature_load`이면 셋째 포트 H (열). 열 식은 기존 `:temperature`와 같다.
   - `is_linear`는 `:none`에서만 true다 (지금과 같다).
   - **`:none`, `:constant`, `:temperature`의 결과는 비트 단위로 바뀌지 않아야 한다** (기존 벤치마크 줄 `GEARS`, `MECHANICAL`, `DOG_CLUTCH`, `PLANETARY` 등).
   - 효율 행렬은 `Matrix{Float64}` 필드로 저장하고 필드별 `==`에 더한다 (051 "`==` 비교"와 같은 이유).
   - 내부 구조 (예: `GearLoss`를 늘릴지, 새 필드를 둘지)는 구현이 정한다. 단 `GearLoss`를 쓰는 다른 부품 (`RackAndPinion`, 051 부품 5개, `PlanetaryMesh`)의 동작과 오류 문장은 바꾸지 않는다.
2. `HarmonicDrive` (`gear_assemblies.jl`):
   - 링 고정 (`ring_rotation=false`)에서 `friction_model = :load_dependent`, `:temperature_load`를 받는다. 하위 `SimpleGear`에 같은 모델과 새 키워드를 넘긴다.
   - `:temperature_load`이면 `:temperature`와 같이 H 포트와 `thermal_mass`를 둔다 (하위 이름과 순서는 051과 같다).
   - 링 회전 (`ring_rotation=true`)에서 두 모델은 `ArgumentError("load-dependent efficiency requires a fixed circular spline")`다 (Simscape 링 회전은 이 모델을 제공하지 않는다).
   - 링 고정에서 두 모델일 때도 쓰지 않는 링 회전 키워드는 검사한다 (051 규칙). 이때 `PlanetaryMesh` 검사는 `friction_model=:none`으로 한다 (`PlanetaryMesh`는 새 모델을 모른다).
   - 새 키워드 (기본값 아래): `no_load_torque_N_m`, `nominal_output_torque_N_m`, `nominal_efficiency`, `speed_threshold_rad_s`, `load_table_N_m`, `efficiency_matrix`.
3. 새 부품 `SimpleGearVariableEfficiency` (새 파일 `packages/NuriNetwork/src/variable_efficiency_gear.jl`, 내보낸다).
   - `SimpleGearVariableEfficiency(; ratio=2, output_direction=:opposite, minimum_efficiency=0.01, power_threshold_W=0.001, base_viscous_N_m_s_rad=0, follower_viscous_N_m_s_rad=0, thermal_port=false)`.
   - 포트 (B, F), `thermal_port=true`이면 (B, F, H). 입력 1개 (E, 무차원). 내부 미지수 2개. `is_linear` false.
   - 감시 함수와 모드는 위 "모드와 감시 함수".
4. `ThermalGear`가 `:temperature_load`인 `SimpleGear`와 `thermal_port=true`인 `SimpleGearVariableEfficiency`도 받는다. 다른 부품의 오류 (`ThermalGear(WormGear())` 등)는 그대로다.
5. CLI (`network_case.jl`): 아래 "CLI" 절.
6. 예제 `examples/system/variable_efficiency_gear.toml`: 모델 **VE1** (블록 `sine_wave` 셋 (E, B 토크, F 토크) → `physical_network`, 입력 순서는 fixture와 같다), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 200. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
7. 공용 파일 `benchmarks/gear_load_fixtures.jl`: 시험 모델 7개 (패키지 부품을 쓴다), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차 (`cmp.jl`의 `rel`). 회로망의 부품 추가 순서는 시제품 `nuri_system`과 같다: 운동 센서 (B, F) → 기어 (`ThermalGear`, `HarmonicDrive`면 그 안의 `thermal_mass`가 기어 바로 뒤) → 바깥 관성, 감쇠, 토크 원천 (포트 순서) → 열저항, 온도 원천, 온도 센서. 회로망 입력 순서: (E) → 토크 원천 (포트 순서). 051 `gear_fixtures.jl`의 공용 함수를 다시 써도 된다 (051 결과는 비트 단위로 같아야 한다).
8. 벤치마크 `benchmarks/bench_gears_load.jl` (`run.jl`이 자동으로 찾는다): 아래 "벤치마크".
9. 속도 측정 `benchmarks/compare/gears_load_work_precision.jl` (시제품 `nuri_wp.jl`과 같은 정의): 문제 7개, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46.
10. `alternating_timing.jl`의 `MEASUREMENTS`의 `"gears_load"` 항목 (검수 에이전트가 시험 측정용으로 넣었다)의 `nuri_script`를 `benchmarks/compare/gears_load_work_precision.jl`로 바꾸고 그 위 주석을 고친다. 사용법 주석의 이름 목록에 `gears_load`를 더한다.

## Simscape 기본값과 키워드 (R2026a `sdl_lib`, 검수 에이전트 확인)

| 블록 | CLI 키 → Nuri 키워드 (기본값) |
|---|---|
| `SimpleGear` (새 키) | `T_noload` → `no_load_torque_N_m` (0.1), `T_nom` → `nominal_output_torque_N_m` (5), `efficiency_nom` → `nominal_efficiency` (0.8), `w_thr` → `speed_threshold_rad_s` (0.01), `load_TLU` → `load_table_N_m` ([1, 5, 10]), `efficiency_TLU2` → `efficiency_matrix` ([0.85 0.8 0.75; 0.95 0.9 0.85; 0.85 0.8 0.7]) |
| `HarmonicDrive` (새 키, 링 고정) | 같은 키. 단 `efficiency_nom` 기본값 0.95 |
| `SimpleGearVariableEfficiency` (CLI 타입 `simple_gear_variable_efficiency`) | `ratio` (2), `rotation_direction` → `output_direction` (`:opposite`), `min_efficiency` → `minimum_efficiency` (0.01), `pwr_thr` → `power_threshold_W` (0.001), `mu_visc` → `base_viscous_N_m_s_rad`, `follower_viscous_N_m_s_rad` ([0, 0]), `thermal_port` → `thermal_port` (`omit` → false, `model` → true), `thermal_mass` (50), `temperature` (300) |

- `sdl.enum.gear_efficiencies_load`: `off` (1), `constant` (2), `loadDependent` (3), `temperature` (4), `temperatureLoad` (5) → `:none`, `:constant`, `:load_dependent`, `:temperature`, `:temperature_load`. CLI 표 `GEAR_EFFICIENCY_MODELS`의 순서도 이 순서다.
- `simscape.enum.thermaleffects`: `omit`, `model`. 다른 값은 오류 "unknown thermal port option <값>; available: omit, model" (기존 `case_entry` 형식).
- Simscape Harmonic Drive의 기본값 (τ_i 0.1, T_n 5, η 0.95, g 50)은 아래 결합 검사 (η < 1 − g τ_i/T_n = 0)를 통과하지 못한다. 그래서 결합 검사는 `:load_dependent`에서만 한다 (아래 "검사").

## 검사 (`ArgumentError`, 모든 수는 유한, Simscape 시험 2026-12-12, `notes.md` 1~3절)

`SimpleGear`, `HarmonicDrive` (새 키워드의 값 검사는 **모든 friction_model에서** 늘 한다. 051 규칙):

- τ_i ≥ 0, T_n > 0, τ_i < T_n, 0 < η < 1 (η_nom), ω_th > 0.
- 부하표: 길이 2 이상, 엄격히 증가 (0과 음수 허용).
- 효율 행렬: 원소 0 < η ≤ 1, 행과 열이 각각 2개 이상.
- 결합 검사 (`:load_dependent`에서만): η < 1 − g τ_i / T_n. 오류 문장 "nominal_efficiency must be less than 1 - ratio * no_load_torque_N_m / nominal_output_torque_N_m". (Simscape 오류 문장과 같은 뜻. 이 조건이 η_i < 1과 손실 계수 k' > 0을 보장한다.)

**표 길이를 맞추는 검사는 그 표를 쓰는 모델에서만 한다** (Codex 질문 1, 2, 2026-12-12):

- 효율 행렬의 크기 = (온도표 길이) × (부하표 길이) 검사는 `:temperature_load`에서만 한다. 다른 모델에서 효율 행렬의 크기는 온도표와 부하표에 대지 않는다. 이유: 기존 호출 (051 HD2, DF2의 `carrier_gear`)은 온도점 4개와 기본 3×3 행렬로 `SimpleGear`를 만든다.
- 1차원 효율표 (`SimpleGear`의 `efficiency_table`, `HarmonicDrive`의 `efficiency_table`, `wave_flex_efficiency_table`, `ring_flex_efficiency_table`)의 길이를 온도표와 맞추는 검사는 `:load_dependent`, `:temperature_load`에서는 하지 않는다. 원소 검사 (0 < η ≤ 1)는 한다. 이유: ST1, HT1은 온도점 4개를 쓰고, 쓰지 않는 1차원 표는 기본값 (길이 3)이다.
- `:none`, `:constant`, `:temperature`의 기존 검사 (1차원 표 길이 맞춤 포함)와 오류 문장은 바꾸지 않는다.
- 링 고정 `HarmonicDrive`가 두 새 모델일 때 쓰지 않는 링 회전 키워드 검사 (`PlanetaryMesh`의 효율, 문턱, 점성, 표 원소)는 하되, 링 회전 표와 온도표의 길이 맞춤은 하지 않는다. 구현 방법 (예: 검사 전용 호출에 표 길이에 맞는 온도표를 넘김)은 구현이 정한다. 단 `PlanetaryMesh`의 동작과 오류 문장은 바꾸지 않는다.

`SimpleGearVariableEfficiency`:

- ratio > 0, 방향 기호 둘 중 하나, 0 < η_min < 1, p_th > 0, 점성 ≥ 0, `thermal_port`는 Bool.
- Simscape는 η_min ≥ 1 (1, 1.1)도 받는다. Nuri는 η_min < 1만 받는다 (아래 "결정 이유").

`ThermalGear`, 합성 블록의 열 질량 검사는 051과 같다.

## CLI (`network_case.jl`)

- `simple_gear`, 링 고정 `harmonic_drive`의 `friction_model`이 `loadDependent`, `temperatureLoad`를 받는다. 051의 오류 "gear efficiency model loadDependent is not supported"는 없앤다.
- 모르는 값의 오류: "unknown gear efficiency model viscous; available: off, constant, loadDependent, temperature, temperatureLoad".
- `simple_gear`가 `temperatureLoad`이면 CLI가 부품을 `ThermalGear(gear; thermal_mass_J_K, initial_temperature_K)`로 감싼다 (`temperature`와 같다).
- `efficiency_TLU2`: TOML 배열의 배열 (행마다 한 온도). 행의 길이가 모두 같아야 한다. 아니면 "efficiency_TLU2 must be an array of rows with equal lengths". `Matrix{Float64}`로 바꾼다 (행 i, 열 j = `efficiency_TLU2[i][j]`).
- `simple_gear_variable_efficiency`: 위 키. `mu_visc`는 길이 2 배열 ([B, F]). `thermal_port = "model"`이면 `ThermalGear`로 감싼다. `omit`이면 `thermal_mass`, `temperature`를 받되 쓰지 않는다.
- 링 회전 `harmonic_drive`는 `friction_model` 키를 받되 쓰지 않는다 (지금과 같다. Simscape도 무시한다, `notes.md` 3절).

## 단위 테스트 (`packages/NuriNetwork/test/gear_load_efficiency.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 정적 흐름 (`static.jl`, 기대값은 BigFloat 직접 풀이). 회로망: 051 테스트 4와 같다 (B에 속도 원천과 센서, F는 자유 마디이고 흐름 원천 u와 운동 센서). 열 모델은 H에 `TemperatureSource(; temperature_K=T)`. 가변 효율은 부품의 입력 E. 부품 추가 순서: 속도 원천, 센서, 흐름 원천, 운동 센서, (온도 원천), 기어. 입력 순서: ω_B, u, (E). t = 0.1 s의 센서 출력이 기대값과 1e-12 · max(1, |기대값|) 안이고, F 속도가 ω_B/(s g)와 1e-12 안이다. 시제품 회로망과 직접 풀이의 차이: 최대 1.1e-16 (가변 효율 E 0.6).

   | 부품 (매개변수) | 입력 (ω_B, u, T 또는 E) | 센서 기대값 | ω_F |
   |---|---|---|---|
   | `SimpleGear` g 3, opposite, `:load_dependent` τ_i 0.05, T_n 5, η 0.85, ω_th 0.05, μ (0.01, 0.02) | 2, 1 | 0.45725228758169933 | −0.6666666666666666 |
   | 같은 부품 | 2, −1 | −0.2194222222222222 | −0.6666666666666666 |
   | 같은 부품 | −0.06, 1 | 0.2493148894085512 | 0.02 |
   | 같은 부품 | −0.06, −1 | −0.42465657173476706 | 0.02 |
   | `HarmonicDrive` 100/102, `:load_dependent` τ_i 0.002, T_n 5, η 0.85, ω_th 0.05, μ (0.001, 0.01) | 3, 1 | 0.028142528034205767 | −0.06 |
   | `SimpleGear` g 2, opposite, `:temperature_load` 기본 표 (온도 [280, 300, 320], 부하 [1, 5, 10], 기본 행렬), ω_th 0.1, μ (0.01, 0.02) | 3, 6, T 310 | 3.498953997791714 | −1.5 |
   | 같은 부품 | 3, −6, T 350 | −2.50725 | −1.5 |
   | 같은 부품 | −3, 20, T 290 | 8.140659635404829 | 1.5 |
   | `SimpleGearVariableEfficiency` g 2, opposite, η_min 0.15, p_th 0.5, μ (0.01, 0.02) | 2, 1, E 0.6 | 0.8699999999976747 | −1 |
   | 같은 부품 | −0.1, 1, E 0.6 | 0.3852828597722639 | 0.05 |
   | 같은 부품 | −0.1, 1, E 0.05 (아래 자름) | 0.13206238149524832 | 0.05 |
   | 같은 부품 | −0.1, −1, E 0.05 | −0.1694055065576496 | 0.05 |
   | 같은 부품 | 2, 1, E 1.2 (위 자름, 무손실) | 0.53 | −1 |

   `HarmonicDrive`는 바깥 포트 (B, F)에 같은 회로망을 단다. `:temperature_load` 부품은 `SimpleGear`를 직접 쓴다 (H에 온도 원천).

2. 합성 부품 펼침: `ThermalGear(SimpleGear(; friction_model=:temperature_load))`를 "sg"로 더하면 "sg/gear", "sg/thermal_mass". `ThermalGear(SimpleGearVariableEfficiency(; thermal_port=true))`도 같다. `HarmonicDrive(; friction_model=:temperature_load)`를 "hd"로 더하면 "hd/simple_gear", "hd/thermal_mass"이고 바깥 포트 3개. `:load_dependent`이면 포트 2개, `thermal_mass` 없음.
3. 검사 오류 (`ArgumentError`): 위 "검사"의 항목마다 하나씩. 최소한: `SimpleGear` no_load_torque_N_m −0.1, nominal_output_torque_N_m 0, no_load_torque_N_m 5 (T_n 5), nominal_efficiency 1, speed_threshold_rad_s 0, load_table_N_m [1, 1], load_table_N_m [1] (행렬 열 1개로 맞춰도), `:temperature_load`에서 efficiency_matrix 크기 2×3 (온도표 3개), 원소 0; `:load_dependent`, g 3, τ_i 0.5, T_n 5, η 0.75 (1 − 0.3 = 0.7 이상); `HarmonicDrive(; ring_rotation=true, friction_model=:load_dependent)`; `SimpleGearVariableEfficiency` minimum_efficiency 0, 1, power_threshold_W 0, ratio 0, thermal_port 1; `ThermalGear(SimpleGearVariableEfficiency())`. 오류가 아닌 것: `HarmonicDrive()` (기본값, `:none`), `SimpleGear(; friction_model=:constant, no_load_torque_N_m=0.5, nominal_efficiency=0.95)` (결합 검사는 `:load_dependent`에서만), `SimpleGear(; friction_model=:load_dependent, no_load_torque_N_m=0)`, `SimpleGear(; friction_model=:temperature_load, load_table_N_m=[-2, 0, 3])`, `SimpleGear(; friction_model=:temperature, temperature_table_K=[280, 300, 320, 340], efficiency_table=[0.95, 0.9, 0.85, 0.8])` (기본 3×3 행렬, 051 HD2·DF2와 같은 호출), `SimpleGear(; friction_model=:temperature_load, temperature_table_K=[280, 300, 320, 340], efficiency_matrix=4×3 행렬)` (기본 길이 3의 `efficiency_table`), `HarmonicDrive(; friction_model=:temperature_load, temperature_table_K=[280, 300, 320, 340], load_table_N_m=[0.02, 0.1, 0.2], efficiency_matrix=4×3 행렬)` (HT1, 링 회전 표는 기본값). 오류인 것: `SimpleGear(; friction_model=:temperature, temperature_table_K=[280, 300, 320, 340])` (기본 길이 3의 `efficiency_table`, 051과 같은 오류).
4. Jacobian: 051 테스트 6과 같은 방식 (중앙 차분 간격 1e-6, 차이 ≤ 1e-6 · max(1, |원소|)). 점성은 0이 아닌 값.
   - `SimpleGear` `:load_dependent` (g 3, opposite, τ_i 0.05, T_n 5, η 0.85, ω_th 0.05): 네 사분면 모드 각각, |4 ω_F/ω_th| ≈ 0.5인 점과 ≈ 3인 점.
   - `SimpleGear` `:temperature_load` (기본 표): 모드 (i_T, i_L) = (1, 1), (2, 2), (0, 0), (3, 3)과 사분면 둘. 칸 안쪽 점.
   - `SimpleGearVariableEfficiency` (열 포트 있음과 없음): 모드 0, 1, 2, x > 0, x < 0.
5. 모드: `settled_mode`와 `next_mode`가 위 규칙과 같다. 최소한: `:temperature_load` 기본 표에서 (ω_F, t_F, T, t_B) = (0.5, −1, 310, 7)이면 σ_ω +1, σ_t −1, i_T 2, i_L 2. 가변 효율 E = 0.05, 0.5, 1.5 → 0, 1, 2.
6. 손 조립과 같음: HL1, HT1 (`HarmonicDrive`), ST1, VE2 (`ThermalGear`)를 하위 부품을 같은 순서로 직접 더한 회로망으로 DOPRI5 rtol 1e-8 (atol 1e-11)과 NDF rtol 1e-8로 풀면 시각, 출력, 사건 목록이 `==`로 같다.
7. 시험 모델 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 = B3 값.
8. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): 7개 모델의 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음.
9. 할당: `SimpleGear` (`:load_dependent`, `:temperature_load`)와 `SimpleGearVariableEfficiency` (열 포트 둘)의 `evaluate!`, `guards!`가 한 번 부른 뒤 `@allocated == 0`이다 (051 테스트 12와 같은 방식).
10. CLI: 예제 (VE1)가 fixture VE1 (DOPRI5 rtol 1e-8, atol 1e-11)과 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (사례 글로, DOPRI5 rtol 1e-8): SL1 (`friction_model = "loadDependent"`, `T_noload`, `T_nom`, `efficiency_nom`, `w_thr`), ST1 (`temperatureLoad`, `load_TLU`, `efficiency_TLU2`, `thermal_mass`, `temperature`), HT1 (`harmonic_drive`, `T_init`), VE2 (`thermal_port = "model"`). 오류: `friction_model = "viscous"` (simple_gear, 위 문장), `efficiency_TLU2 = [[0.9, 0.8], [0.9]]`, `thermal_port = "yes"`.

## 기존 테스트 변경

`packages/NuriNetwork/test/gear_losses.jl` 257~258줄 (051 테스트 13의 오류 사례 `("SG1", "simple_gear", (; friction_model="loadDependent"), "...gear efficiency model loadDependent is not supported")`)은 이 작업에서 동작이 바뀐다. 이 사례를 `(; friction_model="viscous")`와 "block net component gear: unknown gear efficiency model viscous; available: off, constant, loadDependent, temperature, temperatureLoad"로 바꾼다. 다른 기존 테스트는 바꾸지 않는다.

## 벤치마크 (`benchmarks/bench_gears_load.jl`)

줄 `GEARS_LOAD <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 7개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 아래 표 |
| B3 사건 수 | rtol 1e-10, 세 방법: SL1 7, SL2 5, ST1 17, HL1 0, HT1 7, VE1 5, VE2 2 (기준해와 같은 수) |

상대 오차는 열마다 max |차이| / max(1, 열 최대 크기)의 최대다 (`cmp.jl`의 `rel`).

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SL1 | 2e-6, 8e-9, 8e-11 | 2e-5, 3e-7, 4e-9 | 1e-5, 3e-7, 4e-9 |
| SL2 | 2e-7, 5e-9, 2e-10 | 2e-5, 3e-7, 5e-9 | 7e-6, 2e-7, 5e-9 |
| ST1 | 5e-7, 2e-8, 8e-11 | 3e-5, 3e-7, 5e-9 | 2e-5, 3e-7, 5e-9 |
| HL1 | 4e-8, 2e-8, 6e-11 | 3e-5, 4e-7, 1e-8 | 2e-5, 4e-7, 1e-8 |
| HT1 | 8e-7, 6e-8, 3e-10 | 3e-5, 4e-7, 7e-9 | 2e-5, 3e-7, 6e-9 |
| VE1 | 6e-5, 7e-8, 6e-11 | 2e-5, 2e-7, 4e-9 | 8e-6, 3e-7, 4e-9 |
| VE2 | 1e-4, 5e-7, 3e-9 | 1e-5, 4e-7, 5e-9 | 1e-5, 3e-7, 9e-9 |

시제품 측정 (`measure.jl`, 자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SL1 | 3.96e-07, 2.34e-09, 2.34e-11 | 4.63e-06, 7.81e-08, 1.33e-09 | 3.12e-06, 7.39e-08, 1.25e-09 |
| SL2 | 3.62e-08, 1.48e-09, 5.80e-11 | 3.56e-06, 7.58e-08, 1.57e-09 | 2.02e-06, 5.63e-08, 1.47e-09 |
| ST1 | 1.53e-07, 3.57e-09, 2.42e-11 | 7.05e-06, 9.22e-08, 1.41e-09 | 5.27e-06, 9.49e-08, 1.44e-09 |
| HL1 | 1.24e-08, 5.01e-09, 1.85e-11 | 7.65e-06, 1.24e-07, 3.22e-09 | 5.73e-06, 1.25e-07, 3.23e-09 |
| HT1 | 2.57e-07, 1.82e-08, 8.84e-11 | 8.92e-06, 1.01e-07, 2.29e-09 | 4.09e-06, 8.48e-08, 1.87e-09 |
| VE1 | 1.69e-05, 2.09e-08, 1.96e-11 | 3.50e-06, 5.39e-08, 1.25e-09 | 2.56e-06, 6.71e-08, 1.28e-09 |
| VE2 | 3.25e-05, 1.52e-07, 9.72e-10 | 3.15e-06, 1.03e-07, 1.56e-09 | 3.33e-06, 6.97e-08, 2.71e-09 |

B2 한계 (rtol 1e-10 측정 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 모델 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| SL1 | 5e-9 | 5.43e-10, 1.59e-09, 1.39e-09 |
| SL2 | 6e-9 | 4.84e-10, 1.84e-09, 1.74e-09 |
| ST1 | 6e-9 | 1.21e-09, 1.69e-09, 1.43e-09 |
| HL1 | 1e-8 | 6.27e-10, 3.21e-09, 3.22e-09 |
| HT1 | 7e-9 | 5.39e-10, 2.16e-09, 1.74e-09 |
| VE1 | 4e-9 | 5.56e-10, 1.15e-09, 1.18e-09 |
| VE2 | 9e-9 | 9.44e-10, 1.55e-09, 2.74e-09 |

희소·조밀 (시제품, DOPRI5 rtol 1e-10): 7개 모델 모두 차이 0, 사건 수 같음.

## 속도 판정 (검수 에이전트, 시제품, 2026-12-12, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`), MATLAB은 `simscape_gears_load_timing.m`이다. 이 측정 뒤에 시제품의 열 질량 순서를 바꿨다 (ST1, HT1 결과는 같고 VE2 NDF만 반올림 수준으로 바뀜).

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| SL1 | 0.14 / 0.15 | 0.13 / 0.23 | 0.15 / 0.24 |
| SL2 | 0.11 / 0.15 | 0.11 / 0.25 | 0.10 / 0.25 |
| ST1 | 0.21 / 0.29 | 0.25 / 0.32 | 0.24 / 0.31 |
| HL1 | 0.08 / 0.12 | 0.08 / 0.19 | 0.09 / 0.19 |
| HT1 | 0.21 / 0.42 | 0.16 / 0.35 | 0.16 / 0.32 |
| VE1 | 0.14 / 0.25 | 0.12 / 0.20 | 0.12 / 0.20 |
| VE2 | 0.31 / 0.44 | 0.22 / 0.40 | 0.23 / 0.42 |

판정: 합격 (21개 쌍, 모든 점 ≤ 1, 최대 0.44). 최대가 0.7 이하라서 검수 때 3회차로 잰다 (`docs/timing-method.md`).

**알려진 실패 (명세 작성 때 이미 있는 결함, 이 작업에서 고치지 않는다)**: 시제품 BDF·NDF의 느슨한 허용치 몇 점이 "inconsistent dependent states"로 멈췄다 (SL1 BDF 3.2e-5, NDF 1e-4, 3.2e-5; ST1 BDF·NDF 1e-4; VE2 NDF 1e-4). 원인: 속도 0 근처에서 다시 시작한 걸음에서 상태가 차분 Jacobian 하한 (atol/rtol)보다 작아 차분에 반올림 잡음이 들어가고, 종속 상태가 운동학 제약에서 약 1e-9 rad/s 벗어난다. 사분면 모드 때문에 사건마다 모드를 다시 준비하면서 일관성 검사 (문턱 1e-9 · max(1, scale), 속도 0에서는 절대 1e-9)가 이를 잡는다. 같은 어긋남은 병합된 051 CD1에서도 생긴다 (BDF·NDF rtol 1e-4에서 1e-8, 모드가 없어 검사가 돌지 않음). 또 rtol 3.2e-15 (m = 46) 점은 모든 모델에서 "BDF step size too small"이다. 구현에서 같은 실패가 나면 검사 문턱을 바꾸지 말고 보고서에 적는다. 속도 CSV에는 NaN으로 남는다 (판정 함수가 뺀다).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~10, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다). 특히 `GEARS` (051)와 `SimpleGear`를 쓰는 줄이 비트 단위로 같다.
3. 루트 `Pkg.test()` 통과 (위 "기존 테스트 변경" 한 곳 포함).
4. `gears_load_work_precision.jl`이 CSV를 쓴다 (데이터 7 × 67 = 469줄 + 머리줄 1 = 470줄). 속도 판정은 검수 에이전트가 한다.

## 범위 밖

- Simple Gear 백래시 (충돌 모드, 반발 계수)와 Limited-Slip Differential (클러치 잠김): 051b.
- 고장 (fault, Simulink Fault Analyzer로 붙이는 "Faulted efficiency" 등): 이 컴퓨터에 Fault Analyzer가 없어서 시험하지 못했다. 뒤로 미룬다.
- 링 회전 Harmonic Drive의 부하 의존 효율 (Simscape에 없다).

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 손실 식을 t_B (B의 맞물림 토크)와 λ로 쓴다 | 051 `SimpleGear` 손실 모델과 미지수, 내부 식 1, 열 식이 같다. 손실 식 하나만 바뀐다 | 시제품 `stamp_ports!`가 051 식과 같다 |
| 사분면 (sign ω_F, sign t_F)을 모드로 둔다 | c는 t_F = 0, a = |th|는 ω_F = 0에서 기울기가 불연속이다. 꺾임이 한 걸음 안에 있으면 DOPRI5 오차 추정이 틀린다 (메모리 "mode-wise smooth laws", 025, 050) | 시제품 사건 수가 기준해와 같고 DOPRI5 rtol 1e-10 오차 ≤ 1e-9 |
| 표 칸 (i_T, i_L)을 모드로 둔다 | 051 온도표와 같은 이유. 부하축도 꺾인다 | ST1 사건 17개 (기준해와 같다) |
| 부하 = 부호 있는 t_B | Simscape 시험에서 다른 정의 (\|t_B\|, −t_B, \|t_F\|)는 0.05 이상 틀린다 | `notes.md` 2절 TL1, TL2 |
| 결합 검사 η < 1 − g τ_i/T_n을 `:load_dependent`에서만 | Simscape Harmonic Drive 기본값이 이 검사를 통과하지 못한다. 늘 검사하면 `HarmonicDrive()`가 오류다 | g 50, τ_i 0.1, T_n 5 → 1 − 1 = 0 |
| 가변 효율 η_min < 1 | η_min = 1이면 두 감시 함수가 같은 E에서 0이 되어 모드 1이 빈 구간이 된다. η_min > 1은 뜻이 모호하다 (효율이 1을 넘음). 무손실이면 `SimpleGear`를 쓴다 | Simscape는 1, 1.1을 받는다 (run_probes4.m) |
| 가변 효율 자름을 모드로 둔다 | clamp는 E = η_min, E = 1에서 꺾인다 | VE1 사건 5개 (기준해와 같다) |
| 열 질량을 기어 바로 뒤에 더한다 (fixture 순서) | 패키지 `ThermalGear`, `HarmonicDrive`가 그 순서로 펼친다. 시제품도 이 순서로 쟀다 | 051 DF1: 부품 순서가 종속 상태 선택을 바꾸어 오차가 바뀌었다 |
| Harmonic 링 회전에서 두 모델은 오류 | Simscape 링 회전 블록은 `friction_model_cs_rotate` (gear_friction)만 쓴다 | `notes.md` 0절 |
