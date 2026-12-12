# 051b — Simple Gear 백래시 (Simscape Simple Gear의 `enable_backlash`)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/051-gear-losses.md`(통합 손실 식, 열 처리, 표 구간 모드), `docs/tasks/051a-gear-load-efficiency.md`(부하 의존 효율, 사분면 모드, fixture와 벤치마크 형식), `packages/NuriNetwork/src/gears.jl`(`SimpleGear`), `packages/NuriNetwork/src/gear_loss.jl`, `packages/NuriNetwork/src/gear_load_loss.jl`, `packages/NuriNetwork/src/gear_assemblies.jl`(`ThermalGear`), `packages/NuriNetwork/src/hard_stops.jl`(Hard Stop 모드와 감시 함수), `packages/NuriNetwork/src/impulse_reset.jl`(충격량 되맞춤), `packages/NuriNetwork/src/component_interface.jl`(되맞춤 인터페이스), `packages/NuriNetwork/src/thermal_elements.jl`(`ThermalMass`), `packages/NuriNetwork/src/network_case.jl`(CLI 키 표), `benchmarks/gear_load_fixtures.jl`, `benchmarks/bench_gears_load.jl`, `benchmarks/compare/gears_load_work_precision.jl`를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/051b-gears/notes.md`: Simscape 시험 결과 (절 번호를 아래에서 인용한다).
- `prototypes/051b-gears/models.jl`: 시험 모델. `prototypes/051b-gears/reference.jl`: 독립 기준해.
- `prototypes/051b-gears/nuri_proto.jl`: 시제품 부품 `BacklashGearP` (해석적 Jacobian 포함)와 모델 조립 `nuri_system`.
- `prototypes/051b-gears/measure.jl`: 오차 측정. `prototypes/051b-gears/impact_unit.jl`: 단위 테스트 4의 기대값.
- `benchmarks/matlab/simscape_gears_backlash.m`: Simscape 시험 모델. `benchmarks/matlab/simscape_gears_backlash_timing.m`: Simscape 속도 측정.

이 명세에 쓰지 않은 017b~052의 규칙은 그대로 둔다.

## 목표

1. 새 부품 `SimpleGearBacklash`를 만든다. Simscape Simple Gear에서 `enable_backlash = true`인 블록이다. 손실 모델 다섯 개 (`:none`, `:constant`, `:temperature`, `:load_dependent`, `:temperature_load`)와 Hard Stop 모델 네 개 (`:smooth`, `:full_undamped`, `:full_damped`, `:impact`)를 모두 받는다.
2. `:impact` (Simscape `modechart`)의 충돌은 기존 충격량 되맞춤 (`impulse_reset.jl`)으로 처리한다. 충돌 열이 열 질량으로 가도록 되맞춤이 열 질량 온도도 바꾸게 한다.
3. 시험 모델 10개를 독립 기준해와 Simscape에 비교하고, 같은 정확도의 속도를 Simscape와 비교한다.

## 배경

기호: g = ratio, s = −1 (`:opposite`), +1 (`:same`). r = B 기어 반지름 [m] (`base_radius_m`). d = 직선 백래시 [m] (`backlash_m`). 경계 x_u = d/2, x_l = −d/2.

### 기하와 힘 (`notes.md` 2절, 6a절)

- 백래시는 B 쪽 반지름 r 위의 직선 Hard Stop이다. 상태 x [m] (백래시 위치)의 미분은 v = dx/dt = r (ω_B − s g ω_F) [m/s]다.
- Hard Stop 힘 f [N]는 x > x_u 쪽 벽에서 양수다. B 축의 맞물림 토크는 t_B = r f [N·m]다.
- 맞물림 F 쪽 미지수 λ는 손실 식이 정한다 (아래). F의 맞물림 토크는 −s g λ다.
- 포트 흐름 (마디에서 부품으로 들어가는 값):
  - B: t_B + idle + μ_B ω_B. idle = s τ_i tanh(4 ω_F/ω_th)는 `:load_dependent`의 무부하 토크이고, 다른 모델은 0이다 (`notes.md` 4절: 무부하 토크는 백래시를 거치지 않고 B 축에 바로 걸린다).
  - F: −s g λ + μ_F ω_F.
  - H (열 모델): −Q (아래 "열").
- 백래시가 없는 `SimpleGear`와 달리 속도 제약 ω_B = s g ω_F가 없다. B와 F는 Hard Stop 힘으로만 이어진다.

### 손실 식 (t_B = r f에서 λ를 구한다)

- `:none`: λ = t_B.
- `:constant`, `:temperature`: λ = c(x_p) t_B, x_p = 4 t_B ω_B / p_th, c(x) = η (1 + tanh x)/2 + (1/η)(1 − tanh x)/2. η는 `:constant`이면 `efficiency`, `:temperature`이면 온도표 보간 (051 표 구간 모드). **속도는 B 축 속도 ω_B다** (`notes.md` 3절: 맞물림 속도 s g ω_F로 쓰면 0.41 틀린다).
- `:load_dependent`: t_B = c λ (051a의 사분면 c, 아래 "모드"). τ_i, T_n, η, ω_th의 뜻과 η_i, η_o의 식은 051a와 같다. 무부하 토크는 λ에 들어가지 않고 B 흐름의 idle이다.
- `:temperature_load`: t_B = c λ, τ_i = 0, η_o = η_i = η(T, t_B) (051a의 2차원 표, 부하 = 부호 있는 t_B).
- 사분면 c는 051a처럼 λ에 대해 풀린 꼴로 쓴다: F 출력 (σ_ω σ_t < 0) λ = t_B (1 − a (1 − η_o)), F 입력 λ = t_B (1 + a (1/η_i − 1)), a = σ_ω tanh(4 ω_F/ω_th). 이 λ는 t_B의 명시식이다 (`:temperature_load`는 η가 t_B에 의존한다).

### Hard Stop 힘 (`notes.md` 1, 2절)

매개변수: k 강성 [N/m], c_d 감쇠 [N·s/m], δ 전이 폭 [m] (`:smooth`). 모드 번호와 뜻은 `hard_stops.jl`의 `TranslationalHardStop`과 같다 (경계 x_u, x_l, 위아래 같은 k, c_d).

- `:smooth`: 모드 ±1 (전이 구간) f = w (k (x − x_b) + c_d v), w = 3 p² − 2 p³, p = |x − x_b|/δ. 모드 ±3 f = k (x − x_b) + c_d v. 모드 ±2, ±4 (힘이 바깥을 향해 잘린 구간) f = 0. 0은 자유. x_b는 모드 쪽 경계다.
- `:full_undamped`: ±1 (다가감) f = k (x − x_b) + c_d v, ±2 (되튐) f = k (x − x_b).
- `:full_damped`: ±1 f = k (x − x_b) + c_d v.
- `:impact`: 자유 (f = 0), 붙음 ±1 (v = 0 제약, f는 대수 미지수), 시험 모드 (아래 "충돌 되맞춤").
- 연속 모델의 힘 식과 모드 전환은 `hard_stops.jl`의 `hard_stop_law`, `hard_stop_guards`, `next_mode`를 다시 써도 된다 (예: 부품 안에 `TranslationalHardStop`을 두고 그 함수를 부른다). 시제품은 전이 가중치의 p를 [0, 1]로 잘랐다. 모드 영역 안에서는 같은 값이므로 어느 쪽이든 된다.

### 열 (`notes.md` 6, 9, 15절)

H가 있는 모델 (`:temperature`, `:temperature_load`)에서:

    Q = (t_B − λ) s g ω_F + μ_B ω_B² + μ_F ω_F² + Q_stop + E/τ   [W]

- 맞물림 손실은 맞물림 속도 s g ω_F를 쓴다 (백래시가 없으면 `SimpleGear`의 (t_B − λ) ω_B와 같다).
- Q_stop은 Hard Stop 자리의 열이다 (Foundation `hardstop.ssc`의 `powerExternalThermal`):
  - `:smooth` 모드 ±1: w c_d v², ±3: c_d v², ±2: −w k (x − x_b) v (잘린 전이 구간), ±4: −k (x − x_b) v, 0: 0. 잘린 모드에서는 탄성 에너지가 열로 나간다 (이 항을 빼면 BL10 온도가 6.8e-6 K 틀리고, 넣으면 3.6e-8 K).
  - `:full_undamped` ±1: c_d v², ±2: 0. `:full_damped` ±1: c_d v².
  - `:impact`: 0 (충돌 열은 E로 간다).
- E [J]는 `:impact`에 열 모델이 있을 때만 있는 상태 (충돌 열 저장소)다: dE/dt = −E/τ, E(0) = 0. τ는 `thermal_time_constant_s`다.
- 열 질량은 051과 같이 부품 밖 (`ThermalGear` 안)에 둔다.

### 충돌 되맞춤 (`:impact`, `notes.md` 5, 6, 9, 12, 14절)

사건 (모두 `velocity_reset`의 요청, `impulse_reset!`가 처리한다):

| 사건 | 조건 | 새 모드 | 목표 상대 속도 v⁺ | 맞춤 위치 | 종류 |
|---|---|---|---|---|---|
| 튐 | 자유에서 위 벽 (x − x_u ↑) 또는 아래 벽 (x_l − x ↑), 벽 쪽 속도 \|v⁻\| > v_tol이고 e > 0 | 자유 | −e v⁻ | 그 벽 | 튐 (벽) |
| 붙음 진입 | 같은 교차, 아니면 | 붙음 (벽 쪽) | 0 | 그 벽 | 붙음 (벽) |
| 떨어짐 | 위 붙음에서 −f − f_tol ↑, 아래 붙음에서 f − f_tol ↑ | 자유 | ∓v_tol (위 붙음이면 −v_tol) | 없음 | 떨어짐 (벽) |

- 되맞춤의 상대 속도는 v = r (ω_B − s g ω_F)다 (`reset_channel_velocity`를 재정의한다). 맞춤 위치는 상태 x에 넣는다.
- 사건 종류 (6가지: 튐·붙음·떨어짐 × 위·아래)는 `velocity_reset`이 넷째 값 (되맞춤 경로 channel)으로 알린다. `reset_free_mode(component, mode, channel)`과 `reset_probe_mode(component, mode, channel)`가 그 종류를 본다.
- 자유 모드 (q = 0): f = 0, 손실 식은 위와 같다. 기어 모드 부분 (σ_ω, σ_t, i_T, i_L)은 지킨다.
- **시험 모드 (q = 1)**: f = 1 [N]이고, 손실 식을 충돌 직전 상태의 접선 λ = κ t_B로 바꾼다. idle (무부하 토크), 점성 항, E/τ 항은 자유 모드와 같다. 이렇게 하면 단위 충격량의 응답 S = ẋ_probe − ẋ_free가 정확히 선형이다.
  - κ = ∂λ/∂t_B를 선형화 점 f₀에서 계산한다:
    - 튐, 붙음 진입 (자유에서 옴): f₀ = 0. `:constant`, `:temperature`는 κ = c(0) = (η + 1/η)/2. `:load_dependent`, `:temperature_load`는 토크 부호를 벽 방향으로 정한다: σ_t = sign(−s · 벽) (위 벽 +1, 아래 벽 −1), σ_ω는 지금 모드 그대로. 그 사분면의 ∂λ/∂t_B를 t_B = 0에서 계산한다.
    - 떨어짐 (붙음에서 옴): f₀ = −f_tol (위 붙음), +f_tol (아래 붙음). 지금 모드 (사분면, 구간) 그대로 ∂λ/∂t_B를 t_B = r f₀에서 계산한다. `:constant`이면 κ = c(x₀) + x₀ c′(x₀), x₀ = 4 r f₀ ω_B/p_th (BL4 떨어짐 κ = 1.02588, Simscape 1.02588; `notes.md` 12절).
  - `:none`이면 κ = 1.
- 충돌 열 (열 모델):
  - 시험 모드의 열 Q도 위 식을 쓴다 (Q_stop = 0). 그러면 열 질량 온도의 응답은 단위 충격량당 r s g (1 − κ) ω_F⁻ / C이고, 되맞춤이 온도를 P r s g (1 − κ) ω_F⁻ / C만큼 바꾼다 (Simscape 확인, `notes.md` 9절: 3.0352e-3 J 대 예측 3.0354e-3 J, 3.02889039e-3 대 3.02889050e-3). κ > 1이면 이 값은 음수일 수 있다 (Simscape 동작 그대로).
  - E의 시험 모드 미분에 단위 충격량의 Hard Stop 자리 소산 (v⁻ + v⁺)/2를 더한다: 튐이면 (1 − e) v/2, 붙음 진입이면 v/2, 떨어짐이면 0. v는 충돌 직전의 상대 속도다 (시험 모드 미분을 계산하는 점의 v). 그러면 되맞춤이 E를 P (v⁻ + v⁺)/2만큼 바꾼다 (`notes.md` 6절).
- 열 질량의 온도와 E가 충격량으로 바뀔 수 있게 한다: `momentum_states(::ThermalMass) = (1,)`, 그리고 `SimpleGearBacklash`의 `momentum_states`는 E의 상태 번호 (E가 있을 때). `check_impulse_response`는 고치지 않는다.
- 되맞춤 뒤 모드: `resolves_after_reset`을 true로 두고, `mode_after_reset`이 되맞춘 점에서 기어 모드 부분을 `settled_mode` 규칙으로 정리한다 (충격량이 ω_B의 부호를 바꿀 수 있다).
- 붙음 진입의 새 모드에서 σ_t = sign(−s · 벽)으로 둔다.
- 비교: Simscape는 자유에서 오는 부하 의존 충격량의 분기를 λ = 0 ± 반올림의 부호로 고른다 (결함, `notes.md` 5, 14절). Nuri는 벽 방향으로 고른다. 그래서 BL8은 독립 기준해로만 판정한다.
- 비교: Simscape는 붙음 동안의 접촉력 적분을 다음 튐 충돌의 열에 넣는다 (결함, `notes.md` 10절, 0.25 K). Nuri는 넣지 않는다. 그래서 BL5는 독립 기준해로만 판정한다.

### 모드와 감시 함수 (시제품 `nuri_proto.jl`과 같다)

모드는 다음 부분의 조합이다. 정수 부호화는 구현이 정한다.

- Hard Stop 부분 h: 위 "Hard Stop 힘"의 모드 번호. `:impact`는 자유, 붙음 ±1, 시험 모드 6가지 (사건 종류).
- 기어 부분 (051a와 같은 뜻): σ_ω, σ_t (`:load_dependent`, `:temperature_load`), i_T (`:temperature`, `:temperature_load`), i_L (`:temperature_load`).

감시 함수 순서:

1. Hard Stop: `:smooth` 3개, 다른 모델 2개. 값은 `hard_stop_guards`와 같다 (`:impact`의 자유 모드는 x − x_u, x_l − x, 붙음 +1은 −f − f_tol, −1, 붙음 −1은 f − f_tol, −1). 방향 +1 (상승).
2. `:load_dependent`, `:temperature_load`이면 ω_B/(s g)와 토크 부호 감시. 방향 0.
   - 사분면 부호 σ_ω는 **B 축 속도 ω_B/(s g)**의 부호다 (`notes.md` 11절). tanh 안의 속도는 ω_F 그대로다. 백래시가 없으면 둘이 같다. ω_F 부호로 정하면 BL6에서 붙음 중 8e-6 rad/s 차이가 생긴다.
   - 토크 부호 감시: 힘이 0인 모드 (자유, `:smooth`의 ±2, ±4, `:impact`의 자유)에서는 상수 σ_t (부호를 바꾸지 않는다). 다른 모드에서는 t_F = −s g λ.
3. `:temperature`, `:temperature_load`이면 T − T_k (k = 1..n_T). 방향 0.
4. `:temperature_load`이면 t_B − L_k (k = 1..n_L). 방향 0.

`next_mode`:

- Hard Stop 감시 함수: 연속 모델은 `hard_stops.jl`의 `next_mode`와 같다. 힘이 0인 모드에서 힘이 있는 모드로 들어가면 σ_t = sign(−s · sign(h))로 둔다 (들어가는 순간 f = 0이라 settled_mode가 부호를 정하지 못한다). `:impact`는 모드를 바꾸지 않는다 (`velocity_reset`이 맡는다).
- 기어 감시 함수: 051a와 같다 (σ_ω, σ_t를 뒤집기, 구간 한 칸).

`settled_mode` (시험 모드는 그대로 돌려준다):

- σ_ω = sign(ω_B/(s g)) (0이면 그대로). σ_t = sign(t_F) (힘이 0인 모드이거나 t_F = 0이면 그대로). i_T, i_L은 051의 구간 규칙 (값 = T, t_B).
- 처음 모드: h는 처음 위치 x₀의 구간 (`hard_stops.jl`의 `initial_mode`와 같은 규칙, `:impact`는 자유), σ_ω = σ_t = +1, i_T = i_L = 0. 시작에서 `settled_mode`와 기존 `start_mode!`가 고친다.

### Jacobian

시제품 `evaluate!`의 해석적 Jacobian을 따른다. 국소 미지수는 (ω_B, ω_F, T, f)다 (f는 `:impact`만, T는 열 모델만).

- 연속 모델의 f는 상태 x와 v의 함수다: ∂f/∂ω_B = f_v r, ∂f/∂ω_F = −f_v r s g. f_v는 모드의 감쇠 계수 (w c_d, c_d, 0)다.
- 손실 식의 편미분 (λ_tB, λ_ωB, λ_ωF, λ_T)과 연쇄 규칙 (시제품 `mesh_partials`). `:constant`·`:temperature`: λ_tB = c + c′ x_p, λ_ωB = c′ 4 t_B²/p_th. 사분면: F 출력 λ_tB = k + t_B a ∂η_o/∂L, F 입력 λ_tB = k − t_B a (∂η_i/∂L)/η_i² (k는 위의 λ/t_B).
- 시험 모드에서는 κ를 상수로 본다 (∂κ/∂ω_B, ∂κ/∂ω_F, ∂κ/∂T를 넣지 않는다. 시제품과 같다). 되맞춤 계산에서 ω와 T는 상태가 정하므로 시험 모드 풀이는 f 열만 쓴다.
- 시제품 확인 (`jacobian_check.jl`): 손실 다섯 × Hard Stop 넷의 시험 모드가 아닌 모든 모드, 사분면 넷, 표 구간, 속도 두 크기에서 중앙 차분과 10,452개 원소, 최대 상대 차이 4.3e-9.
- **차분 Jacobian을 쓰지 않는다.** 시제품의 첫 판은 중앙 차분 (간격 1e-7)을 썼는데, 차분 잡음 (상대 1e-9)이 붙음 모드의 종속 상태 일관성 검사 (문턱 1e-9)를 넘어 "inconsistent dependent states"로 멈췄다 (BL4, BL5, BL8). 해석적 Jacobian으로 바꾸자 90개 조합이 모두 통과했다. 그때 일관성 검사 값의 최대는 문턱의 8.3e-5배다 (BL4, BL5, BL8 × 세 방법 × 세 허용치, 최대 BL5).

### 시험 모델 (`models.jl`, `simscape_gears_backlash.m`, 2026-12-13, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

바깥 포트마다 관성 J [kg·m²] (처음 속도 0), 기준으로 가는 감쇠 b, 토크 τ = bias + amp sin(w t)를 둔다 (051a와 같다). 4 s, 기록 201개. 열 모델은 `ThermalGear` (2 J/K, T₀ 299 K), H → 열저항 2 K/W → 온도 원천 295 K이고, H의 온도를 함께 출력한다. 처음 백래시 위치는 0이다. 온도표는 [280, 300, 320, 340] K, 1차원 효율표는 [0.95, 0.9, 0.85, 0.8], 효율 행렬은 M = [0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6] (행 온도, 열 부하)다. v_tol = 1e-3 m/s, f_tol = 1e-3 N (Simscape 기본값).

| 모델 | 기어 (g, 방향, μ_B, μ_F) | 손실 | Hard Stop (d [mm], r [m], 매개변수) | B (J, b, bias, amp, w) | F (J, b, bias, amp, w) |
|---|---|---|---|---|---|
| BL1 | 2, opposite, 0.01, 0.02 | `:constant` η 0.85, p_th 0.5 | `:smooth` 0.5, 0.05, k 1e5, c_d 100, δ 0.05 mm | 0.01, 0, 0, 1, 3 | 0.05, 0.2, −0.3, 0.3, 2 |
| BL2 | 3, same, 0, 0 | `:none` | `:full_damped` 1, 0.04, k 2e5, c_d 200 | 0.02, 0, 0, 1.5, 2.5 | 0.1, 0.1, 0, 2, 1.7 |
| BL3 | 2, opposite, 0.01, 0.02 | `:temperature` 표, p_th 0.5, 열 | `:full_undamped` 0.5, 0.05, k 1e5, c_d 100 | 0.01, 0, 0, 2, 3 | 0.05, 0.2, −0.5, 0.5, 2 |
| BL4 | 2, same, 0.01, 0.02 | `:constant` η 0.8, p_th 0.5 | `:impact` 0.5, 0.05, e 0.6 | 0.01, 0, 0, 1, 3 | 0.05, 0.2, −0.3, 0.3, 2 |
| BL5 | 3, opposite, 0.01, 0.02 | `:temperature` 표, p_th 0.5, 열 | `:impact` 1, 0.04, e 0.5, τ 0.2 | 0.01, 0, 0, 2, 3 | 0.05, 0.2, −0.5, 0.5, 2 |
| BL6 | 3, opposite, 0.01, 0.02 | `:load_dependent` τ_i 0.05, T_n 5, η 0.85, ω_th 0.05 | `:full_damped` 0.5, 0.05, k 1e5, c_d 100 | 0.01, 0, 0, 2, 3 | 0.05, 0.2, −0.5, 0.3, 2 |
| BL7 | 2, same, 0, 0 | `:load_dependent` τ_i 0.1, T_n 3, η 0.8, ω_th 0.1 | `:smooth` 1, 0.04, k 2e5, c_d 200, δ 0.1 mm | 0.02, 0, 0, 1.5, 2.5 | 0.1, 0.1, 0, 2, 1.7 |
| BL8 | 2, opposite, 0.01, 0.02 | `:load_dependent` τ_i 0.05, T_n 5, η 0.85, ω_th 0.05 | `:impact` 0.5, 0.05, e 0.55 | 0.01, 0, 0, 1, 3 | 0.05, 0.2, −0.3, 0.3, 2 |
| BL9 | 2, opposite, 0.01, 0.02 | `:temperature_load` 부하표 [0.5, 2, 5], M, ω_th 0.1, 열 | `:full_damped` 0.5, 0.05, k 1e5, c_d 100 | 0.01, 0, 0, 3, 3 | 0.05, 0.2, −1, 0.5, 2 |
| BL10 | 2, same, 0.01, 0.02 | `:temperature` 표, p_th 0.5, 열 | `:smooth` 0.8, 0.05, k 1e5, c_d 100, δ 0.1 mm | 0.01, 0, 0, 2, 3 | 0.05, 0.2, −0.4, 0.4, 2 |

- 쓰지 않는 Hard Stop 매개변수는 기본값이다 (BL4, BL5, BL8의 k, c_d, δ 등).
- 출력: 바깥 포트의 속도 (B, F), 열 모델은 끝에 T_H [K]. 시제품 `nuri_columns`.
- 기준해 (`reference.jl`): 상태 [ω_B, ω_F, x, T, E]. 모드를 고정해 1e-4 s 간격으로 적분하고, 감시 함수 부호가 바뀌면 이분법으로 교차를 찾는다. 충돌은 위 규칙의 충격량으로 되맞춘다. NuriODE DOPRI5 rtol 1e-12 (atol 1e-14). 기준해 자체 오차: rtol 1e-10 대 1e-12 최대 3.7e-11, 감시 간격 2.5e-5 대 1e-4 최대 6.5e-13 (10개 모델).
- Simscape 대 기준해 (상대 오차, `notes.md` 13절): BL1 2.0e-9, BL2 2.6e-9, BL3 8.3e-9 (T 1.6e-9 K), BL4 1.3e-8, BL6 2.1e-9, BL7 5.7e-9, BL9 2.0e-9 (T 2.4e-9 K), BL10 5.0e-9 (T 3.6e-8 K). BL5 2.6e-4 (T 0.25 K; 결함 재현판은 1.0e-9), BL8 9.7e-3 (Simscape 충격량 비 재생판은 3.4e-9).
- v_tol 여유 min | |v⁻|/v_tol − 1 |: BL4 0.071, BL5 0.068, BL8 0.130 (튐과 붙음 판정이 허용 오차에 흔들리지 않는다).
- 시험 모델은 모두 백래시 가운데 (x₀ = 0)에서 시작한다. 연속 모델의 경계 밖 시작 (x₀ > x_u, Simscape BL1 x₀ 0.3 mm는 풀린다)은 시제품에서 돌리지 않았다. 처음 모드는 `hard_stops.jl`의 `initial_mode` 규칙을 따른다.
- 시험 모델에 없는 조합: `:temperature_load` + `:impact`. 구성 요소는 BL8 (사분면 충돌), BL5 (충돌 열), BL9 (2차원 표)가 따로 덮는다. 단위 테스트 3 (Jacobian)이 이 조합도 검사한다.
- 파일 (검수 에이전트가 넣었다): `benchmarks/data/gears_backlash_reference_<이름>.csv`, `benchmarks/data/simscape_gears_backlash_<이름>.csv`. 열: `t_s`, `w_b`, `w_f`, (`temperature_k`). `benchmarks/data/gears_backlash_simscape_model_BL5.csv`, `..._BL8.csv`는 Simscape 속도 측정 전용이다 (아래 "속도 판정").

## 구현할 것

1. 새 부품 `SimpleGearBacklash` (새 파일 `packages/NuriNetwork/src/gear_backlash.jl`, 내보낸다).
   - 키워드: `SimpleGear`의 키워드 전부 (같은 이름과 기본값) + 아래 "Simscape 기본값과 키워드"의 백래시 키워드.
   - 손실 매개변수의 검사와 보관은 `SimpleGear`를 다시 쓴다 (예: 같은 키워드로 만든 `SimpleGear`를 필드로 둔다). 오류 문장도 `SimpleGear`와 같다.
   - 포트 (B, F), 열 모델 (`:temperature`, `:temperature_load`)이면 (B, F, H). 상태 x (모든 모델), E (`:impact` + 열 모델). 내부 미지수: `:impact`만 f 하나. `is_linear` false.
   - 위 "배경"의 식, 모드, 감시 함수, 되맞춤, Jacobian.
   - 필드별 `==`를 정의한다 (051의 `==` 규칙).
2. `momentum_states(::ThermalMass) = (1,)` (`thermal_elements.jl`). `momentum_states`의 docstring에 "관성의 속도, 열 질량의 온도처럼 충격량이 바로 바꾸는 상태"라고 적는다.
3. `ThermalGear`가 열 모델 `SimpleGearBacklash`를 받는다. 열이 없는 모델은 기존 오류 ("ThermalGear requires a temperature-dependent gear")다. 타입 제약을 넓히는 방법은 구현이 정한다. 다른 부품의 동작은 바꾸지 않는다.
4. CLI (`network_case.jl`): 아래 "CLI".
5. 예제 `examples/system/gear_backlash.toml`: 모델 **BL4** (블록 `sine_wave` 둘 (B 토크, F 토크) → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 200. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
6. 공용 파일 `benchmarks/gear_backlash_fixtures.jl` (모듈 `GearBacklashFixtures`, `gear_load_fixtures.jl`과 같은 꼴): 시험 모델 10개 (패키지 부품을 쓴다), 출력 행, 기준·Simscape CSV 읽기, 상대 오차, 아래 한계와 사건 수. 회로망 부품 순서: 운동 센서 (B, F) → 기어 (`ThermalGear`면 그 안의 열 질량이 기어 바로 뒤) → 바깥 관성, 감쇠, 토크 원천 (B, F 순서) → 열저항, 온도 원천, 온도 센서. 회로망 입력 순서: 토크 원천 (B, F).
7. 벤치마크 `benchmarks/bench_gears_backlash.jl` (`run.jl`이 자동으로 찾는다): 아래 "벤치마크".
8. 속도 측정 `benchmarks/compare/gears_backlash_work_precision.jl` (`gears_load_work_precision.jl`과 같은 꼴): 문제 10개, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. 정확도는 물리 기준해 (`gears_backlash_reference_<이름>.csv`)로 잰다.
9. `alternating_timing.jl`의 `MEASUREMENTS`의 `"gears_backlash"` 항목 (검수 에이전트가 시제품 측정용으로 넣었다)의 `nuri_script`를 `benchmarks/compare/gears_backlash_work_precision.jl`로 바꾸고 그 위 주석을 고친다. 사용법 주석의 이름 목록에 `gears_backlash`를 더한다.

## Simscape 기본값과 키워드 (R2026a `sdl_lib/Gears/Simple Gear`, 검수 에이전트 확인)

| Simscape (CLI 키) | Nuri 키워드 | 기본값 |
|---|---|---|
| `enable_backlash` | (CLI만: true면 `SimpleGearBacklash`) | false |
| `hardstop_model` (`smooth`, `fullundamped`, `fulldamped`, `modechart`) | `hard_stop_model` (`:smooth`, `:full_undamped`, `:full_damped`, `:impact`) | `:smooth` |
| `backlash_distance` | `backlash_m` | 1e-6 (Simscape 1e-3 mm) |
| `r_base` | `base_radius_m` | 0.1 |
| `transition` | `transition_m` | 1e-7 (Simscape 1e-4 mm) |
| `backlash_stiffness` | `stiffness_N_m` | 1e6 |
| `backlash_damping` | `damping_N_s_m` | 1e3 |
| `coeff_rest` | `restitution` | 0.7 |
| `v_tol` | `velocity_tolerance_m_s` | 1e-3 |
| `f_tol` | `force_tolerance_N` | 1e-3 |
| `tau` | `thermal_time_constant_s` | 0.1 |
| `x_backlash` | `initial_position_m` | 0 |

CLI 값은 SI 단위다 (기존 CLI와 같다). Simscape의 `v_backlash`, `f_hardstop` 처음 값은 받지 않는다 (처음 속도는 관성이 정하고 f(0) = 0이다, `notes.md` 7절).

## 검사 (`ArgumentError`, 모든 수는 유한, Simscape 시험 2026-12-13)

- 손실 매개변수: `SimpleGear`와 같은 검사와 문장.
- 늘: d > 0 ("backlash_m must be positive"), r > 0 ("base_radius_m must be positive"), `hard_stop_model`이 네 기호 중 하나 ("hard_stop_model must be :smooth, :full_undamped, :full_damped, or :impact").
- `:smooth`, `:full_undamped`, `:full_damped`: k > 0, c_d > 0 (Simscape: "Linear stiffness must be greater than zero", "Linear damping must be greater than zero"). `:smooth`: δ > 0.
- `:impact`: 0 ≤ e ≤ 1, v_tol ≥ 0, f_tol ≥ 0, τ > 0 (Simscape: 열이 없어도 검사한다), x_l < x₀ < x_u (경계 위나 밖이면 오류; 기존 `:impact` Hard Stop과 같은 이유, 문제 기록 031 1.8).
- 쓰지 않는 Hard Stop 매개변수는 유한한지만 검사한다 (Simscape: `:impact`에서 k −1, δ 0을 받는다).
- 오류 문장 (위에 적지 않은 것): "stiffness_N_m must be positive", "damping_N_s_m must be positive", "transition_m must be positive", "restitution must be between 0 and 1", "velocity_tolerance_m_s must be nonnegative", "force_tolerance_N must be nonnegative", "thermal_time_constant_s must be positive", "initial_position_m must be strictly inside the backlash for :impact".
- Simscape는 `:impact`에서 x₀ = x_u (경계)를 받는다. Nuri는 받지 않는다 (위).

## CLI (`network_case.jl`)

- `simple_gear`가 `enable_backlash` 키를 받는다 (TOML 논리값 또는 문자열 "true", "false"). 다른 값은 "enable_backlash must be true or false".
- true이면 부품은 `SimpleGearBacklash`이고, 위 표의 키를 받는다. 열 모델 (`temperature`, `temperatureLoad`)이면 `ThermalGear(gear; thermal_mass_J_K, initial_temperature_K)`로 감싼다 (`simple_gear`와 같다).
- false이거나 키가 없으면 지금과 같다. 이때 백래시 키는 받되 쓰지 않는다 (검사하지 않는다).
- `hardstop_model`의 모르는 값: "unknown hard stop model <값>; available: smooth, fullundamped, fulldamped, modechart" (기존 `case_entry` 형식).

## 단위 테스트 (`packages/NuriNetwork/test/gear_backlash.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 검사 오류: 위 "검사"의 항목마다 하나씩. 최소한: backlash_m 0, base_radius_m −0.05, hard_stop_model `:modechart`, `:smooth`에서 stiffness_N_m 0, damping_N_s_m 0, transition_m 0, `:full_damped`에서 stiffness_N_m −1, `:impact`에서 restitution 1.1, velocity_tolerance_m_s −1, force_tolerance_N −1, thermal_time_constant_s 0, initial_position_m = backlash_m/2, initial_position_m = backlash_m; `SimpleGear` 손실 검사 하나 (efficiency 1.2); `ThermalGear(SimpleGearBacklash(; friction_model=:constant))`. 오류가 아닌 것: `SimpleGearBacklash()` (기본값), `:impact`에서 stiffness_N_m −1, transition_m 0, restitution 0과 1, force_tolerance_N 0; `:smooth`에서 initial_position_m = backlash_m (경계 밖).
2. 합성 부품 펼침: `ThermalGear(SimpleGearBacklash(; friction_model=:temperature))`를 "sg"로 더하면 "sg/gear", "sg/thermal_mass"이고 바깥 포트 3개. `momentum_states(ThermalMass()) == (1,)`. `momentum_states`가 E가 있는 모델 (`:impact` + `:temperature`)에서 E의 상태 번호 하나, 다른 모델에서 ()다.
3. Jacobian: 051 테스트 6과 같은 방식 (중앙 차분 간격 1e-6, 차이 ≤ 1e-6 · max(1, |원소|)). 점성은 0이 아닌 값. 손실 모델 다섯 개 × Hard Stop 모델 네 개의 시험 모드가 아닌 모든 모드 (0, `:smooth` ±1..±4, `:full_undamped` ±1, ±2, `:full_damped` ±1, `:impact` ±1), 사분면 넷, 표 구간 안쪽 점 (시제품 `jacobian_check.jl`과 같은 점). 시험 모드는 f 열만 검사한다 (κ는 상수, 위 "Jacobian").
4. 충돌 한 번의 해석해 (`impact_unit.jl`): B 관성 0.01 (처음 2 rad/s), F 관성 0.05 (처음 ω_F0), 원천 없음, 기어 g 2, opposite, r 0.05, d 0.5 mm, x₀ 0.2 mm, `:impact`, v_tol 1e-3. 위 벽에 첫 충돌한다. t = 2e-3 s의 출력 (충돌 뒤 자유 비행 또는 붙음, 속도 일정)이 아래 식과 상대 1e-12 안이다:
   P = (v⁻ − v⁺)/(r² (1/J_B + g² κ/J_F)), ω_B⁺ = ω_B⁻ − r P/J_B, ω_F⁺ = ω_F⁻ + s g κ r P/J_F, v⁻ = r (ω_B⁻ − s g ω_F⁻), κ = (η + 1/η)/2.

   | 손실 | e | ω_F0 | 충돌 시각 [s] | ω_B⁺ | ω_F⁺ |
   |---|---|---|---|---|---|
   | `:constant` η 0.8, p_th 0.5 | 0.5 | 0 | 5e-4 | 0.3516483516483517 | −0.6758241758241758 |
   | `:constant` η 0.8 | 1 | 0 | 5e-4 | −0.1978021978021975 | −0.9010989010989009 |
   | `:temperature` (표, p_th 0.5), `ThermalGear` 2 J/K, T₀ 299 K, H에 다른 것 없음, τ 0.1 | 0.5 | 3 | 1.25e-4 | −4.651098306365065 | 0.3255491531825325 |
   | 같은 부품 | 0 (붙음) | 3 | 1.25e-4 | −2.434065537576709 | 1.217032768788355 |

   열 모델의 온도: T(2e-3) = T₀ + P r s g (1 − κ) ω_F0/C + E⁺ (1 − exp(−(2e-3 − t_c)/τ))/C, E⁺ = P (v⁻ + v⁺)/2, C = 2, η(299 K) = 0.9025. 기대값 299.0022863265989 (e 0.5), 299.0023478592517 (e 0). 차이 ≤ 1e-11 K. 시제품 차이: 속도 최대 8.9e-16, 온도 1.7e-13 K.
5. 손실 없는 완전 탄성 충돌 (`:none`, e 1, 테스트 4의 회로망): 충돌 뒤 운동 에너지가 충돌 전과 상대 1e-13 안이다 (κ = 1).
6. 손 조립과 같음: BL3, BL5, BL9 (`ThermalGear`)를 하위 부품을 같은 순서로 직접 더한 회로망으로 DOPRI5 rtol 1e-8 (atol 1e-11)과 NDF rtol 1e-8로 풀면 시각, 출력, 사건 목록이 `==`로 같다.
7. 시험 모델 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 = B3 값.
8. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): 10개 모델의 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음.
9. 할당: `SimpleGearBacklash` (`:smooth` + `:temperature_load`, `:impact` + `:temperature`, `:impact` + `:load_dependent`)의 `evaluate!`, `guards!`, `state_derivatives!`가 한 번 부른 뒤 `@allocated == 0`이다 (051 테스트 12와 같은 방식).
10. CLI: 예제 (BL4)가 fixture BL4 (DOPRI5 rtol 1e-8, atol 1e-11)와 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (사례 글로, DOPRI5 rtol 1e-8): BL1 (`hardstop_model = "smooth"`, `backlash_distance`, `r_base`, `transition`, `backlash_stiffness`, `backlash_damping`), BL5 (`modechart`, `coeff_rest`, `tau`, `temperature`, `thermal_mass`), BL9 (`fulldamped`, `temperatureLoad`). 오류: `enable_backlash = "yes"`, `hardstop_model = "elastic"`. `enable_backlash = false`에 백래시 키가 있어도 `SimpleGear`와 같은 결과.
11. 기존 `hard_stop_impact.jl` 테스트 6 ("impulse reset would change non-inertial states")은 그대로 통과한다 (감쇠기를 거친 질량은 여전히 비관성 상태를 바꾼다).

## 기존 테스트 변경

없음. (`ThermalMass`의 `momentum_states`를 묻는 기존 테스트는 없다. 다르면 보고서의 "질문"에 적는다.)

## 벤치마크 (`benchmarks/bench_gears_backlash.jl`)

줄 `GEARS_BACKLASH <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 10개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 아래 표. **BL5, BL8은 줄만 쓰고 판정하지 않는다** (Simscape 결함) |
| B3 사건 수 | rtol 1e-10, 세 방법: BL1 70, BL2 29, BL3 109, BL4 35, BL5 33, BL6 29, BL7 109, BL8 38, BL9 45, BL10 60 |

상대 오차는 열마다 max |차이| / max(1, 열 최대 크기)의 최대다 (`gear_load_fixtures.jl`의 상대 오차와 같다).

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| BL1 | 4e-5, 4e-7, 8e-9 | 3e-5, 5e-7, 2e-8 | 4e-5, 4e-7, 2e-8 |
| BL2 | 6e-5, 6e-8, 8e-10 | 5e-5, 8e-7, 2e-8 | 5e-5, 7e-7, 2e-8 |
| BL3 | 9e-5, 2e-6, 1e-8 | 2e-4, 2e-6, 6e-8 | 2e-4, 2e-6, 5e-8 |
| BL4 | 4e-5, 2e-7, 7e-10 | 8e-5, 9e-7, 8e-9 | 4e-5, 5e-7, 1e-8 |
| BL5 | 7e-5, 3e-7, 6e-10 | 2e-5, 2e-7, 3e-9 | 2e-5, 2e-7, 5e-9 |
| BL6 | 2e-5, 2e-8, 3e-10 | 3e-5, 4e-7, 9e-9 | 2e-5, 5e-7, 6e-9 |
| BL7 | 3e-4, 3e-6, 3e-8 | 2e-4, 4e-6, 5e-8 | 2e-4, 2e-6, 4e-8 |
| BL8 | 5e-7, 9e-9, 8e-11 | 4e-5, 4e-7, 7e-9 | 3e-5, 3e-7, 7e-9 |
| BL9 | 3e-6, 6e-8, 7e-10 | 2e-5, 4e-7, 5e-9 | 2e-5, 3e-7, 4e-9 |
| BL10 | 5e-5, 2e-6, 3e-9 | 4e-5, 7e-7, 2e-8 | 2e-5, 8e-7, 2e-8 |

시제품 측정 (`measure.jl`, 자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| BL1 | 1.24e-05, 1.24e-07, 2.64e-09 | 7.49e-06, 1.51e-07, 4.24e-09 | 1.08e-05, 1.10e-07, 3.71e-09 |
| BL2 | 1.92e-05, 1.88e-08, 2.61e-10 | 1.43e-05, 2.49e-07, 4.56e-09 | 1.40e-05, 2.28e-07, 3.64e-09 |
| BL3 | 2.88e-05, 3.50e-07, 3.21e-09 | 4.15e-05, 5.82e-07, 1.69e-08 | 6.17e-05, 4.50e-07, 1.49e-08 |
| BL4 | 1.22e-05, 4.73e-08, 2.20e-10 | 2.40e-05, 2.71e-07, 2.55e-09 | 1.29e-05, 1.35e-07, 3.24e-09 |
| BL5 | 2.02e-05, 7.09e-08, 1.87e-10 | 4.73e-06, 6.64e-08, 8.50e-10 | 3.98e-06, 4.84e-08, 1.38e-09 |
| BL6 | 3.58e-06, 5.80e-09, 8.70e-11 | 8.94e-06, 1.02e-07, 2.77e-09 | 5.27e-06, 1.57e-07, 1.69e-09 |
| BL7 | 8.87e-05, 7.63e-07, 9.60e-09 | 3.97e-05, 1.20e-06, 1.36e-08 | 3.83e-05, 5.77e-07, 1.10e-08 |
| BL8 | 1.60e-07, 2.75e-09, 2.54e-11 | 1.32e-05, 1.19e-07, 2.10e-09 | 7.27e-06, 8.93e-08, 2.32e-09 |
| BL9 | 7.43e-07, 1.83e-08, 2.18e-10 | 5.03e-06, 1.12e-07, 1.59e-09 | 4.34e-06, 8.93e-08, 1.26e-09 |
| BL10 | 1.46e-05, 4.98e-07, 9.59e-10 | 1.15e-05, 2.17e-07, 5.54e-09 | 5.92e-06, 2.54e-07, 5.75e-09 |

B2 한계 (rtol 1e-10 측정 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 모델 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| BL1 | 2e-8 | 4.49e-9, 2.72e-9, 3.61e-9 |
| BL2 | 8e-9 | 2.57e-9, 1.97e-9, 1.27e-9 |
| BL3 | 3e-8 | 5.89e-9, 8.57e-9, 6.76e-9 |
| BL4 | 4e-8 | 1.30e-8, 1.04e-8, 9.71e-9 |
| BL5 | 판정 안 함 | 8.10e-4 (세 방법, 온도 0.25 K) |
| BL6 | 7e-9 | 2.10e-9, 9.57e-10, 1.16e-9 |
| BL7 | 5e-8 | 1.38e-8, 9.51e-9, 5.73e-9 |
| BL8 | 판정 안 함 | 9.72e-3 (세 방법) |
| BL9 | 6e-9 | 1.80e-9, 1.25e-9, 1.07e-9 |
| BL10 | 2e-8 | 6.00e-9, 3.34e-9, 3.84e-9 |

사건 수 (B3)는 시제품의 수다. 독립 기준해의 사건 수와 BL7만 다르다 (기준해 94): Nuri 사건 기록은 같은 순간의 감시 함수 교차를 따로 센다. BL7의 109개 사건은 94개 시각에 있다 (15쌍 모두 감시 함수 3 (smooth 모드 ±1의 힘 부호)과 5 (토크 부호)가 같은 순간에 0이 된다. 시제품 사건 번호로 확인).

## 속도 판정 (검수 에이전트, 시제품, 2026-12-13, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`prototypes/051b-gears/nuri_wp.jl`), MATLAB은 `simscape_gears_backlash_timing.m`이다.
BL5, BL8의 Simscape 정확도는 Simscape 자신의 식을 푼 기준해 (`gears_backlash_simscape_model_BL5.csv` 결함 재현판, `..._BL8.csv` 충격량 비 재생판)로 잰다. Simscape는 물리 기준해에 수렴하지 않으므로 (0.25 K, 9.7e-3), 같은 정확도의 풀이 비용을 비교하려고 이렇게 한다. Nuri는 물리 기준해로 잰다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| BL1 | 0.24 / 0.51 | 0.29 / 0.34 | 0.27 / 0.35 |
| BL2 | 0.19 / 0.27 | 0.17 / 0.25 | 0.16 / 0.26 |
| BL3 | 0.31 / 0.39 | 0.37 / 0.40 | 0.38 / 0.43 |
| BL4 | 0.12 / 0.19 | 0.16 / 0.20 | 0.15 / 0.20 |
| BL5 | 0.23 / 0.29 | 0.23 / 0.30 | 0.22 / 0.31 |
| BL6 | 0.18 / 0.44 | 0.21 / 0.30 | 0.20 / 0.28 |
| BL7 | 0.25 / 0.38 | 0.03 / 0.29 | 0.03 / 0.29 |
| BL8 | 0.08 / 0.12 | 0.11 / 0.19 | 0.11 / 0.18 |
| BL9 | 0.34 / 0.46 | 0.37 / 0.44 | 0.35 / 0.43 |
| BL10 | 0.47 / 0.88 | 0.45 / 0.53 | 0.44 / 0.50 |

판정: 합격 (30개 쌍, 모든 점 ≤ 1, 최대 0.88 (BL10 DOPRI5)). 최대가 0.7을 넘으므로 검수 때 10회차로 잰다 (`docs/timing-method.md`).

알려진 실패: Nuri는 BDF·NDF rtol 3.2e-15 (m = 46) 점이 모든 모델에서 "BDF step size too small"이다 (051a와 같다). 다른 실패는 없다. Simscape는 BL8 ode15s RelTol 1e-4, 3.2e-5에서 "연속 영교차 1000번"으로 멈췄다. 속도 CSV에는 NaN으로 남는다 (판정 함수가 뺀다).

희소·조밀 (시제품, DOPRI5 rtol 1e-10): 10개 모델의 차이 최대 4.2e-13 (BL8), 사건 수 같음.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~11, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다). 특히 `GEARS`, `GEARS_LOAD`, `IMPACT` (031 충돌), Hard Stop을 쓰는 줄이 비트 단위로 같다.
3. 루트 `Pkg.test()` 통과.
4. `gears_backlash_work_precision.jl`이 CSV를 쓴다 (데이터 10 × 67 = 670줄 + 머리줄 1 = 671줄). 속도 판정은 검수 에이전트가 한다.

## 범위 밖

- 표·열 마찰 모델 (6개 마찰 블록)과 Limited-Slip Differential: 051c (`notes.md` 8절).
- 고장 (fault): 053.
- 다른 기어 블록의 백래시 (Simscape Simple Gear만 백래시 옵션이 있다).
- Simscape의 `v_backlash`, `f_hardstop` 처음 값.

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| Hard Stop을 B 쪽 반지름 r의 직선 Hard Stop으로 둔다 | Simscape 등가 모델 (바퀴 → Translational Hard Stop → 기어)과 손실 없이 1.7e-9 | `notes.md` 2절. F 쪽에 두면 7e-2 |
| 손실 식의 속도는 ω_B, 맞물림 열의 속도는 s g ω_F | Simscape 기록에 맞춘 결과. 손실 식에 s g ω_F를 쓰면 잔차 0.41 | `notes.md` 3절, BL3·BL10 온도 1e-9 K |
| 무부하 토크는 B 축에 바로 (Hard Stop을 거치지 않음) | 자유 구간에서 F가 무부하 토크를 받지 않는다 (5e-10) | `notes.md` 4절 |
| 사분면 부호 σ_ω는 ω_B/(s g) | 붙음 중 ω_F = 0을 지나는 순간과 ω_B = 0이 다르다. ω_F 부호로 하면 BL6 8e-6, B 축 부호로 하면 4e-10 | `notes.md` 11절 |
| 힘이 0인 모드에서 토크 부호 감시를 끈다 | λ ≡ 0이라 부호 감시가 0에 머문다. Simscape는 smooth + 부하 의존에서 "연속 영교차 1000번"으로 멈췄다 | `notes.md` 4절, 049와 같은 처리 |
| 충돌은 기존 충격량 되맞춤, 시험 모드에서 손실 식을 접선으로 | 단위 충격량 (f = 1)으로 손실 식을 그대로 쓰면 x_p ≈ 2인 유한한 토크에서 계산된다 (BL4). 접선이면 S가 정확히 선형이다 | 시제품: 충돌 한 번 해석해와 8.9e-16 |
| 자유에서 오는 충격량은 κ = ∂λ/∂t_B at t_B = 0 | Simscape 충격량 비 −g c(0) = −2.011111 (η 0.9) | `notes.md` 5절 |
| 떨어짐 충격량은 붙음 상태 (f = ∓f_tol)에서 선형화 | BL4 Simscape κ = 1.02588, c(x) + x c′(x) = 1.02589. BL8 떨어짐 κ = 1/η_i (Simscape 3번 모두) | `notes.md` 12, 14절 |
| 부하 의존의 자유→충돌 분기는 벽 방향 | Simscape는 λ = 0 ± 반올림의 부호로 고른다 (결함). 재생판이 3.4e-9로 맞아 진단을 확인했다 | `notes.md` 5, 14절 |
| 열 질량 온도를 충격량 상태로 둔다 | Simscape 충돌 열의 기어 몫 P r s g (1 − κ) ω_F⁻는 열 질량으로 바로 간다 (저장소를 거치지 않음). 시험 모드 열이 단위 충격량당 그 값이라 j S가 정확히 맞는다 | `notes.md` 9절 |
| 붙음 접촉력 적분을 충돌 열에 넣지 않는다 | 일을 하지 않는 힘이 열이 된다 (Simscape 결함, 음의 열 −0.26 J). 결함 재현판이 1.0e-9로 맞아 진단을 확인했다 | `notes.md` 10, 16절 |
| `momentum_states(::ThermalMass) = (1,)` | 기어 충돌 열이 열 질량으로 바로 가야 한다. 바뀌는 점: 기존 열 부품과 `:impact` Hard Stop이 함께 있는 회로망 (예: 열 모델 `SimpleGear` 옆의 `:impact` Hard Stop)은 전에는 "non-inertial states" 오류였고, 이제는 단위 충격량에서 계산한 손실로 온도가 뛴다 (접선 선형화가 아니다). 그런 회로망은 벤치마크와 테스트에 없고, 이 작업의 범위 밖이다. 기존 벤치마크와 테스트는 바뀌지 않는다 | `hard_stop_impact.jl` 테스트 6은 감쇠기·질량 회로망이라 그대로 오류 |
| 해석적 Jacobian | 차분 Jacobian의 잡음이 종속 상태 일관성 검사 (1e-9)를 넘는다 | 시제품 첫 판: BL4·BL5·BL8 실패 |
| BL8 반발 계수 0.55 | 0.6이면 v_tol 여유 0.033 (튐/붙음이 허용 오차에 흔들릴 수 있다), 0.55면 0.130 | `notes.md` 13절 |
| `:impact` 처음 위치는 경계 안쪽만 | 경계에서 시작하면 첫 충돌을 상승 교차로 잡지 못한다 (기존 Hard Stop과 같다) | 문제 기록 031 1.8 |
