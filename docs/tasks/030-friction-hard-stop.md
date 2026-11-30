# 030 — Simscape Foundation 마찰 2개와 Hard Stop 2개 (구간별 모델)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/025-reluctance-force-actuator.md`(모드와 감시 함수를 가진 회로망 부품의 이전 작업), `docs/tasks/020-mechanical-components.md`(기계 부품), `docs/problems/030-friction-hard-stop.md`를 읽는다. 참고: `benchmarks/matlab/simscape_friction_stop.m`(Simscape 시험 모델 F1, F2, H1, H2, H3), `benchmarks/matlab/simscape_friction_stop_timing.m`(Simscape 속도 측정), `prototypes/030-friction-stop/friction_stop_prototype.jl`(부품 `FrictionP`, `HardStopP`, 모델 `build()`, B1 측정), `prototypes/030-friction-stop/reference.jl`(BigFloat 기준해), `prototypes/030-friction-stop/nuri_wp.jl`(속도 시험). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 짧은 이름, 삼항 연산자 사슬, 사전으로 쓴 모드 전환). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~029의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation `Translational Friction`, `Rotational Friction`을 회로망 부품으로 더한다.
2. Simscape Foundation `Translational Hard Stop`, `Rotational Hard Stop`의 세 모델 (smooth, full stiffness and damping undamped rebound, full stiffness and damping damped rebound)을 회로망 부품으로 더한다. 네 번째 모델 (instantaneous impact, mode chart)은 다음 작업 031이다.
3. 시험 모델 F1, F2, H1, H2, H3을 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### 마찰 식 (Simscape R2026a `+foundation/+mechanical/+translational/friction.ssc`, `+rotational/friction.ssc`)

두 포트 R, C (같은 분야). v = e_R − e_C. 흐름 f는 R → C (Simscape `f : R.f -> C.f`).

f(v) = c_v v + s (v/v_s) exp(−(v/v_s)²) + F_C tanh(v/v_C),  s = √(2e) (F_brk − F_C),  v_s = √2 v_brk,  v_C = v_brk/10

- 편미분: df/dv = c_v + (s/v_s)(1 − 2(v/v_s)²) exp(−(v/v_s)²) + (F_C/v_C)(1 − tanh²(v/v_C)). 음수일 수 있다 (Stribeck 구간).
- 상태, 내부 미지수, 모드가 없다. `is_linear`는 false다 (Newton 풀이).
- Simscape 검사: F_brk > 0, v_brk > 0, F_C > 0, F_C ≤ F_brk, c_v ≥ 0.

| 부품 | 키워드 (기본값 = Simscape 기본값) | CLI 종류와 키 |
|---|---|---|
| `TranslationalFriction` | `breakaway_force_N` (25), `breakaway_velocity_m_s` (0.1), `coulomb_force_N` (20), `viscous_coefficient_N_s_m` (100) | `translational_friction`: `brkwy_frc`, `brkwy_vel`, `Col_frc`, `visc_coef` |
| `RotationalFriction` | `breakaway_torque_N_m` (25), `breakaway_velocity_rad_s` (0.1), `coulomb_torque_N_m` (20), `viscous_coefficient_N_m_s_rad` (0.001) | `rotational_friction`: `brkwy_trq`, `brkwy_vel`, `Col_trq`, `visc_coef` |

### Hard Stop 식 (`+translational/hardstop.ssc`, `+rotational/hardstop.ssc`)

두 포트 R, C. 상태 x = R − C의 상대 위치 [m 또는 rad] (dx/dt = v = e_R − e_C, 처음 값 x0). 흐름 f는 R → C. 위·아래 경계 x_u, x_l, 강성 k_u, k_l, 감쇠 D_u, D_l, 전이 구간 δ (smooth만).

F_u = k_u (x − x_u) + D_u v,  F_l = k_l (x − x_l) + D_l v.  full undamped만 F_u = k_u (x − x_u) + D_u v [v ≥ 0], F_l = k_l (x − x_l) + D_l v [v ≤ 0].

| 모델 (Simscape enum) | 구간과 힘 f |
|---|---|
| smooth (`smooth`, 기본) | x ≥ x_u + δ: F_u [F_u ≥ 0];  x_u ≤ x < x_u + δ: b(d) F_u [F_u ≥ 0], b(d) = 3d² − 2d³, d = (x − x_u)/δ;  x_l < x < x_u: 0;  x_l − δ < x ≤ x_l: b(d) F_l [F_l ≤ 0], d = (x_l − x)/δ;  x ≤ x_l − δ: F_l [F_l ≤ 0] |
| full undamped (`fullundamped`) | x ≥ x_u: F_u (위의 undamped 식);  x_l < x < x_u: 0;  x ≤ x_l: F_l |
| full damped (`fulldamped`) | x ≥ x_u: F_u;  x_l < x < x_u: 0;  x ≤ x_l: F_l (떨어질 때 당기는 힘도 그대로) |

- Simscape 기본값: Translational ±0.1 m, k 1e6 N/m, D 150 N·s/m, δ 0.1 mm; Rotational ±0.1 rad, k 1e6 N·m/rad, D 0.01 N·m·s/rad, δ 0.001 rad. Simscape 검사: x_l < x_u, k ≥ 0, D ≥ 0, δ > 0 (smooth).
- 네 번째 모델 `modechart` (instantaneous impact)는 031이다. 이 작업에서는 `ArgumentError`를 낸다.

### 모드와 감시 함수 (문제 기록 030 1.2)

Simscape의 `if`, `ge`를 그대로 쓰지 않고 모드마다 매끄러운 식을 쓴다 (025 1.2와 같은 이유). 모드마다 그 모드를 **떠나는 조건**만 감시 함수로 둔다. 모든 감시 함수의 방향은 +1 (상승)이다. 쓰지 않는 자리는 상수 −1이다. 감시 함수 수는 smooth 3, full 2다.

smooth (모드 번호: 0 자유, 1 위 전이·힘 있음, 2 위 전이·힘 0, 3 위 접촉·힘 있음, 4 위 접촉·힘 0, 음수는 아래 쪽 같은 뜻):

| 모드 | 힘 f | g₁ → 다음 | g₂ → 다음 | g₃ → 다음 |
|---|---|---|---|---|
| 0 | 0 | x − x_u → 1 | x_l − x → −1 | −1 |
| 1 | b F_u | x_u − x → 0 | x − (x_u + δ) → 3 | −F_u → 2 |
| 2 | 0 | x_u − x → 0 | x − (x_u + δ) → 4 | F_u → 1 |
| 3 | F_u | (x_u + δ) − x → 1 | −1 | −F_u → 4 |
| 4 | 0 | (x_u + δ) − x → 2 | −1 | F_u → 3 |
| −1 | b F_l | x − x_l → 0 | (x_l − δ) − x → −3 | F_l → −2 |
| −2 | 0 | x − x_l → 0 | (x_l − δ) − x → −4 | −F_l → −1 |
| −3 | F_l | x − (x_l − δ) → −1 | −1 | F_l → −4 |
| −4 | 0 | x − (x_l − δ) → −2 | −1 | −F_l → −3 |

full damped (0 자유, 1 위, −1 아래): 모드 0의 g₁ = x − x_u → 1, g₂ = x_l − x → −1. 모드 1의 g₁ = x_u − x → 0 (g₂ = −1). 모드 −1의 g₁ = x − x_l → 0.

full undamped (0 자유, 1 위·v ≥ 0 (감쇠 있음), 2 위·v < 0 (감쇠 없음), −1 아래·v ≤ 0, −2 아래·v > 0): 모드 0은 full damped와 같다 (→ 1, → −1). 모드 1: g₁ = x_u − x → 0, g₂ = −v → 2. 모드 2: g₁ = x_u − x → 0, g₂ = v → 1. 모드 −1: g₁ = x − x_l → 0, g₂ = v → −2. 모드 −2: g₁ = x − x_l → 0, g₂ = −v → −1.

- 자유 구간에서 위로 들어갈 때 v > 0이므로 F_u = D_u v ≥ 0이다. 그래서 "힘 있음" 모드 (1)와 "감쇠 있음" 모드 (1)로 들어간다. 아래도 같다.
- 처음 모드 (`initial_mode`)는 x0만으로 정한다: smooth x0 ≥ x_u + δ → 3, x_u ≤ x0 < x_u + δ → 1, x_l < x0 < x_u → 0, x_l − δ < x0 ≤ x_l → −1, 나머지 → −3. full x0 ≥ x_u → 1, x0 ≤ x_l → −1, 나머지 → 0. 시작 모드 맞추기 (`start_mode!`)가 부호 모드를 고친다 (예: 처음 F_u < 0이면 g₃ > 0이라서 3 → 4). 단위 테스트 5.
- 힘은 모드마다 f = 상쇄 + G v 꼴이다 (G = b D 또는 D 또는 0, 상쇄 = b k (x − x_경계) 등). 017b의 소산형 (`evaluate_dissipator!`)으로 조립한다. `is_linear`는 smooth가 false (전이 구간의 G가 x에 따라 바뀐다), full 두 모델은 true다.

| 부품 | 키워드 (기본값) | CLI 종류와 키 |
|---|---|---|
| `TranslationalHardStop` | `upper_bound_m` (0.1), `lower_bound_m` (−0.1), `model` (`:smooth`, `:full_undamped`, `:full_damped`), `upper_stiffness_N_m` (1e6), `lower_stiffness_N_m` (1e6), `upper_damping_N_s_m` (150), `lower_damping_N_s_m` (150), `transition_m` (1e-4), `initial_position_m` (0) | `translational_hard_stop`: `upper_bnd`, `lower_bnd`, `model` (`"smooth"`, `"fullundamped"`, `"fulldamped"`), `stiff_up`, `stiff_low`, `D_up`, `D_low`, `transition`, `x` |
| `RotationalHardStop` | `upper_bound_rad` (0.1), `lower_bound_rad` (−0.1), `model`, `upper_stiffness_N_m_rad` (1e6), `lower_stiffness_N_m_rad` (1e6), `upper_damping_N_m_s_rad` (0.01), `lower_damping_N_m_s_rad` (0.01), `transition_rad` (1e-3), `initial_angle_rad` (0) | `rotational_hard_stop`: `upper_bnd`, `lower_bnd`, `model`, `stiff_up`, `stiff_low`, `D_up`, `D_low`, `transition`, `phi` |

- CLI 값은 SI 단위다 (Simscape 대화 상자의 transition 기본 단위는 mm). CLI `model = "modechart"`는 오류다 (031).

### Simscape 모델 (`simscape_friction_stop.m`, 2026-11-30, ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서: 센서, 물체, 마찰 또는 Hard Stop, 나머지, 원천) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| F1 | 질량 1 kg (a), 직선 마찰 (a − 기준, 기본값), 직선 스프링 20 N/m, 힘 30 sin(πt) N | 4 s | 0 | 7.7e-10 |
| F2 | 관성 0.01 kg·m² (a), 회전 마찰 (0.05 N·m, 0.1 rad/s, 0.04 N·m, 0.001 N·m·s/rad), 회전 스프링 0.05 N·m/rad, 토크 0.06 sin(πt) N·m | 4 s | 0 | 1.4e-9 |
| H1 | 질량 1 kg (처음 속도 1 m/s), 직선 Hard Stop smooth (±0.1 m, 1e6 N/m, 150 N·s/m, δ 1e-4 m) | 1 s | 15 | 9.2e-8 (1.5) |
| H2 | 관성 0.01 kg·m² (처음 2 rad/s), 회전 Hard Stop full undamped (±0.1 rad, 100 N·m/rad, 0.01 N·m·s/rad), 토크 0.02 sin(2πt) N·m | 2 s | 43 | 4.0e-6 (1.4) |
| H3 | 질량 1 kg, 직선 Hard Stop full damped (±0.1 m, 1e4 N/m, 50 N·s/m), 직선 감쇠기 1 N·s/m, 힘 15 sin(πt) N | 4 s | 21 | 5.3e-9 |

- 출력 2개: 운동 센서 (a − 기준)의 [속도, 위치 (처음 0)]. 기록 101개.
- 기준해 (`reference.jl`): 손 미분식 (상태 [x, v])을 128비트 BigFloat 고정 간격 RK4로 풀고, 모드 전환은 걸음 안에서 이분법으로 찾는다. 간격 h, h/2, h/4 (기록 간격당 4000, 8000, 16000걸음)의 두 단계 Richardson 외삽 (1.3).
- 파일: `benchmarks/data/friction_stop_reference_<이름>.csv`, `benchmarks/data/simscape_friction_stop_<이름>.csv` (열: t_s, v, x).
- 상대 오차: 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기)의 최대 (029와 같다).

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/friction.jl`: `TranslationalFriction`, `RotationalFriction`. 키워드 생성자, docstring에 식·단위·기본값·포트 순서. 검사 (`ArgumentError`, 영어 문장): 모든 값 유한, 정지 힘 > 0, 정지 속도 > 0, 쿨롱 > 0, 쿨롱 ≤ 정지, 점성 ≥ 0. 야코비안은 위의 정확한 df/dv.
2. 새 파일 `packages/NuriNetwork/src/hard_stops.jl`: `TranslationalHardStop`, `RotationalHardStop`. 위 모드 표 그대로. 인터페이스: `component_states` 1, `initial_states` [x0], `component_guards` (3 또는 2), `guard_directions` (모두 1), `initial_mode`, `next_mode`, `guards!`, `evaluate!`, `state_derivatives!`, `is_linear`. 출력 없음. 검사: 모든 값 유한, 아래 < 위, 강성 ≥ 0, 감쇠 ≥ 0, smooth이면 δ > 0, `model`은 세 기호만 (`:modechart` 같은 다른 값은 `ArgumentError`).
   - 모드 전환표는 `if` 블록으로 쓴다 (시제품의 사전과 삼항 연산자 사슬은 코드 규칙에 맞지 않는다).
3. CLI (`network_case.jl`): 위 표의 네 종류. `model` 문자열을 기호로 바꾼다.
4. 예제 `examples/system/hard_stop.toml`: 모델 **H3** (블록 `sine_wave` → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (029와 같다): `bench_system_speed.jl` 이름 목록에 `hard_stop` (`MersenneTwister(13)`, `initialize_rhs=true`), `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (사건 없이 푼다. H3는 벽을 지나도 식이 정의되어 끝까지 간다), `sparse_network.jl`.
5. 공용 파일 `benchmarks/friction_stop_fixtures.jl`: F1, F2, H1, H2, H3 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다), 출력 행렬, 기준·Simscape CSV 읽기, 상대 오차.
6. 속도 측정 `benchmarks/compare/friction_stop_work_precision.jl`: 문제 5개, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (029와 같은 격자), 나머지는 029와 같다 (CSV 5 × 67 = 335줄).
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"friction_stop"`: MATLAB 함수 `simscape_friction_stop_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/friction_stop.jl`, `runtests.jl`에 더한다)

1. 인터페이스: 마찰은 포트 두 개 (같은 분야), 상태·내부 미지수·감시 함수 0, `is_linear` false. Hard Stop은 상태 1, 내부 미지수 0, 감시 함수 smooth 3 / full 2, 방향 모두 1, `is_linear` smooth false / full true, `initial_states`는 [x0]. `initial_mode`: 기본값 0; smooth에서 x0 = 0.1 → 1, x0 = 0.10005 → 1, x0 = 0.1002 → 3, x0 = −0.1 → −1, x0 = −0.2 → −3 (경계 x_u + δ = 0.1 + 1e-4는 Float64에서 0.10010000000000001이므로 경계 바로 위·아래 값은 쓰지 않는다, 문제 기록 1.6); full에서 x0 = 0.1 → 1, x0 = −0.1 → −1.
2. 검사 오류: 마찰의 쿨롱 30 > 정지 25, 정지 0, 정지 속도 0, 쿨롱 0, 점성 −1, NaN. Hard Stop의 아래 0.1 = 위 0.1, 강성 −1, 감쇠 −1, smooth 전이 0, `model=:modechart`. CLI `model = "modechart"`와 `model = "rigid"`는 오류.
3. 마찰 정적 값 (`NuriSystem.outputs!`, 상대 1e-12): `ControlledVelocitySource` (a − 기준, 입력 v), `ForceSensor` (a − b), `TranslationalFriction()` (b − 기준). v = 0.05 → 28.635662621797408 N, v = −0.3 → −50.27473458333101 N. 회전: `ControlledAngularVelocitySource`, `TorqueSensor`, `RotationalFriction(; breakaway_torque_N_m=0.05, breakaway_velocity_rad_s=0.1, coulomb_torque_N_m=0.04, viscous_coefficient_N_m_s_rad=0.001)`, ω = 0.02 → 0.041813252007418464 N·m.
4. 닫힌 해 (DOPRI5 rtol 1e-10, atol 1e-13, t_end 0.05, n_steps 100): `TranslationalMotionSensor` (a − 기준), `Mass(; mass_kg=1, initial_velocity_m_s=1)` (a), `TranslationalHardStop` (a − 기준; ±0.1 m, k 1e4, D 50, x0 = 0.1, 처음 모드 1). ω = 100 rad/s, ζ = 0.25, ω_d = ω√(1 − ζ²). 사건 시각 차이 ≤ 1e-11 s, 센서 출력 차이 ≤ 1e-9 (절대). 시제품: 사건 시각 차이 2e-13~6e-13 s, 출력 차이 2e-11.
   - full damped: 접촉 중 y = x − 0.1 = e^{−ζωt} sin(ω_d t)/ω_d. 사건 1개, 떠남 t = π/ω_d = 0.03244622940778889 s. t = 0.02의 센서 [속도, 위치] = [−0.36314465771780585, 0.005850002135966836]. t = 0.05: [−0.44434422508848875, −0.007799916591177146].
   - full undamped: v = 0까지 감쇠 있음, 그 뒤 y = y_max cos(ω(t − t₁)). 사건 2개: t₁ = atan(ω_d/(ζω))/ω_d = 0.013613444250345883 s (v = 0, 모드 1 → 2), 떠남 t₁ + π/(2ω) = 0.02932140751829485 s. t = 0.02: [−0.42415547991216007, 0.005712868643502278]. t = 0.05: [−0.7115311325013336, −0.014713462327041228].
5. 시작 모드 맞추기: smooth `TranslationalHardStop` (±0.1 m, k 1e6, D 150, δ 1e-4, x0 = 0.1002 → 처음 모드 3), `Mass(; mass_kg=1, initial_velocity_m_s=-2)`. 처음 F_u = 1e6 · 2e-4 − 150 · 2 = −100 < 0이므로 시작 모드 맞추기 뒤 모드 4 (힘 0)다. DOPRI5 rtol 1e-10으로 t_end 1e-5 s, n_steps 10을 풀면 힘이 0이라서 속도가 −2로 일정하다 (상대 1e-12). 1e-5 s 동안 위치는 0.1002 − 2e-5 = 0.10018 > 0.1001이라서 모드 4에 머문다.
6. CLI 예제 (H3)가 fixture H3와 `==`. 새 CLI 종류 네 개가 API 부품과 같은 결과를 낸다 (각 종류의 모든 키 포함).

## 벤치마크 (`benchmarks/bench_friction_stop.jl`, `run.jl`에 더한다)

줄 `FRICTION_STOP <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 5개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ F1 3e-9, F2 6e-9, H1 3e-7, H2 2e-5, H3 2e-8 (시제품 최대의 3배, 1.4·1.5) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 F1 0, F2 0, H1 15, H2 43, H3 21 (시제품) |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| F1 | 2e-6, 2e-8, 2e-10 | 5e-6, 4e-8, 7e-10 | 7e-6, 5e-8, 2e-9 |
| F2 | 5e-6, 3e-7, 2e-9 | 2e-5, 5e-7, 9e-9 | 2e-5, 6e-7, 8e-9 |
| H1 | 8e-5, 9e-7, 2e-8 | 3e-4, 5e-6, 2e-7 | 2e-4, 8e-6, 2e-7 |
| H2 | 2e-3, 2e-5, 2e-7 | 2e-2, 4e-4, 9e-6 | 4e-3, 3e-4, 8e-6 |
| H3 | 9e-6, 3e-7, 4e-9 | 6e-5, 1e-6, 2e-8 | 5e-5, 9e-7, 3e-8 |

시제품 측정:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| F1 | 4.81e-7, 3.64e-9, 3.62e-11 | 1.42e-6, 1.23e-8, 2.13e-10 | 2.27e-6, 1.46e-8, 4.69e-10 |
| F2 | 1.66e-6, 7.22e-8, 3.84e-10 | 4.55e-6, 1.37e-7, 2.96e-9 | 3.65e-6, 1.75e-7, 2.64e-9 |
| H1 | 2.40e-5, 2.71e-7, 4.97e-9 | 8.63e-5, 1.58e-6, 5.20e-8 | 6.20e-5, 2.41e-6, 5.15e-8 |
| H2 | 5.73e-4, 6.00e-6, 6.15e-8 | 6.57e-3, 1.26e-4, 2.78e-6 | 1.32e-3, 8.11e-5, 2.46e-6 |
| H3 | 2.90e-6, 6.95e-8, 1.28e-9 | 1.76e-5, 3.28e-7, 5.88e-9 | 1.66e-5, 2.79e-7, 9.13e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): F1 7.7e-10/7.3e-10/5.4e-10, F2 1.5e-9/1.7e-9/1.6e-9, H1 9.7e-8/4.0e-8/4.0e-8, H2 4.0e-6/1.2e-6/1.6e-6, H3 4.5e-9/5.5e-9/5.3e-9.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~6, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `friction_stop_work_precision.jl`이 CSV를 쓴다 (335줄). 시제품 시험 실행 (2026-11-30)을 판정 함수로 시험 MATLAB CSV와 비교하니 15개 쌍 모두 판정 통과: 맞춘 점 13~15개, 시간 비 최대 0.55 (F1 dopri5/ode45). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- Hard Stop의 instantaneous impact (mode chart) 모델: 031 (속도 되튐과 접촉 모드의 대수 제약).
- 위치 기반 (PB)·각 기반 (AB) 라이브러리의 마찰·Hard Stop (`Translational Friction (PB)` 등): PB 라이브러리와 함께 한다.
- Driveline 클러치·브레이크 (붙음·미끄러짐 모드): 031 뒤의 작업.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| mode chart를 031로 나눔 | 상태 되튐 (v⁺ = −e v⁻)과 접촉 모드의 대수 제약 (v = 0)은 새 수치 기능이다. 묶음 규칙: 새 수치 기능이 다르면 작업을 나눈다 | 1.1, 025 1.1 |
| 모드마다 매끄러운 식과 떠나는 조건의 감시 함수 | Simscape의 `if`·`ge`를 식 안에 두면 걸음의 시험 단계가 꺾인 점을 밟아 정확도가 허용 오차를 따르지 않는다 | 1.2, 025 1.2, 026 1.3 (방향 고정 감시 함수) |
| smooth의 `is_linear`만 false | 전이 구간의 G = b(x) D가 x에 따라 바뀐다. full 모델은 모드마다 G가 일정해 017b의 분해 재사용을 쓸 수 있다 | 017b `is_linear` 정의 |
| H2의 큰 오차를 받아들임 | 오차가 rtol에 비례해 줄고 접촉 구간에만 있다. Simscape도 같은 크기로 다르다. 조건수 문제다 | 1.4 |
| B2 한계를 모델마다 | Simscape 자체 오차가 모델마다 1e-9~4e-6으로 다르다 | 1.5 |
| 예제는 H3 | 사건이 있는 Hard Stop을 CLI로 보인다. 사건 없이 푸는 기존 검사에서도 식이 정의되어 끝까지 간다 (025 1.7의 A2 문제가 없다) | 025 1.7 |
| B1 한계는 측정의 3배 | 023~029와 같은 규칙 | 029 B1 |
