# 034 — Simscape Driveline Cone Clutch

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/032-driveline-clutches.md`(마찰 클러치 핵심), `docs/tasks/033-brakes-disc-clutch.md`(디스크 클러치, 자동 절대 허용치), `docs/tasks/030-friction-hard-stop.md`(Hard Stop의 모드별 법칙과 감시 함수)를 읽는다. 참고: `prototypes/034-cone-clutch/notes.md`(설계 메모), `prototypes/034-cone-clutch/cone_prototype.jl`(conserving 부품 `ConeLinkP`, 모델 `build()`), `prototypes/034-cone-clutch/interface.patch`(회로망 인터페이스 시제품, 검수 에이전트의 실험 수정), `prototypes/034-cone-clutch/reference.jl`(BigFloat 기준해), `prototypes/034-cone-clutch/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_cone.m`(Simscape 시험 모델 K1~K4), `benchmarks/matlab/simscape_cone_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 삼항 연산자, `invoke`, PS 연결을 `LoadedContactRotationalFriction`으로 흉내 냄). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~033의 규칙은 그대로 둔다.

## 목표

1. Cone Clutch를 032 마찰 클러치 핵심의 일곱 번째 블록으로 더한다. 변속 연결 두 가지 (PS 입력, conserving 직선 포트)를 모두 구현한다.
2. conserving 연결의 접촉 힘 꺾임과 불연속을 모드별 매끄러운 법칙과 감시 함수로 다룬다 (030 Hard Stop과 같은 방법).
3. 회로망 인터페이스에 함수 두 가지 (점을 보는 `next_mode`, 모드를 받는 되맞춤 모드)를 더한다. 기존 결과는 비트 단위로 같아야 한다.
4. 시험 모델 K1~K4를 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Cone Clutch (R2026a `sdl/+sdl/+clutches/cone_clutch.ssc`, 고정 마찰 모델, 열 포트와 고장 없음)

- 안쪽 부품은 `sdl.brakes.rotational.rotational_friction` 하나다 (032 Loaded-Contact Rotational Friction과 같다). 넘기는 값:
  - 유효 반지름 r = (d_o³ − d_i³) / (d_o² − d_i²) / (3 sin θ) [m]. θ는 원뿔 반각 [rad]이다. 계산 순서를 이 식 그대로 쓴다 (단위 테스트 3이 `==`로 비교한다).
  - μ_s, μ_k, N_min (force_min), 처음 잠김은 그대로 넘긴다.
  - **점성 계수는 0으로 고정해서 넘긴다** (소스 119행). 블록 화면의 `mu_visc`는 식에 쓰이지 않는다. K1 Simscape 모델에 mu_visc = 0.05를 넣어도 기준해 (점성 0)와 차이가 1.1e-9였다 (`notes.md`).
- 한계: s = (N − N_min) r [N ≥ N_min], 0 (그 밖). tK = μ_k s, tP = μ_s s, tM = −μ_s s [N·m]. 모드, 감시 함수, 되맞춤, 잠김 판정은 032 핵심이다.
- 기본값: d_o 0.15 m, d_i 0.1 m, θ 12° (기본 r = 0.3046165085004616 m), μ_s 0.35, μ_k 0.3, N_min 1 N.
- 검사 (Simscape assert와 같다): d_i > 0, d_o > d_i, 0 < θ ≤ π/2, μ_k > 0, μ_s > μ_k, N_min ≥ 0, 모두 유한.

### 변속 연결 (`shift_linkage`)

1. **PS** (기본값): 포트 B, F (회전), 입력 N [N] (수직력). 출력 없음. 032 Loaded-Contact Rotational Friction과 같은 식이다 (점성 0).
2. **conserving**: 포트 B, F (회전), S (직선, 한 포트, 땅 기준). 입력 없음. 상태 x [m] (연결 위치), x′ = v_S. 출력 X = x [m].
   - s = x dir, v_s = v_S dir (dir = +1 `:positive`, −1 `:negative`).
   - 뒤 멈춤 힘: back_stop이고 s < 0 (엄격)이면 F_back = k x + c v_S, 아니면 0.
   - 링 힘: s ≥ gap (포함)이면 F_stroke = k (x − gap dir) + c v_S, 아니면 0.
   - S에서 부품으로 흐르는 힘: f_S = F_back + F_stroke + b_l v_S [N].
   - 수직력: N = F_stroke dir = k (s − gap) + c v_s. 감쇠 때문에 음수일 수 있다 (그때 N < N_min이라 마찰이 없다).
   - 매개변수 (기본값): back_stop (true), gap (0.003 m), k (1e6 N/m), c (1e3 N·s/m), b_l (100 N·s/m), dir (`:positive`), 처음 위치 x₀ (0 m).
   - 검사 (conserving에서만. Simscape assert가 conserving 가지 안에 있다): gap > 0, k > 0, c > 0, b_l ≥ 0, 유한. 처음 풀림이면 x₀ dir ≤ gap, 처음 잠김이면 x₀ dir ≥ gap. 어기면 `ArgumentError`. PS에서는 연결 매개변수와 처음 위치를 검사하지 않는다 (K2는 PS, 처음 잠김, x₀ 기본값 0이다).
   - 접촉 힘은 경계에서 c v_S만큼 뛴다. 030 `TranslationalHardStop(model=:full_damped)`와 같은 법칙이지만 경계의 포함 규칙 (뒤 엄격, 링 포함)과 초기 모드가 다르다. 030 코드를 그대로 쓰지 않는다.

### conserving의 모드 (설계, 시제품 `ConeLinkP`)

- 클러치 모드 c ∈ {−1, 0, 1, 2 (자유), 3 (시험)}은 032와 같다.
- 연결 모드 l: −1 뒤 접촉, 0 빈 구간, 1 링 접촉이고 N < N_min, 2 링 접촉이고 N ≥ N_min.
  - 링 접촉을 둘로 나누는 이유: N이 S 절점 속도 (대수 미지수)에 달린다. N_min의 꺾임을 모드로 나누면 모드마다 식이 일차라 `is_linear = true`가 성립하고 꺾임을 감시 함수로 찾는다 (메모리 규칙 "모드별 매끄러운 법칙", 025).
- 회로망 모드는 정수 하나다. mode = 10 (l + 1) + (c + 1)로 묶고, 도우미 함수 (예: `cone_clutch_mode(clutch, link)`, `clutch_mode_part(mode)`, `link_mode_part(mode)`)로 나누고 합친다. 이 묶음을 쓰는 모든 함수를 `ConeClutch{:conserving}`에 따로 정의한다 (아래 목록). 032의 일반 함수는 원래 모드 값 (부호, `== 0`)을 읽으므로 그대로 부르면 틀린다.
- 감시 함수 5개, 순서와 방향 `(1, 1, 1, 1, 0)`:
  1. 연결 1: l = 0이면 s − gap (링 닿음), l = −1이면 s (뒤에서 떨어짐), l ≥ 1이면 gap − s (링에서 떨어짐).
  2. 연결 2: l = 0이면 −s (뒤 닿음, back_stop이 false면 −1), l = −1이면 −1, l = 1이면 N − N_min, l = 2이면 N_min − N.
  3~5. 클러치: 032 감시 함수 1~3과 같은 값 (한계는 지금 연결 모드로 계산).
  - 연결 감시 함수를 앞에 두는 이유: 모드 정착 (`settle_one_mode!`)은 앞 감시 함수부터 모드를 바꾼다. 클러치가 앞이면 처음 잠김 (K4)이 한계 0인 임시 연결 모드에서 풀린다 (시제품에서 실제로 생겼다).
- 032 규칙을 다시 쓰는 방법 (재귀와 모드 해석 오류를 막는다):
  - 클러치 전환은 032의 3인자 `next_mode`를 그대로 부른다. `ConeClutch{:conserving}`은 3인자를 정의하지 않으므로 보통 디스패치가 `FrictionClutch` 메서드로 간다 (`invoke`를 쓰지 않는다).
  - `settled_mode`, `velocity_reset`, `mode_after_reset`은 같은 서명으로 재정의하므로 일반 메서드를 클러치 부분으로 부르면 재정의로 되돌아온다. 이 셋의 032 규칙은 `cone_clutch.jl` 안의 작은 도우미 함수로 옮겨 쓴다 (클러치 모드와 한계를 인자로 받는다). `friction_clutches.jl`은 바꾸지 않는다 (032, 033 벤치마크 줄 불변).
- 전환 (`next_mode`의 5인자 형):
  - 연결 1: l = 0 → 점의 N = k (s − gap) + c v_s가 N_min 이상이면 2, 아니면 1. l = −1, 1, 2 → 0.
  - 연결 2: l = 0 → −1, l = 1 → 2, l = 2 → 1.
  - 클러치 (감시 함수 3~5): 032 `next_mode`에 클러치 부분과 (감시 함수 번호 − 2)를 넘기고 연결 부분은 그대로 둔다.
  - 마찰이 생기는 순간의 잠김: 새 연결 모드가 2이고 옛 연결 모드가 2가 아니며 클러치가 ±1이고 |S| ≤ 1e-12 · max(|ω_B|, |ω_F|, 1)이면 클러치를 0 (잠김)으로 바꾼다. 이유: 한계가 0인 동안 반올림 토크 (시제품 −7.7e-16)로 풀린 클러치는 S = 0인 채로 미끄럼 모드에 있다. 마찰이 생기면 미끄럼 감시 함수가 정확히 0에서 시작해 0 지남을 놓치고, 마찰이 미끄럼을 키운다 (에너지가 생긴다. 시제품에서 단위 테스트 5의 세 번째 모델이 ±1.74 rad/s로 벌어졌다).
- 처음 모드: 클러치는 처음 잠김이면 0, 아니면 2 (032와 같다). 연결은 s₀ = x₀ dir ≥ gap이면 1, back_stop이고 s₀ < 0이면 −1, 아니면 0. 링 접촉의 1과 2는 모드 정착이 감시 함수 2로 맞춘다.
- 잔차 (모드마다 일차):
  - B, F: 032 핵심과 같다 (B → F 흐름 −τ, 점성 0).
  - S: f_S (위 식). Jacobian ∂f_S/∂v_S = b_l + c (l ≠ 0일 때) [N·s/m].
  - 토크 행: 잠김 e_B − e_F = 0. 미끄럼 τ ∓ tK = 0이며 l = 2일 때 tK = μ_k r (N − N_min)이 v_S에 일차로 달린다: S 열에 ∓μ_k r c dir를 더한다 (∂(τ − tK)/∂v_S = −μ_k r c dir, 모드 1). 자유와 시험 모드는 032와 같다.
  - 상태 미분 x′ = v_S.
- 되맞춤 (잠김 사건):
  - `velocity_reset`: |c| = 1이고 감시 함수 3이면 (묶음 (0, l), 0.0, nothing).
  - `reset_free_mode(component, mode)` = 묶음 (2, l), `reset_probe_mode(component, mode)` = 묶음 (3, l). 연결 모드를 잃지 않는다.
  - `mode_after_reset`: 032 규칙을 클러치 부분에 쓰고 (한계는 새 연결 모드로) 연결 부분은 그대로 둔다. 한 방향 규칙은 없다.
  - `settled_mode`: 032 규칙을 클러치 부분에 쓴다.
  - `impulse_reset!`의 `across_difference`는 포트 1, 2 (B, F)를 쓴다. 상태 x는 충격량 응답이 0이다 (`momentum_states`는 빈 튜플 그대로).

### 회로망 인터페이스 (`interface.patch`)

- `component_interface.jl`: `next_mode(component, mode, guard, view, point)` (기본값은 3인자 `next_mode`를 부른다), `reset_free_mode(component, mode)`, `reset_probe_mode(component, mode)` (기본값은 1인자 함수를 부른다). docstring을 단다.
- `network_block.jl`의 `apply_event!`: 5인자 `next_mode(component, old_mode, local_guard, local_view, point)`를 부른다.
- `mode_settling.jl`의 `settle_one_mode!`: 5인자를 부른다 (점은 probe를 쓸 때 probe 점, 아니면 지금 점).
- `impulse_reset.jl`: `old_mode`를 먼저 읽고 `reset_free_mode(component, old_mode)`, `reset_probe_mode(component, old_mode)`를 부른다.
- 검수 에이전트가 이 패치로 벤치마크 전체를 실행했다: 1740개 통과, 값은 033 기록과 같다 (시간만 다름).

### 시험 모델 (`simscape_cone.m`, `cone_prototype.jl`, 2026-12-02, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서도 같다) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| K1 | 관성 0.3 (b, 10 rad/s), 관성 1 (f), Cone Clutch (PS, 기본값), 감쇠 0.5와 비틀림 스프링 2 (f − 기준), 토크 0.6 sin 2t (b), N = 17 − 17 cos 1.5t | 6 s | 3 (035 뒤 5) | 1.1e-9 |
| K2 | 관성 0.2 (b), 관성 0.5 (f), Cone Clutch (PS, 0.2/0.12 m, 20°, μ_s 0.4, μ_k 0.3, N_min 5, 처음 잠김), 비틀림 스프링 5 (f − 기준), 토크 1 + 1.5 sin πt (b), N = 20 | 5 s | 5 | 6.0e-9 |
| K3 | K1의 회전 쪽, Cone Clutch (conserving, 기본 연결, x₀ 0), 질량 0.5 (s), 힘 5 + 30 sin t (s) | 8 s | 11 | 9.3e-10 |
| K4 | K2의 관성·스프링·토크, Cone Clutch (conserving, dir `:negative`, back_stop false, x₀ −0.00302 (예압 20 N), 처음 잠김, 기본 원뿔, μ_s 0.4, μ_k 0.3, N_min 2), 질량 0.5 (s), 힘 −14 − 16 cos 1.3t (s) | 6 s | 6 | 6.0e-9 |

- 부품 순서 (시제품 `build`): 센서 B, 센서 F, 관성 B, 관성 F, (K3, K4: 직선 센서 s, 질량), 클러치, (K3, K4: 힘 원천 s − 기준), (K1, K3: 감쇠), 스프링, 토크 원천. 회로망 입력 순서: K1, K2는 N, τ. K3, K4는 F_s, τ.
- 출력: K1, K2 [ω_B, ω_F] (회로망 출력 1, 3행), K3, K4 [ω_B, ω_F, X] (1, 3, 7행. 7행은 클러치 출력 X. 직선 센서의 위치 (6행)는 센서 자신의 변위라 X와 다르다).
- 사건이 덮는 경우: 링 닿음 (K3 0.0569 s, 닿는 순간 N = c v_s ≥ N_min이라 l = 2로 들어간다), 링에서 떨어짐, 뒤 멈춤 닿음과 떨어짐 (K3), N이 N_min을 지남 (K4 1.8608 s), 연결이 풀린 동안 미끄럼 0 지남 (K4 2.3450 s, 한계 0이라 반대 미끄럼), dir 음수, back_stop 없음 (K4 x > 0 구간), 처음 잠김 (K2, K4).
- 잠김 판정 (되맞춤 뒤 잠긴 토크와 한계의 최소 거리): K1 0.144, K2 0.718, K3 0.0183, K4 0.708 [N·m].
- 기준해 (`reference.jl`): 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다. 클러치 사건, 되맞춤, 판정은 033과 같다. 연결 사건 (s = gap, s = 0, N = N_min)은 감시 함수 이분법으로 찾는다. K1의 N = N_min 교차는 걸음 경계로 나눈다. 기록 간격당 800, 1600, 3200걸음의 두 단계 외삽 (두 단계 차이 ≤ 2.4e-18, K3). 사건 시각은 시제품과 소수 6자리까지 같다.
- 파일: `benchmarks/data/cone_reference_<K1~K4>.csv`, `benchmarks/data/simscape_cone_<K1~K4>.csv`.

## 구현할 것

1. 회로망 인터페이스 (위 "회로망 인터페이스"): `component_interface.jl`, `network_block.jl`, `mode_settling.jl`, `impulse_reset.jl`. 새 함수 이름은 내보내지 않아도 된다 (`next_mode`, `reset_free_mode`, `reset_probe_mode`는 이미 내보낸다).
2. 새 파일 `packages/NuriNetwork/src/cone_clutch.jl`: `ConeClutch{L} <: FrictionClutch` (L = `:ps` 또는 `:conserving`, 매개변수 타입). 생성자 `ConeClutch(; shift_linkage=:ps, outer_diameter_m=0.15, inner_diameter_m=0.1, cone_half_angle_rad=12π/180, static_coefficient=0.35, kinetic_coefficient=0.3, threshold_force_N=1, initial_state=:unlocked, back_stop=true, ring_hub_gap_m=0.003, stop_stiffness_N_m=1e6, stop_damping_N_s_m=1e3, linkage_viscous_N_s_m=100, direction=:positive, initial_position_m=0)`.
   - PS: `torque_limits`는 입력 N으로 위 식. 연결 매개변수는 저장하되 쓰지 않는다 (Simscape도 PS에서 무시한다). docstring에 적는다.
   - conserving: 위 "conserving의 모드"의 함수를 모두 정의한다: `port_domains`, `component_inputs` (0), `component_states` (1), `component_internals` (1), `component_outputs` (1), `component_guards` (5), `guard_directions`, `initial_states`, `initial_mode`, `evaluate!`, `state_derivatives!`, `component_outputs!`, `guards!`, `next_mode` (5인자), `settled_mode`, `velocity_reset`, `reset_free_mode` (2인자), `reset_probe_mode` (2인자), `mode_after_reset`. 3인자 `next_mode`는 정의하지 않는다 (회로망은 5인자만 부른다).
   - 잘못된 `shift_linkage`, `direction`, `initial_state`는 `ArgumentError`.
   - docstring에 r, 한계, 연결 힘, N의 식을 적는다. 내보낸다.
3. CLI (`network_case.jl`) 타입 `cone_clutch`, 값은 SI (각은 rad): `d_o`, `d_i`, `theta`, `shift_linkage` ("ps", "conserving"), `back_stop` (논리값), `ring_hub_gap`, `transl_stiffness`, `transl_damping`, `visc_fric_transl`, `direction` ("positive", "negative"), `mu_static`, `mu_coulomb`, `force_min`, `initial_state_locked`, `init_pos`. `mu_visc`는 받지 않는다 (알 수 없는 키 오류. 블록이 쓰지 않는 값이다). 포트는 PS면 [B, F], conserving이면 [B, F, S].
4. 예제 `examples/system/cone_clutch.toml`: 모델 **K3** (블록 `sine_wave` 둘 → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 8, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (033과 같다): `bench_system_speed.jl` 이름 목록에 `cone_clutch`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
5. 공용 파일 `benchmarks/cone_fixtures.jl`: K1~K4 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차.
6. 속도 측정 `benchmarks/compare/cone_work_precision.jl`: 문제 K1~K4, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 4 × 67 = 268줄. 세 방법 모두 `auto_scale_absolute_tolerance=true` (아래 "시험 속도 판정").
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"cone"`: MATLAB 함수 `simscape_cone_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/cone_clutch.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 인터페이스: `ConeClutch()`는 `ConeClutch{:ps}`, `FrictionClutch`, 포트 2개 (회전), 입력 1, 출력 0, 상태 0, 감시 함수 3, `clutch_viscous_coefficient` 0. 기본 r = 0.3046165085004616 (상대 1e-14). `ConeClutch(shift_linkage=:conserving)`은 포트 3개 (회전, 회전, 직선), 입력 0, 상태 1, 내부 미지수 1, 출력 1, 감시 함수 5, 방향 `(1, 1, 1, 1, 0)`, `is_linear` true, `resolves_after_reset` true. 인터페이스 기본값: 감시 함수가 없는 부품 (예: `Inertia()`)에서 5인자 `next_mode`가 3인자와 같고, 2인자 `reset_free_mode`, `reset_probe_mode`가 1인자와 같다.
2. 검사 오류 (경계값을 쓰지 않는다):
   - 두 연결 공통: d_i = 0, d_o = 0.09 (< d_i), θ = 0, θ = 1.6 (> π/2), μ_k = 0, μ_s = 0.2 (< μ_k), N_min = −1, `shift_linkage = :lever`, `initial_state = :open`.
   - `shift_linkage = :conserving`에서만: gap = 0, k = 0, c = 0, b_l = −1, `direction = :up`, 처음 풀림이고 x₀ = 0.004, 처음 잠김이고 x₀ = 0.001 (dir 양수), 처음 잠김이고 x₀ = 0.004, dir 음수 (x₀ dir = −0.004 < gap).
   - 오류가 아닌 경우: PS의 `ConeClutch(initial_state=:locked)` (x₀ 기본값 0), PS의 `ConeClutch(ring_hub_gap_m=0)` (PS는 연결 매개변수를 검사하지 않는다).
   - CLI: `shift_linkage = "lever"`, `mu_visc` 키는 오류.
3. PS와 하중 접촉의 같음: K1과 K2를 `LoadedContactRotationalFriction(effective_radius_m = 같은 식의 r, 같은 μ, threshold_force_N, initial_state)`로 바꾼 회로망의 출력과 사건 시각이 `==`.
4. K1~K4 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 K1 5 (035 문턱 사건 2개 포함, 검수에서 3을 고침), K2 5, K3 11, K4 6.
5. 연결의 처음 상태:
   - 뒤 멈춤 들어감: conserving 기본 연결, x₀ = 0, 처음 풀림, 회전 쪽은 관성 둘 (J 1, 1)만, 질량 0.5 (s), 힘 상수 −5 N (s). t = 1에서 X = −5e-6 (상대 1e-6). 시작에서 감시 함수 −s가 정확히 0이다. 모드 정착의 시험점 (probe)이 뒤 접촉으로 보내야 한다 (보내지 않으면 X가 −0.05 수준으로 흘러간다).
   - 앞으로 밀기: 같은 모델에 힘 +5 N. t = 0.01에서 X > 0이고 사건 0개 (아직 링에 닿지 않는다: 빈 구간 이동 3 mm에 약 0.03 s 이상).
   - 링 경계의 처음 잠김: conserving, x₀ = gap, 처음 잠김, 토크 입력 0, 관성 둘 정지, 힘 상수 +20 N. t = 1에서 |ω_B|, |ω_F| ≤ 1e-12, X = 0.003 + 2e-5 (상대 1e-9), 사건 1개 (N이 N_min을 지남). 시제품: ω 1.6e-19, X 상대 9e-15. 위 "마찰이 생기는 순간의 잠김" 규칙이 없으면 ω가 ±1.74로 벌어진다.
   - 모델 (세 경우 같다): 부품 순서 센서 B, 센서 F, 관성 B (J 1), 관성 F (J 1), 직선 센서 s, 질량 0.5 (s), 클러치 (b, f, s), 힘 원천 (s − 기준), 토크 원천 (b − 기준). 입력 F_s, τ 상수. 시제품 `cone_prototype.jl`의 `linkage_model`과 같다.
6. 방향 대칭: K3을 dir `:negative`, 힘 −(5 + 30 sin t)로 바꾸면 회전 출력이 K3과 1e-12 · max(1, 최대 크기) 안에서 같고, X는 −X (같은 허용치), 사건 수 11.
7. 희소·조밀 (`linear_solver=:sparse`와 `:dense`): K1~K4 출력 차이 ≤ 1e-12 · max(1, 최대 크기)와 사건 수 같음 (시제품 최대 3.3e-13, K3).
8. CLI 예제 (K3)가 fixture K3 (DOPRI5 rtol 1e-8, atol 1e-11)와 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (K2 PS, K4 conserving 음수 방향).
9. 회귀: 031 IMPACT, 032 CLUTCH, 033 BRAKE 벤치마크 줄이 033 병합 출력과 같다 (인터페이스 변경 확인).

## 벤치마크 (`benchmarks/bench_cone.jl`, `run.jl`이 자동으로 찾는다)

줄 `CONE <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 4개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ K1 7e-9, K2 2e-8, K3 1e-8, K4 2e-8 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 K1 5 (035 뒤, 검수에서 3을 고침), K2 5, K3 11, K4 6 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10. 3배가 올림 값에 1% 안으로 가까운 칸 셋은 한 단계 더 올렸다: K3 DOPRI5 1e-10, K4 DOPRI5 1e-8과 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| K1 | 2e-5, 5e-7, 4e-9 | 2e-5, 4e-7, 6e-9 | 2e-5, 4e-7, 7e-9 |
| K2 | 5e-6, 5e-8, 5e-10 | 6e-5, 2e-6, 3e-8 | 6e-5, 2e-6, 3e-8 |
| K3 | 6e-8, 5e-10, 2e-11 | 3e-5, 6e-7, 2e-8 | 3e-5, 5e-7, 2e-8 |
| K4 | 1e-7, 4e-10, 6e-12 | 4e-5, 9e-7, 3e-8 | 4e-5, 9e-7, 3e-8 |

시제품 측정 (자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| K1 | 6.43e-6, 1.39e-7, 1.13e-9 | 4.28e-6, 1.09e-7, 1.82e-9 | 4.32e-6, 1.01e-7, 2.15e-9 |
| K2 | 1.46e-6, 1.42e-8, 1.39e-10 | 1.70e-5, 3.97e-7, 8.79e-9 | 1.76e-5, 3.95e-7, 8.63e-9 |
| K3 | 1.71e-8, 1.59e-10, 3.32e-12 | 7.47e-6, 1.76e-7, 3.99e-9 | 7.55e-6, 1.38e-7, 3.75e-9 |
| K4 | 3.09e-8, 9.84e-11, 1.66e-12 | 1.07e-5, 2.91e-7, 7.37e-9 | 1.01e-5, 2.81e-7, 7.18e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): K1 1.8e-9/1.8e-9/2.1e-9, K2 5.8e-9/2.9e-9/2.9e-9, K3 9.3e-10/3.2e-9/2.9e-9, K4 6.0e-9/2.5e-9/2.2e-9.

## 시험 속도 판정 (검수 에이전트, 2026-12-02, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비). Nuri는 시제품 (`nuri_wp.jl`, `NURI_AUTO` 0과 1), MATLAB은 `simscape_cone_timing.m`이다.

| 모델 | 쌍 | 고정 atol 중앙/최대 | 자동 atol 중앙/최대 |
|---|---|---|---|
| K1 | 세 쌍 | 0.025~0.035 / 0.050 | 0.028~0.033 / 0.062 |
| K2 | 세 쌍 | 0.021~0.034 / 0.059 | 0.017~0.029 / 0.054 |
| K3 | 세 쌍 | 0.10~0.12 / 0.21 | 0.076~0.084 / 0.13 |
| K4 | dopri5/ode45 | 0.13 / **1.50** | 0.092 / 0.23 |
| K4 | bdf/ode15s, ndf/ode15s | 0.078 / 0.13 | 0.071 / 0.12 |

판정: 고정 atol은 불합격 (K4 dopri5/ode45 14점 중 1점이 1.50), 자동 atol은 합격 (모든 쌍의 최대 0.23).
- 1.50의 원인: ode45 rtol 1e-11의 정확도 13.38에 맞출 때, Nuri 고정 atol은 rtol 1e-12 이하에서 정확도가 12.9~13.3에 포화되어 늦은 점 (rtol 3e-15, 0.44 s)을 쓴다. 자동 atol은 rtol 1e-12에서 13.33에 닿는다.
- 그래서 `cone_work_precision.jl`은 033 brake와 같이 세 방법 모두 `auto_scale_absolute_tolerance=true`로 잰다. MATLAB 쪽 Simscape는 AutoScaleAbsTol 기본값 (켬)이다. 사용자 결정 (2026-12-01, 033 문제 기록 1.11): 기본값은 꺼짐, 속도 측정에서만 켠다. 벤치마크 B1~B3와 단위 테스트는 끈 상태 (기본값)를 쓴다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~9, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `cone_work_precision.jl`이 CSV를 쓴다 (268줄). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 열 포트 (온도 의존 μ 표), 고장 (faults), 속도·온도 의존 마찰 표: 하지 않는다.
- Synchronizer, Double-Sided Synchronizer (Dog Clutch, Cone Clutch, Translational Detent의 조립), Dog Clutch, Detent, Disc Brake (암호화): 다음 작업.
- `mu_visc`: 블록이 쓰지 않으므로 API와 CLI에 두지 않는다.
- PS 입력 N의 N_min 꺾임 감시 함수: 032와 같이 두지 않는다 (입력만의 꺾임, 032 문제 기록 1.6의 후속 과제). 같은 이유로 PS (와 032 하중 접촉)에서 "마찰이 생기는 순간의 잠김" 경우 (한계 0, S = 0, 알짜 토크 0에서 N이 N_min을 넘음)는 고치지 않는다. 034 문제 기록에 후속 과제로 적는다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| Cone Clutch를 032 핵심의 일곱 번째 블록으로 | 소스가 같은 안쪽 마찰 부품에 r_eff와 N만 계산해 넘긴다 | 032, 033 디스크 클러치 |
| mu_visc를 두지 않는다 | 소스 119행이 0으로 고정한다. Simscape 결과로도 확인했다 (K1, mu_visc 0.05, 차이 1.1e-9) | 이 작업 준비 |
| 매개변수 타입 `ConeClutch{L}` | 두 연결은 포트, 입력, 상태, 감시 함수 수가 다르다. 다중 디스패치로 나눈다 (AGENTS.md 코드 규칙) | 032 `UnidirectionalClutch`의 선택값 (같은 포트라 한 타입) |
| 링 접촉을 N < N_min과 N ≥ N_min으로 나눈다 | N이 대수 미지수 v_S에 달려 모드마다 일차를 지키려면 꺾임을 모드로 나눠야 한다. 감시 함수로 꺾임 시각을 찾는다 | 025 1.x, 030 (모드별 매끄러운 법칙) |
| 점을 보는 `next_mode` | 링에 닿는 순간 새 연결 모드가 N = c v_s에 달린다. 사건 뒤에는 그 부품의 모드 정착을 건너뛰므로 (`frozen`) 전환 함수가 정해야 한다 | 이 작업 준비 |
| 모드를 받는 되맞춤 모드 | 잠김 되맞춤의 자유·시험 모드가 상수면 연결 모드를 잃는다 | 이 작업 준비 |
| 마찰이 생기는 순간의 잠김 | 한계 0에서 S = 0인 미끄럼 모드는 마찰이 생길 때 0 지남을 놓친다. Simscape는 w_tol 안에서 다시 잠근다 | 이 작업 준비 (단위 테스트 5) |
| 속도 측정은 자동 절대 허용치를 켠다 | MATLAB 쪽 AutoScaleAbsTol 기본값과 같은 허용치 정의끼리 비교한다. 고정 atol은 K4 끝 점에서 포화로 1.50 | 033 1.6, 033 1.11 (사용자 결정) |
| 연결 감시 함수를 앞에 | 모드 정착이 앞 감시 함수부터 바꾼다. K4 처음 잠김이 한계 0인 임시 모드에서 풀리는 오류를 시제품에서 보았다 | 이 작업 준비 |
| 경계 포함 규칙을 Simscape 그대로 | 뒤 s < 0 엄격, 링 s ≥ gap 포함. 030 초기 모드 (`x <= 경계`)를 쓰면 기본 x₀ = 0이 뒤 접촉으로 시작한다 | 이 작업 준비 |
| B1 한계는 측정의 3배 | 023~033과 같은 규칙. 3배가 올림 값에 가까운 칸은 한 단계 더 올린다 | 033 B1 |
