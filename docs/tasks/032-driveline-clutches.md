# 032 — Simscape Driveline 클러치·마찰: Fundamental Friction Clutch와 감싸개 블록 네 개

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/031-hard-stop-impact.md`(충격량 상태 되맞춤), `docs/tasks/030-friction-hard-stop.md`(모드별 법칙과 감시 함수), `docs/tasks/019-dependent-states.md`(종속 상태 줄이기), `docs/problems/032-driveline-clutches.md`를 읽는다. 참고: `benchmarks/matlab/simscape_clutch.m`(Simscape 시험 모델 C1~C5), `benchmarks/matlab/simscape_clutch_timing.m`(Simscape 속도 측정), `prototypes/032-clutch/clutch_prototype.jl`(부품 `ClutchP`, `apply_event!` 덮어쓰기), `prototypes/032-clutch/models.jl`(모델 `build()`), `prototypes/032-clutch/probes.jl`(검은 상자 시험 재현), `prototypes/032-clutch/reference.jl`(BigFloat 기준해), `prototypes/032-clutch/nuri_wp.jl`(속도 시험). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 짧은 이름, 한 구조체에 모은 다섯 블록, 패키지 함수 덮어쓰기와 `invoke`, 삼항 연산자 사슬). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~031의 규칙은 그대로 둔다.

## 목표

1. Simscape Driveline의 마찰 클러치 다섯 블록을 회로망 부품으로 더한다: Fundamental Friction Clutch, Logic-Controlled Clutch, Unidirectional Clutch, Loaded-Contact Rotational Friction, Loaded-Contact Translational Friction.
2. 잠김은 031의 충격량 상태 되맞춤으로 들어가고, 되맞춤 뒤 잠긴 모드에서 푼 전달 토크로 잠김을 확정하거나 반대쪽 미끄럼으로 보낸다.
3. 시험 모델 C1~C6를 독립 기준해와 Simscape에 비교하고, C1~C5의 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Simscape의 동작 (검은 상자 시험, 문제 기록 1.1·1.2)

핵심 `fundamental_clutch.sscp`는 암호화되어 있다. 아래 동작은 R2026a 검은 상자 시험 P1~P14 (`prototypes/032-clutch/probes.jl`이 P1, P3, P6, P7, P9, P12를 재현한다)로 확인했다.

- 포트 B (base), F (follower). 미끄럼 속도 S = ω_F − ω_B. 전달 토크 τ는 클러치가 B에 주는 토크다 (F에는 −τ). Nuri 흐름 (R = B → C = F)은 q = −τ다.
- 입력 tK (운동 마찰 토크), tP (위 정지 한계), tM (아래 정지 한계) [N·m]. 감싸개 블록이 이 셋을 계산한다 (아래 "블록").
- 미끄럼: τ = tK sign(S). tanh 같은 매끄러움은 없다 (P1: ω_B(1) = 9가 정확하다).
- 잠김: S가 0을 지나는 순간에만 판단한다. 그때 S′ = 0을 만드는 잠긴 토크 τ_L이 tM ≤ τ_L ≤ tP이고 tK ≠ 0이면 잠긴다 (속도 도약 없음). τ_L > tP이면 정방향 (S > 0) 미끄럼, τ_L < tM이면 역방향 미끄럼으로 바로 간다 (P3). tK = 0이면 잠기지 않고 반대 방향으로 미끄러진다 (P10).
- 풀림: 잠긴 동안 τ > tP이면 정방향, τ < tM이면 역방향 미끄럼 (P2, P12, 입력 계단 P7). 속도 도약 없음.
- 처음: 풀린 상태 (기본)에서 S(0) > 0이면 정방향, < 0이면 역방향 (P8: \|S\| < w_tol이어도 미끄러진다), S(0) = 0이면 잠긴다 (P6, 한계는 위와 같이 검사). 잠긴 상태로 시작하면 S(0) = 0이어야 한다.
- 한 방향 (unidirectional = 1): S ≥ 0만 허용한다. 정방향 미끄럼 τ = tK, S가 0을 지나면 τ_L ≤ tP일 때 잠긴다 (tK 조건 없음, 아래 한계 없음, P9). 잠긴 동안 τ > tP이면 정방향으로 풀린다.
- 출력: S [rad/s], M (+1 정방향, −1 역방향, 0 잠김 또는 처음 풀림).
- Wait 띠 (w_tol, 기본 0.001 rad/s)는 만들지 않는다 (1.2). w_tol, v_tol 키는 받지 않는다.

### Nuri 모드

내부 미지수 1개: τ [N·m 또는 N] (B에 주는 토크·힘). 잔차: R 흐름량 += q, C 흐름량 −= q, q = −τ + b (e_R − e_C) (b: 점성 계수, Loaded-Contact만. 나머지는 b = 0). 식 행은 모드마다 다르다. 모드마다 J가 일정하므로 `is_linear`는 true다.

| 모드 | 뜻 | 식 행 |
|---|---|---|
| 1 | 정방향 미끄럼 | τ − tK = 0 |
| −1 | 역방향 미끄럼 (한 방향 클러치는 쓰지 않는다) | τ + tK = 0 |
| 0 | 잠김 | e_R − e_C = 0 |
| 2 | 자유 (처음 정착 전, 되맞춤의 자유 모드) | τ = 0 |
| 3 | 충격량 시험 (되맞춤 계산에서만, q = 1) | τ + 1 = 0 |

감시 함수 3개, 방향 (1, 1, 0):

| 모드 | g₁ | g₂ | g₃ (방향 0) |
|---|---|---|---|
| 1 | −S | −1 | −1 (즉시 맞물림 Logic-Controlled는 E − 0.5) |
| −1 | S | −1 | 같다 |
| 0 | τ − tP | tM − τ (한 방향은 −1) | 같다 |
| 2 | −1 | −1 | 1 |
| 3 | −1 | −1 | −1 |

- tK, tP, tM은 감시 함수를 계산하는 점의 입력·상태로 계산한다.
- `initial_mode`: 처음 잠김이면 0, 아니면 2.
- `next_mode` (모드 맞추기 경로와 풀림 사건): (0, g₁) → 1, (0, g₂) → −1, (1, g₁) → −1, (−1, g₁) → 1, 나머지는 그대로.
- `settled_mode` (방향 0 감시 함수의 정착): 모드 2에서만 바꾼다. \|S\| ≤ 1e-12 · max(\|e_R\|, \|e_C\|, 1)이면 0, S > 0이면 1, S < 0이면 −1 (한 방향 클러치는 `ArgumentError("unidirectional clutch cannot start with negative slip")`). 다른 모드는 그대로 돌려준다. 시작 정착에서 g₃ = 1은 0이 아니므로 탐침점을 쓰지 않는다.
- `velocity_reset`: 모드 ±1의 g₁ 사건이면 (0, 0.0, `nothing`) (목표 상대 속도 0으로 잠김 진입). 나머지는 `nothing` (`next_mode` 경로).
- `reset_free_mode` 2, `reset_probe_mode` 3. 클러치의 `momentum_states`는 () (기본).
- 출력 (Fundamental Friction Clutch만): y₁ = S = e_C − e_R, y₂ = M (모드 ±1이면 그 값, 아니면 0).

### 되맞춤 뒤 모드 확정 (1.3)

새 부품 함수 `mode_after_reset(component, old_mode, new_mode, view, point)` (기본: `new_mode`를 돌려준다). `impulse_reset!`이 상태를 되맞추고 새 모드를 넣은 뒤, 되맞춘 x에서 새 모드로 회로망을 풀고 이 함수를 불러 그 결과를 부품 모드로 쓴다 (`frozen` 표시는 그대로). 클러치 (새 모드 0일 때, τ는 잠긴 모드에서 푼 값):

1. τ > tP → 1.
2. 한 방향 클러치 → 0.
3. τ < tM → −1.
4. tK ≤ 0 → −old_mode.
5. 그 밖 → 0.

- 되맞춤 오류 문장을 부품에 맞지 않는 "hard stop"에서 일반 문장으로 바꾼다: `"impulse reset needs inertia at the component ports"`, `"impulse reset would change non-inertial states"` (기존 테스트 변경 참고).

### 블록 (Simscape 감싸개 소스, R2026a)

| 블록 | 포트, 입력 | tK, tP, tM | 매개변수 (Simscape 기본값) |
|---|---|---|---|
| `FundamentalFrictionClutch` | B, F (회전); 입력 tK, tP, tM [N·m]; 출력 S, M | 입력 그대로 | `unidirectional` (false), `initial_state` (:unlocked) |
| `LogicControlledClutch` | B, F (회전); 입력 E | tK = t_f f, tP = t_s f, tM = −t_s f | `kinetic_torque_N_m` t_f (10), `static_torque_N_m` t_s (20), `transition` (:instant), `time_constant_s` (0.1), `initial_state` (:unlocked) |
| `UnidirectionalClutch` | H, R (회전) | 0, 0, 0, 한 방향 | `direction` (:positive), `initial_state` (:unlocked) |
| `LoadedContactRotationalFriction` | B, F (회전); 입력 N [N] | s = (N − N_min) [N ≥ N_min] r, tK = μ_k s, tP = μ_s s, tM = −μ_s s | `geometry` (:radius), `effective_radius_m` (0.13), `outer_diameter_m` (0.15), `inner_diameter_m` (0.1), `static_coefficient` μ_s (0.35), `kinetic_coefficient` μ_k (0.3), `threshold_force_N` N_min (1), `viscous_N_m_s_rad` b (0), `initial_state` (:unlocked) |
| `LoadedContactTranslationalFriction` | B, F (직선); 입력 N [N] | 위와 같고 r = 1 (힘 [N]) | `static_coefficient` (0.35), `kinetic_coefficient` (0.3), `threshold_force_N` (1), `viscous_N_s_m` (0), `initial_state` (:unlocked) |

- Logic-Controlled의 맞물림 f: `:instant` f = [E ≥ 0.5], `:scaled` f = min(max(E, 0), 1), `:time_constant` 상태 f, df/dt = ([E ≥ 0.5] − f)/T, f(0) = 1 (처음 잠김) 또는 0. 상태는 이 모델만 1개다 (`momentum_states`에 넣지 않는다).
- Unidirectional의 `:positive`는 B = H, F = R이고 `:negative`는 B = R, F = H다 (Simscape 소스와 같다).
- Loaded-Contact Rotational의 `:annular`는 r = (d_o³ − d_i³) / (3 (d_o² − d_i²)). 직선 블록은 Simscape의 바퀴·축 변환 (반지름 1/(2π) m, w_tol = 2π v_tol)과 같은 식이다.
- 검사 (`ArgumentError`, 모두 유한해야 한다): t_f ≥ 0, t_s ≥ t_f, T > 0, μ_k > 0, μ_s > μ_k, N_min ≥ 0, b ≥ 0, r > 0, d_i > 0, d_o > d_i, 기호 값은 위 목록 안 (`initial_state`는 :unlocked, :locked; `direction`은 :positive, :negative; `geometry`는 :radius, :annular; `transition`은 :instant, :time_constant, :scaled).
- 처음 잠김 (`initial_state = :locked`)인데 S(0) ≠ 0이면 019의 일관성 검사가 `ArgumentError`를 낸다 (지금 동작 그대로).
- 잠긴 클러치가 속도 원천에 직접 묶이면 019의 "dependent states driven by inputs" 오류가 난다 (범위 밖).

### 시험 모델 (`simscape_clutch.m`, `models.jl`, 2026-11-30, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서도 같다) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| C1 | 관성 0.5 (b), 관성 1 (f), Logic-Controlled (b − f; 즉시, t_f 1, t_s 1.5, E = 상수 1), 비틀림 스프링 4 (f − 기준), 감쇠 1 (f − 기준), 토크 0.5 + 2.5 sin(πt) (b) | 8 s | 8 | 2.9e-9 |
| C2 | 관성 0.3 (b, 10 rad/s), 관성 1 (f), Logic-Controlled (b − f; 시간 상수 0.1 s, t_f 2, t_s 3), 감쇠 0.4 (f − 기준), 토크 0.5 sin 3t (b), E = Step(0.5; 0 → 1) + Step(3; 0 → −1) (둘 다 `zero_crossing=true`) | 5 s | 5 (계단 2 포함) | 5.2e-10 |
| C3 | 관성 0.2 (h), 관성 1 (r), Unidirectional (H = h, R = r; positive), 감쇠 0.5 (r − 기준), 토크 0.5 + 1.5 sin 2πt (h) | 4 s | 7 | 2.3e-9 |
| C4 | 질량 1 (a), 질량 2 (b), 직선 스프링 20 (a − 기준), Loaded-Contact Translational (B = a, F = b; μ_s 0.3, μ_k 0.2, N_min 1, b 0.1), 힘 6 sin 1.5t (b), N = 10 + 5 sin 3t | 8 s | 8 | 9.7e-9 (회전 쌍둥이, 1.7) |
| C5 | 관성 0.5 (a, 3 rad/s), 관성 1 (c), Loaded-Contact Rotational (B = a, F = c; :annular 0.15/0.1 m, μ_s 0.35, μ_k 0.3, N_min 1), 비틀림 스프링 10 (c − 기준), 감쇠 0.5 (c − 기준), 토크 1.2 sin 2t (a), N = 50 − 50 cos(πt/2) | 8 s | 5 | 5.0e-9 |
| C6 | 관성 0.5 (a, 3 rad/s), C5의 브레이크 (B = a, F = 기준), 토크 1.2 sin 2t, 같은 N. 모든 방법에 `maximum_step_s` = 0.16 s (1.6) | 8 s | 4 | 없음 (1.8) |

- 출력: C1, C2 [ω_b, ω_f], C3 [ω_h, ω_r], C4 [v_a, v_b], C5 [ω_a, ω_c], C6 [ω_a, θ_a] (운동 센서). fixture는 회로망 출력에서 이 행을 고른다 (시제품 `OUTPUT_ROWS`). 기록 101개.
- 시제품의 C3은 Fundamental (한 방향) + 상수 입력 0 세 개로 만들었다. fixture는 `UnidirectionalClutch` (입력 없음)를 쓰고 토크 블록이 회로망 입력 1이 된다 (결과는 같다).
- 잠김 판정 (되맞춤 뒤 잠긴 토크와 한계의 최소 거리): C1 0.666, C2 0.45, C3 0.417, C4 0.756, C5 0.689, C6 0.486 [N·m 또는 N]. 판정이 풀이기마다 바뀌지 않는다.
- 기준해 (`reference.jl`): 손 미분식을 128비트 BigFloat 고정 간격 RK4로 풀고 사건은 이분법. 잠김 진입은 충격량 방향 f(τ=1) − f(τ=0)으로 S = 0에 맞추고 S′(τ_L) = 0의 τ_L로 판정한다. C2의 E 계단과 C5·C6의 N = N_min 꺾임은 걸음 경계로 나눈다. 기록 간격당 400, 800, 1600걸음의 두 단계 외삽 (두 단계 차이 ≤ 2.6e-20).
- 파일: `benchmarks/data/clutch_reference_<C1~C6>.csv`, `benchmarks/data/simscape_clutch_<C1~C5>.csv`.
- 상대 오차: 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기)의 최대.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/friction_clutches.jl`: 위 다섯 블록 (생성자 키워드, 검사, docstring에 위 식). 모드, 감시 함수, `next_mode`, `settled_mode`, `velocity_reset`, `mode_after_reset`, 출력은 다섯 블록이 공유하는 함수로 쓴다 (블록마다 다른 것은 tK, tP, tM 계산, 한 방향 여부, 점성 b, 상태, 입력·출력 수다). 내보낸다.
2. `component_interface.jl`: `mode_after_reset(component, old_mode, new_mode, view, point)` (기본 `new_mode`). 내보낸다.
3. `impulse_reset.jl`: 되맞춤 뒤 새 모드로 회로망을 풀고 `mode_after_reset`의 결과를 부품 모드로 쓴다 (`frozen`, 캐시 처리는 지금과 같다). 오류 문장 두 개를 위 일반 문장으로 바꾼다. 031 Hard Stop의 결과는 비트 단위로 같아야 한다 (기본 `mode_after_reset`은 모드를 바꾸지 않는다).
4. CLI (`network_case.jl`): 타입과 키 (값은 SI):
   - `fundamental_friction_clutch`: `unidirectional` (true/false), `initial_state_locked` ("unlocked", "locked").
   - `logic_controlled_clutch`: `t_friction`, `t_locked`, `transition_model` ("instant", "timeConstant", "scaled" → `:instant`, `:time_constant`, `:scaled`), `transition_time_constant`, `initial_state_locked`.
   - `unidirectional_clutch`: `transmission_direction` ("positive", "negative"), `initial_state_locked`.
   - `loaded_contact_rotational_friction`: `geometry_model` ("radius", "annular"), `r_eff`, `d_o`, `d_i`, `mu_static`, `mu_coulomb`, `force_min`, `mu_visc` (수 하나), `initial_state_locked`.
   - `loaded_contact_translational_friction`: `mu_static`, `mu_coulomb`, `force_min`, `mu_visc`, `initial_state_locked`.
   - 기호 값은 문자열이어야 하고 목록 밖이면 `ArgumentError` (받는 값 목록을 문장에 쓴다). 기존 `mu_visc` 특수 처리 (Simple Gear의 배열)는 Nuri 키워드 `:mu_visc`에만 걸리므로 새 키와 겹치지 않게 한다.
5. 예제 `examples/system/clutch.toml`: 모델 **C1** (블록 `constant` → E, `sine_wave` → 토크), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 8, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (031과 같다): `bench_system_speed.jl` 이름 목록에 `clutch`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (사건 없이 풀면 잠긴 채로 남는다: 식이 정의된다), `sparse_network.jl`.
6. 공용 파일 `benchmarks/clutch_fixtures.jl`: C1~C6 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다. 시제품의 `ClutchP(:logic …)`는 `LogicControlledClutch`, `ClutchP(:fundamental; unidirectional=true)`와 상수 입력 0 세 개는 C3에서 `UnidirectionalClutch` (입력 없음: 원천 블록 `tK`, `tP`, `tM`을 빼고 토크 블록이 입력 1이 된다), `ClutchP{Tr}(:loaded …)`는 `LoadedContactTranslationalFriction`, `ClutchP{Rot}(:loaded …)`는 `LoadedContactRotationalFriction(geometry=:annular, outer 0.15, inner 0.1)`), 출력 행 선택, C6의 `maximum_step_s` = 8/50 (`NuriODE.with_maximum_step`), 기준·Simscape CSV 읽기, 상대 오차.
7. 속도 측정 `benchmarks/compare/clutch_work_precision.jl`: 문제 C1~C5, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (031과 같은 격자). CSV 5 × 67 = 335줄.
8. `alternating_timing.jl`의 `MEASUREMENTS`에 `"clutch"`: MATLAB 함수 `simscape_clutch_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/friction_clutches.jl`, `runtests.jl`에 더한다)

아래 "두 관성 시험"은 `RotationalMotionSensor` (b − 기준), 같은 센서 (f − 기준), `Inertia(J_B, ω_B0)` (b), `Inertia(J_F, ω_F0)` (f), 클러치 (b − f), 필요하면 `ControlledTorqueSource` (b − 기준; 입력 +u는 b에 +u)를 이 순서로 더한 회로망이다. 회로망 입력 순서는 클러치 입력, 토크 입력이다. 풀이는 DOPRI5 rtol 1e-10, atol 1e-13. 값과 시각의 허용 차이는 1e-9다 (시제품은 1e-12 안).

1. 인터페이스: 다섯 블록 모두 내부 미지수 1, 감시 함수 3, 방향 (1, 1, 0), `is_linear` true, `initial_mode` 2 (처음 잠김이면 0), `reset_free_mode` 2, `reset_probe_mode` 3, `momentum_states` (). 입력 수: Fundamental 3, Logic-Controlled 1, Unidirectional 0, Loaded-Contact 1. 출력 수: Fundamental 2, 나머지 0. 상태 수: Logic-Controlled `:time_constant` 1 (처음 값 0, 처음 잠김이면 1), 나머지 0. `next_mode` 표의 모든 칸. 기본 `mode_after_reset`은 `new_mode`.
2. 검사 오류 (경계값을 쓰지 않는다): t_f = −1, t_s = 0.5 (t_f 1), T = 0, μ_k = 0, μ_s = 0.2 (μ_k 0.3), N_min = −1, b = −1, r = 0, d_i = 0.2 (d_o 0.15), d_i = −0.1, `initial_state = :open`, `direction = :forward`, `geometry = :disk`, `transition = :linear`, NaN 하나. CLI: `transition_model = "linear"`, 알 수 없는 키 `w_tol = 0.001`, 문자열이 아닌 `initial_state_locked = 1`은 오류.
3. 검은 상자 시험 재현 (Simscape 값, 1.1):
   - P1: Logic-Controlled (t_f 1, t_s 2), E = `Constant(1)`, J_B 1 (10 rad/s), J_F 2 (0). 사건 1개, 시각 20/3. t = 10에서 ω_B = ω_F = 10/3.
   - P3: Logic-Controlled (1, 1.2), E 1, J 1, 1, ω_F0 = 5, 토크 `Constant(3)`. 사건 1개 (t = 1), 잠기지 않는다. t = 2에서 ω_B = 6, ω_F = 5.
   - P6: Logic-Controlled (1, 2), E 1, 둘 다 정지, 토크 `Constant(-1)`. 사건 0개 (처음부터 잠김). t = 1에서 ω_B = ω_F = −0.5.
   - P7: Logic-Controlled (1, 2, 처음 잠김), E = `Step(1.0, 1.0, 0.0; zero_crossing=true)` + `Step(2.0, 0.0, 1.0; zero_crossing=true)` (`Sum([1, 1])`), 토크 −1. 클러치 사건은 t = 3에 1개. t = 1.5에서 ω_B = −1, ω_F = −0.5. t = 3.5에서 ω_B = ω_F = −1.75.
   - P9: Unidirectional (`:positive`, H = b, R = f), ω_F0 = 1, 토크 `Step(2.0, 1.0, -1.0; zero_crossing=true)`. t = 1에 잠김, t = 2에 풀림. t = 3에서 ω_B = 0.5, ω_F = 1.5. `:negative`로 같은 클러치의 노드 순서를 바꿔 (H = f, R = b) 더하면 같은 값이다.
   - P10: Fundamental, 입력 `Constant(0)`, `Constant(2)`, `Constant(-2)`, ω_F0 = 1, 토크 1. 사건 1개 (t = 1), 출력 M은 t > 1에서 −1. t = 2에서 ω_B = 2, ω_F = 1.
   - P12: Fundamental, 입력 0.3, 2, −0.4, 둘 다 정지, 토크 `Ramp(; slope=1)`. 사건 1개 (t = 0.8, g₂). t = 5에서 ω_B = 11.08, ω_F = 1.42. 출력 S = ω_F − ω_B, M은 t < 0.8에서 0, 뒤에서 −1.
4. 즉시 맞물림과 연속 E: Logic-Controlled (1, 2), 둘 다 정지, E = `Ramp(; slope=-0.5, initial_output=1.0)`, 토크 −1. 첫 클러치 사건 시각과 1의 차이 ≤ 1e-7. t = 2에서 ω_B = −1.5, ω_F = −0.5 (차이 ≤ 1e-7). 이 시험만 허용 차이가 1e-7이다: E = 0.5인 순간은 아직 맞물림 (E ≥ 0.5)이라 E 감시 함수의 사건에서는 풀리지 않고, 바로 뒤 불연속으로 뛴 한계 감시 함수를 사건 찾기가 약 1e-8 s 오차로 잡는다 (시제품: 사건 2개, t = 2 값의 차이 4.9e-9).
5. 처음 상태 오류: (가) Logic-Controlled 처음 잠김, ω_B0 = 1, ω_F0 = 0 → `ArgumentError` (019의 일관성 검사, 시제품: "inconsistent dependent states at t = 0.0"). (나) Unidirectional, ω_H0 = 1, ω_R0 = 0 → `ArgumentError("unidirectional clutch cannot start with negative slip")`.
6. 사건 경로: C1을 BDF·NDF (rtol 1e-10)와 고정 간격 `RK4()` (n_steps 8000, 80칸마다 고른 기록)로 풀면 사건 8개, 기준해 상대 오차는 BDF·NDF B1 한계 안, RK4 ≤ 1e-12 (시제품 3.7e-13). C1~C5의 `linear_solver=:sparse`와 `:dense` (DOPRI5 rtol 1e-10): 출력 차이 ≤ 1e-12 · max(1, 최대 크기), 사건 수 같음 (시제품: 같다).
7. Loaded-Contact Rotational의 `:radius`와 `:annular`: r_eff = (0.15³ − 0.1³)/(3 (0.15² − 0.1²))를 준 `:radius`가 C5와 같은 결과 (차이 ≤ 1e-12). Logic-Controlled `:scaled`: E = `Constant(0.6)`, t_f 1, t_s 2인 P1 모델은 t_f 0.6, t_s 1.2, E = 1인 즉시 모델과 같은 결과 (차이 ≤ 1e-12).
8. CLI 예제 (C1)가 fixture C1과 `==`. 다섯 CLI 타입의 키가 API 부품과 같은 결과를 낸다 (작은 모델 하나씩: Logic-Controlled는 P1, Fundamental은 P10, Unidirectional은 P9, 직선은 C4, 회전은 C5).
9. 031 회귀: `hard_stop_impact.jl`이 바뀐 오류 문장으로 통과하고, IMPACT 벤치마크 줄이 031 병합 출력과 같다.

## 벤치마크 (`benchmarks/bench_clutch.jl`, `run.jl`에 더한다)

줄 `CLUTCH <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이 또는 none> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 6개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol, C6은 `maximum_step_s` 0.16). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ C1 9e-9, C2 6e-9, C3 2e-8, C4 3e-8, C5 3e-8 (시제품 최대의 3배). C6은 `simscape=none` |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 C1 8, C2 5, C3 7, C4 8, C5 5, C6 4 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 2e-6, 3e-8, 2e-10 | 3e-5, 6e-7, 2e-8 | 3e-5, 6e-7, 2e-8 |
| C2 | 8e-6, 2e-7, 2e-9 | 2e-5, 3e-7, 6e-9 | 7e-6, 2e-7, 6e-9 |
| C3 | 6e-6, 2e-7, 2e-9 | 2e-5, 8e-7, 2e-8 | 3e-5, 8e-7, 2e-8 |
| C4 | 3e-6, 3e-8, 3e-10 | 5e-5, 2e-6, 3e-8 | 5e-5, 1e-6, 3e-8 |
| C5 | 7e-5, 6e-7, 2e-8 | 4e-5, 7e-7, 2e-8 | 3e-5, 7e-7, 2e-8 |
| C6 | 3e-5, 5e-7, 9e-9 | 2e-5, 5e-7, 1e-8 | 2e-5, 5e-7, 2e-8 |

시제품 측정:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 5.26e-7, 7.40e-9, 5.20e-11 | 7.94e-6, 1.79e-7, 4.35e-9 | 7.64e-6, 1.73e-7, 4.23e-9 |
| C2 | 2.65e-6, 5.74e-8, 5.71e-10 | 4.76e-6, 8.07e-8, 1.83e-9 | 2.04e-6, 4.47e-8, 1.92e-9 |
| C3 | 1.97e-6, 3.37e-8, 4.49e-10 | 3.38e-6, 2.64e-7, 5.08e-9 | 7.48e-6, 2.54e-7, 5.81e-9 |
| C4 | 8.35e-7, 8.67e-9, 8.23e-11 | 1.49e-5, 3.50e-7, 8.56e-9 | 1.47e-5, 3.20e-7, 8.45e-9 |
| C5 | 2.01e-5, 1.89e-7, 4.98e-9 | 1.02e-5, 2.23e-7, 5.29e-9 | 8.82e-6, 2.13e-7, 5.07e-9 |
| C6 | 8.41e-6, 1.42e-7, 2.98e-9 | 4.61e-6, 1.52e-7, 3.29e-9 | 4.27e-6, 1.48e-7, 3.44e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): C1 2.9e-9/2.8e-9/2.5e-9, C2 7.0e-10/1.7e-9/1.8e-9, C3 2.2e-9/3.9e-9/4.3e-9, C4 9.6e-9/1.7e-9/1.6e-9, C5 6.8e-9/1.8e-9/1.8e-9.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~9, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `clutch_work_precision.jl`이 CSV를 쓴다 (335줄). 시제품 시험 실행 (2026-11-30)을 판정 함수로 시험 MATLAB CSV와 비교하니 15개 쌍 모두 판정 통과: 맞춘 점 14~15개, 시간 비 최대 0.11 (C5 dopri5/ode45). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

031의 `packages/NuriNetwork/test/hard_stop_impact.jl` 113행과 120행의 오류 문장만 바꾼다: `"hard stop impact needs inertia at its ports"` → `"impulse reset needs inertia at the component ports"`, `"impact impulse would change non-inertial states"` → `"impulse reset would change non-inertial states"`. 검사하는 경우와 값은 그대로다.

## 범위 밖

- Simscape Wait 띠 (w_tol, v_tol): 만들지 않는다 (1.2). 차이: tK = 0인 채 S가 0을 지나고 \|S\| < w_tol 안에서 tK가 생기면 Simscape는 바로 잠긴다 (속도 도약 ≤ w_tol). Nuri는 운동 마찰로 S = 0까지 미끄러진 뒤 잠긴다. M 출력은 그 띠 안에서 다를 수 있다.
- 열 포트, 온도·속도 의존 마찰 표 (friction_model의 표 모델), 고장 (faults): 하지 않는다.
- Disk Friction Clutch, Cone Clutch, Band Brake, Double-Shoe Brake, Synchronizer, Dog Clutch: 다음 작업 (같은 핵심을 쓴다).
- 기본 최대 걸음: 잠긴 동안 상태가 변하지 않는 모델 (C6)은 사용자가 `maximum_step_s`를 줘야 입력에만 의존하는 풀림을 놓치지 않는다 (1.6). 기본값은 이 작업에서 바꾸지 않는다.
- 속도 원천에 직접 묶인 잠긴 클러치: 019의 오류를 그대로 낸다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 동작을 검은 상자 시험으로 정함 | 핵심이 암호화되어 있고 문서에 식이 없다. 시제품이 Simscape와 1e-9 안에서 같다 | 021 Simple Gear (같은 방법) |
| 잠김 진입에 031 되맞춤 (목표 0) | Simscape는 S = 0에서만 잠가 도약이 없지만, 사건 위치 오차만큼 남은 S를 없애야 잠긴 제약이 019 일관성 검사를 통과한다. 운동량은 보존된다 | 031 1.5 |
| `mode_after_reset`로 잠김 확정 | 잠김과 통과는 잠긴 모드의 토크로만 가를 수 있다. 되맞춤 전의 점에는 그 토크가 없다 | 1.3 |
| 처음 모드를 방향 0 감시 함수로 | 상태를 보는 시작 정착 경로가 이미 있다 (`settled_mode`) | 1.4, 다이오드 (017b) |
| 즉시 맞물림에 E − 0.5 감시 함수 | 입력에만 의존하는 한계 변화를 적분기가 건너뛴다 | 1.5 |
| Wait 띠를 만들지 않음 | 도약은 상태를 바꿔야 하는데 모드 맞추기 경로는 상태를 바꾸지 못한다. 차이는 w_tol 크기이고 tK = 0 통과 뒤에만 생긴다 | 1.2 |
| C4의 Simscape를 회전 쌍둥이로 | 직선 블록이 Simscape에서 첫 전환에 멈춘다. 같은 미분식이라 같은 기준해를 쓴다 | 1.7 |
| C6을 기준해만으로 | 기준에 직접 잠기는 브레이크는 Simscape가 풀지 못하지만, 가장 흔한 쓰임새라 시험해야 한다 | 1.6, 1.8 |
| B1 한계는 측정의 3배 | 023~031과 같은 규칙 | 031 B1 |
