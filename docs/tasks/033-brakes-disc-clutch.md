# 033 — Simscape Driveline Band Brake, Double-Shoe Brake, Disc Friction Clutch

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/032-driveline-clutches.md`(마찰 클러치 핵심), `docs/tasks/030-friction-hard-stop.md`(매끄러운 마찰), `docs/problems/033-brakes-disc-clutch.md`를 읽는다. 참고: `benchmarks/matlab/simscape_brake.m`(Simscape 시험 모델 D1~D4), `benchmarks/matlab/simscape_brake_timing.m`(Simscape 속도 측정), `prototypes/033-brakes/brake_prototype.jl`(브레이크 부품 `DrumBrakeP`, 모델 `build()`), `prototypes/033-brakes/reference.jl`(BigFloat 기준해), `prototypes/033-brakes/nuri_wp.jl`(속도 시험). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 삼항 연산자, 디스크 클러치를 `LoadedContactRotationalFriction`과 `Gain`으로 흉내 냄). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~032의 규칙은 그대로 둔다.

## 목표

1. Band Brake와 Double-Shoe Brake를 한 포트 회로망 부품으로 더한다 (Simscape 소스 공개, 매끄러운 tanh 마찰, 잠김 없음).
2. Disc Friction Clutch를 032 마찰 클러치 핵심의 여섯 번째 블록으로 더한다 (압력 입력).
3. 시험 모델 D1~D4를 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Band Brake와 Double-Shoe Brake (R2026a `band_brake.ssc`, `double_shoe_brake.ssc`, 열 포트와 고장 기능 없는 경우)

- 포트 S 하나 (회전), 입력 F [N] (띠 장력 또는 작동기 힘). 흐름 τ_b [N·m]가 S에서 부품으로 들어간다 (축에는 −τ_b):
  τ_b = F⁺ L tanh(4 ω / ω_thr) + b ω,  F⁺ = F (F > 0), 0 (F ≤ 0),  ω = S의 각속도 [rad/s].
- 매끄러운 법칙이다. 내부 미지수, 상태, 감시 함수가 없다. `is_linear`는 false이고 Jacobian은 ∂τ_b/∂ω = F⁺ L (4/ω_thr)(1 − tanh²) + b다. F = 0에서 기울기가 꺾이지만 감시 함수를 두지 않는다 (문제 기록 1.5).
- Band Brake의 팔 L = (exp(μ φ) − 1) r_drum. 매개변수 (Simscape 기본값): `drum_radius_m` r_drum (0.15), `wrap_angle_rad` φ (3π/2), `friction_coefficient` μ (0.3), `viscous_N_m_s_rad` b (0.01), `threshold_velocity_rad_s` ω_thr (0.01). 검사: r_drum > 0, φ > 0, μ > 0, b ≥ 0, ω_thr > 0, 유한.
- Double-Shoe Brake의 팔 (소스 그대로, θ_s는 Simscape의 "Shoe span angle" theta_shoe이고 식에서는 끝 각으로 쓰인다):
  - θ_max = min(θ_s, π)
  - M_N = r_drum r_pin / sin θ_max · ((θ_s − θ_0)/2 − (sin 2θ_s − sin 2θ_0)/4)
  - a_T = r_drum² (cos θ_0 − cos θ_s) / sin θ_max
  - c = r_act + r_pin cos θ_pin
  - M_F = μ r_drum / sin θ_max · ((cos θ_0 − cos θ_s) r_drum + (cos 2θ_s − cos 2θ_0) r_pin / 4)
  - 자기 잠김 수준 λ = μ (4 r_drum / r_pin (cos θ_0 − cos θ_s) + cos 2θ_s − cos 2θ_0) / (2θ_s − 2θ_0 − sin 2θ_s + sin 2θ_0)
  - L = μ a_T c (1/(M_N − M_F) + 1/(M_N + M_F))
- Double-Shoe 매개변수 (기본값): `drum_radius_m` (0.15), `actuator_radius_m` r_act (0.1), `pin_radius_m` r_pin (0.125), `pin_angle_rad` θ_pin (π/12), `shoe_start_angle_rad` θ_0 (π/36), `shoe_end_angle_rad` θ_s (2π/3), `friction_coefficient` (0.3), `viscous_N_m_s_rad` (0.01), `threshold_velocity_rad_s` (0.01). 검사 (Simscape assert와 같다): r_drum, r_act, r_pin > 0; 0 ≤ θ_pin < π; 0 ≤ θ_0 < π − θ_pin; 0 < θ_s < π − θ_pin − θ_0; μ > 0; b ≥ 0; ω_thr > 0; λ < 1 이면 받고, 아니면 `ArgumentError("double-shoe brake is self-locking (locking level must be below 1)")`.
- 기본 기하의 값: Band L = 0.4666810714328029 m, Double-Shoe L = 0.21250805419119653 m, λ = 0.338168068844005 (시제품 Float64).

### Disc Friction Clutch (R2026a `disk_friction_clutch.ssc`, 고정 마찰 모델, 열 포트와 고장 없음)

- 032의 `FrictionClutch` 하위 타입. 포트 B, F (회전), 입력 P [Pa]. 모드, 감시 함수, 되맞춤, `resolves_after_reset`는 032 핵심 그대로다.
- s = (P − p_min) [P ≥ p_min] r nS A d_f [N·m], tK = μ_k s, tP = μ_s s, tM = −μ_s s. r는 032 Loaded-Contact Rotational과 같다 (`:radius`의 r_eff, `:annular`의 (d_o³ − d_i³)/(3 (d_o² − d_i²))).
- 매개변수 (기본값): `geometry` (:radius), `effective_radius_m` (0.13), `outer_diameter_m` (0.15), `inner_diameter_m` (0.1), `surface_count` nS (4), `piston_area_m2` A (0.001), `derating_factor` d_f (1), `threshold_pressure_Pa` p_min (100), `static_coefficient` μ_s (0.35), `kinetic_coefficient` μ_k (0.3), `viscous_N_m_s_rad` b (0), `unidirectional` (false), `initial_state` (:unlocked).
- 검사: 032 Loaded-Contact Rotational의 검사 (기하, μ_k > 0, μ_s > μ_k, b ≥ 0)와 nS ≥ 1, A > 0, 0 < d_f ≤ 1, p_min ≥ 0. `unidirectional`이 true면 032의 한 방향 규칙 (S ≥ 0, 아래 한계 없음, tK 조건 없음)을 쓴다.

### 시험 모델 (`simscape_brake.m`, `brake_prototype.jl`, 2026-12-01, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서도 같다) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| D1 | 관성 0.2 (a, 8 rad/s), Band Brake (a; 기본값), 토크 1 + 0.8 sin 2t (a), F = 3 + 4 sin 1.2t (3.32 s, 4.53 s에 0을 지난다) | 6 s | 0 | 4.9e-10 |
| D2 | 관성 0.5 (a, 6 rad/s), 관성 0.3 (b, 6 rad/s), 비틀림 스프링 3 (a − b), Double-Shoe Brake (b; 기본값), 토크 0.5 sin 3t (a), F = 20 + 15 sin 0.8t | 6 s | 0 | 4.9e-9 |
| D3 | 관성 0.3 (b, 10 rad/s), 관성 1 (f), Disc Friction Clutch (b − f; 기본값), 감쇠 0.5와 비틀림 스프링 2 (f − 기준), 토크 0.6 sin 2t (b), P = 10000 − 10000 cos 1.5t | 6 s | 3 | 4.4e-10 |
| D4 | 관성 0.2 (b), 관성 0.5 (f), Disc Friction Clutch (b − f; :annular 0.15/0.1, nS 2, A 0.002, d_f 0.9, μ_s 0.4, μ_k 0.3, b 0.01), 비틀림 스프링 5 (f − 기준), 토크 1 + 1.5 sin πt (b), P = 25000 | 5 s | 2 | 3.4e-9 |

- 출력: D1 [ω_a, θ_a], D2 [ω_a, ω_b], D3 [ω_b, ω_f], D4 [ω_b, ω_f] (운동 센서). fixture는 회로망 출력에서 이 행을 고른다 (시제품 `OUTPUT_ROWS`). 기록 101개.
- 시제품의 D3, D4는 디스크 클러치를 `LoadedContactRotationalFriction` (N_min = p_min nS A d_f)과 입력 앞의 `Gain(nS A d_f)`로 흉내 냈다. fixture는 `DiscFrictionClutch`를 쓰고 압력 원천이 회로망 입력에 바로 이어진다 (결과는 반올림 안에서 같다: 단위 테스트 5).
- 잠김 판정 (되맞춤 뒤 잠긴 토크와 한계의 최소 거리): D3 0.144, D4 1.56 [N·m].
- 기준해 (`reference.jl`): 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다. D3, D4는 032 기준해와 같은 사건·되맞춤·판정. D1의 F = 0 교차와 D3의 P = p_min 교차는 걸음 경계로 나눈다. 기록 간격당 800, 1600, 3200걸음의 두 단계 외삽 (두 단계 차이 ≤ 2.2e-13, D2).
- 파일: `benchmarks/data/brake_reference_<D1~D4>.csv`, `benchmarks/data/simscape_brake_<D1~D4>.csv`.
- 상대 오차: 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기)의 최대.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/drum_brakes.jl`: `BandBrake`, `DoubleShoeBrake` (위 식, 검사, docstring에 식). 두 블록이 공유하는 함수로 토크와 Jacobian을 쓴다. 내보낸다.
2. `friction_clutches.jl`: `DiscFrictionClutch` (위 식). 내보낸다.
3. CLI (`network_case.jl`), 값은 SI (각은 rad):
   - `band_brake`: `r_drum`, `phi_wrap`, `mu`, `mu_visc`, `w_thr`.
   - `double_shoe_brake`: `r_drum`, `r_act`, `r_pin`, `theta_pin`, `theta_0`, `theta_shoe`, `mu`, `mu_visc`, `w_thr`.
   - `disc_friction_clutch`: `geometry_model` ("radius", "annular"), `r_eff`, `d_o`, `d_i`, `nS`, `piston_area`, `d_f`, `pressure_min`, `mu_static`, `mu_coulomb`, `mu_visc`, `unidirectional` ("bidirectional" → false, "unidirectional" → true; Simscape `sdl.enum.directionality`), `initial_state_locked`.
4. 예제 `examples/system/brake.toml`: 모델 **D2** (블록 `sine_wave` 둘 → `physical_network`), method = "bdf", rtol 1e-8, atol 1e-11, t_end = 6, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (032와 같다): `bench_system_speed.jl` 이름 목록에 `brake`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl` (비선형 브레이크라 희소·조밀 차이가 반올림보다 크면 그 검사의 기존 허용치 안인지 확인한다. 안 되면 질문에 적는다).
5. 공용 파일 `benchmarks/brake_fixtures.jl`: D1~D4 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다. D3, D4의 `Gain` 블록은 없다), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차.
6. 속도 측정 `benchmarks/compare/brake_work_precision.jl`: 문제 D1~D4, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 4 × 67 = 268줄.
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"brake"`: MATLAB 함수 `simscape_brake_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/drum_brakes.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 인터페이스: `BandBrake()`, `DoubleShoeBrake()`는 포트 1개 (회전), 입력 1, 내부 미지수 0, 상태 0, 감시 함수 0, `is_linear` false. 기본 팔 L이 위 값과 상대 1e-14 안에서 같다. `DiscFrictionClutch()`는 `FrictionClutch`, 입력 1, 출력 0, 감시 함수 3, `resolves_after_reset` true.
2. 검사 오류 (경계값을 쓰지 않는다): Band r_drum = 0, φ = −1, μ = 0, b = −1, ω_thr = 0. Double-Shoe μ = 1 (λ = 1.127 → 자기 잠김 오류 문장), θ_s = 170π/180 (> π − θ_pin − θ_0 = 160°), θ_0 = −0.1, θ_pin = 3.5, r_act = 0. Disc nS = 0.5, A = 0, d_f = 1.5, d_f = 0, p_min = −1, `geometry = :disk`. CLI: `unidirectional = "oneway"`은 오류.
3. 정적 토크: 회로망 `ControlledAngularVelocitySource` (n − 기준, 입력 상수 ω), `TorqueSensor` (n − a), 브레이크 (a), 브레이크 입력 F 상수. 회로망 입력 순서는 원천, F다. t_end 0.1, n_steps 2. 센서 출력이 F⁺ L tanh(4ω/0.01) + 0.01 ω와 1e-12 안에서 같다 (부호 그대로): Band ω = 0.002, F = 5 → 1.5494869570968888. Band ω = 0.002, F = −2 → 2.0e-5. Double-Shoe ω = −0.003, F = 7 → −1.2401382288257581 (시제품 값).
4. D1~D4 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 D1 0, D2 0, D3 3, D4 2.
5. 디스크와 하중 접촉의 같음: D3을 `LoadedContactRotationalFriction(effective_radius_m=0.13, static 0.35, kinetic 0.3, threshold_force_N = 100 · 4 · 0.001)`과 압력 뒤 `Gain(4 · 0.001)`로 만든 회로망 (시제품 D3)과 fixture D3의 출력 차이 ≤ 1e-12 · max(1, 최대 크기), 사건 수 같음. 한 방향: 두 관성 (032 "두 관성 시험"과 같은 순서, J 1, 1, ω_F0 = 1, 토크 `Step(2.0, 1.0, -1.0; zero_crossing=true)`)에서 `DiscFrictionClutch(unidirectional=true)` (P = `Constant(10000.0)`)와 `FundamentalFrictionClutch(unidirectional=true)` (입력 = 같은 P에서 계산한 tK, tP, tM 상수)의 결과 차이 ≤ 1e-12, t = 3까지.
6. 희소·조밀 (`linear_solver=:sparse`와 `:dense`): D3, D4는 출력 차이 ≤ 1e-12 · max(1, 최대 크기)와 사건 수 같음. D1, D2는 ≤ 1e-7 · max(1, 최대 크기) (문제 기록 1.4, 시제품 D1 4e-8 절대).
7. CLI 예제 (D2)가 fixture D2 (BDF rtol 1e-8)와 `==`. 세 CLI 타입의 키가 API 부품과 같은 결과를 낸다 (D1, D2, D4).
8. 회귀: 032 CLUTCH와 031 IMPACT 벤치마크 줄이 032 병합 출력과 같다.

## 벤치마크 (`benchmarks/bench_brake.jl`, `run.jl`이 자동으로 찾는다)

줄 `BRAKE <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 4개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ D1 9e-9, D2 2e-8, D3 7e-9, D4 1e-8 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 D1 0, D2 0, D3 3, D4 2 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| D1 | 2e-5, 3e-7, 2e-8 | 2e-5, 3e-7, 6e-9 | 2e-5, 3e-7, 8e-9 |
| D2 | 2e-6, 2e-8, 2e-10 | 3e-5, 6e-7, 2e-8 | 3e-5, 6e-7, 2e-8 |
| D3 | 3e-5, 3e-7, 8e-9 | 2e-5, 4e-7, 7e-9 | 9e-6, 4e-7, 7e-9 |
| D4 | 2e-6, 2e-8, 2e-10 | 4e-5, 8e-7, 2e-8 | 3e-5, 8e-7, 2e-8 |

시제품 측정:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| D1 | 5.22e-6, 9.80e-8, 3.40e-9 | 5.52e-6, 9.85e-8, 1.87e-9 | 5.55e-6, 8.93e-8, 2.41e-9 |
| D2 | 3.99e-7, 3.57e-9, 3.81e-11 | 9.75e-6, 1.72e-7, 3.47e-9 | 8.57e-6, 1.69e-7, 3.43e-9 |
| D3 | 8.93e-6, 9.14e-8, 2.44e-9 | 4.88e-6, 1.07e-7, 2.15e-9 | 2.85e-6, 1.03e-7, 2.22e-9 |
| D4 | 5.64e-7, 5.60e-9, 5.88e-11 | 1.07e-5, 2.45e-7, 5.62e-9 | 9.74e-6, 2.41e-7, 5.58e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): D1 3.0e-9/1.4e-9/1.9e-9, D2 4.8e-9/4.2e-9/4.1e-9, D3 2.2e-9/1.9e-9/2.0e-9, D4 3.3e-9/2.4e-9/2.3e-9.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `brake_work_precision.jl`이 CSV를 쓴다 (268줄). 시제품 시험 실행 결과는 아래 "시험 속도 판정"에 적는다. 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 열 포트 (온도 의존 μ 표), 고장 (faults), 디스크 클러치의 속도·온도 의존 마찰 표: 하지 않는다.
- Cone Clutch (변속 연결), Disc Brake, Detent, Dog Clutch, Synchronizer: 다음 작업.
- F = 0의 꺾임 감시 함수: 두지 않는다 (1.5).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 브레이크를 모드 없는 매끄러운 법칙으로 | Simscape 소스가 tanh 법칙이고 잠김이 없다. 030 Friction과 같다 | 030 |
| 디스크 클러치를 032 핵심의 여섯 번째 블록으로 | 소스가 같은 핵심에 tK, tP, tM만 계산해 넘긴다 | 032 |
| D3에 스프링 | Simscape가 스프링 없는 D3을 풀지 못한다 (원인 미상) | 1.2, 032 1.8 |
| 브레이크의 희소·조밀 허용치 1e-7 | 비선형 Newton 반복이 풀이기마다 다른 점에서 멈춘다 | 1.4 |
| B1 한계는 측정의 3배 | 023~032와 같은 규칙 | 032 B1 |
