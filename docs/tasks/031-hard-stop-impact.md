# 031 — Simscape Foundation Hard Stop의 instantaneous impact 모델과 회로망의 충격량 상태 되맞춤

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/030-friction-hard-stop.md`(Hard Stop의 구간별 모델), `docs/tasks/019-dependent-states.md`(종속 상태 줄이기), `docs/problems/031-hard-stop-impact.md`를 읽는다. 참고: `benchmarks/matlab/simscape_impact.m`(Simscape 시험 모델 I1~I4), `benchmarks/matlab/simscape_impact_timing.m`(Simscape 속도 측정), `prototypes/031-impact/impact_prototype.jl`(부품 `ImpactStopP`, 되맞춤 `impulse_reset!`, `apply_event!` 덮어쓰기, 모델 `build()`, B1 측정), `prototypes/031-impact/reference.jl`(BigFloat 기준해), `prototypes/031-impact/nuri_wp.jl`(속도 시험). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 짧은 이름, 패키지 함수 덮어쓰기와 `invoke`, 삼항 연산자 사슬, `isa`로 고른 관성 부품). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~030의 규칙은 그대로 둔다.

## 목표

1. `TranslationalHardStop`, `RotationalHardStop`에 네 번째 모델 instantaneous impact (Simscape `modechart`)를 더한다.
2. 회로망 부품이 사건 순간에 포트 사이의 상대 속도를 바꾸도록 요청하면, 회로망이 충격량을 관성들에 나누어 상태를 되맞춘다 (충격량 상태 되맞춤).
3. 시험 모델 I1~I4를 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Simscape mode chart (R2026a `hardstop.ssc`의 `model == modechart`)

상대 위치 x = R − C (상태, 처음 값 x0, x_l ≤ x0 ≤ x_u), 상대 속도 v = e_R − e_C, 흐름 f (R → C). 매개변수: 반발 계수 e (0 ≤ e ≤ 1, 기본 0.7), 정지 속도 v_tol (≥ 0, 기본 0.001 m/s, 회전 0.1 rad/s), 떨어짐 힘 f_tol (≥ 0, 기본 0.001 N, 회전 0.001 N·m).

| Simscape 모드 | 식 | 전환 |
|---|---|---|
| FREE | f = 0 | gap_upper < 0 (x > x_u)이고 v > v_tol → IMPACT → FREE. 0 < v < v_tol → CONTACT_UPPER. 아래도 같다 (v < −v_tol → IMPACT, −v_tol < v < 0 → CONTACT_LOWER) |
| IMPACT (순간) | v = −e v⁻ | 바로 FREE |
| CONTACT_UPPER | v = 0 (f는 제약 힘) | f < −f_tol → RELEASE_UPPER → FREE |
| RELEASE_UPPER (순간) | v = −v_tol | 바로 FREE |
| CONTACT_LOWER, RELEASE_LOWER | v = 0; f > f_tol → v = +v_tol | |

- 순간 모드에서 Simscape는 연결된 관성의 속도를 충격량으로 바꾼다. 시험 모델 I4 (두 질량 사이의 Hard Stop)에서 m_a v_a + m_b v_b가 충돌 전후로 보존된다 (문제 기록 031 1.2).

### Nuri의 충돌 Hard Stop (`model = :impact`)

- 내부 미지수 1개: q = f (R → C 흐름). 잔차: R 흐름량 += q, C 흐름량 −= q. 식 행은 모드마다 다르다. 모드마다 J가 일정하므로 `is_linear`는 true다.

| Nuri 모드 | 식 행 | 감시 함수 (방향 모두 +1) |
|---|---|---|
| 0 자유 | q = 0 | g₁ = x − x_u, g₂ = x_l − x |
| 1 위 접촉 | e_R − e_C = 0 | g₁ = −q − f_tol, g₂ = −1 |
| −1 아래 접촉 | e_R − e_C = 0 | g₁ = q − f_tol, g₂ = −1 |
| 2 충격량 시험 | q − 1 = 0 (되맞춤 계산에서만 잠깐 쓴다) | 쓰지 않음 |

- 상태 미분 dx/dt = e_R − e_C. 처음 모드 0. x0가 [x_l, x_u] 밖이면 `ArgumentError`.
- `next_mode`는 모드를 바꾸지 않는다 (반환값 = 현재 모드). 모드 맞추기 경로 (`settle_one_mode!`)는 상태를 보지 못하고 상태를 바꾸지 않으므로 충돌 부품의 모드를 바꾸면 안 된다 (1.5). 모드 전환은 아래 `velocity_reset`과 `apply_event!`에서만 한다. NuriSystem은 동시 사건도 사건마다 `apply_event!`를 부른다 (`simulate_events.jl`의 `affect!`).
- 사건 처리 (`velocity_reset`이 돌려주는 값):

| 지금 모드와 감시 함수 | 조건 (사건 시각의 v) | 새 모드 | 목표 상대 속도 | 상대 위치 맞춤 |
|---|---|---|---|---|
| 0, g₁ | v > v_tol | 0 | −e v | x_u |
| 0, g₁ | 그 밖 | 1 | 0 | x_u |
| 0, g₂ | v < −v_tol | 0 | −e v | x_l |
| 0, g₂ | 그 밖 | −1 | 0 | x_l |
| 1, g₁ | — | 0 | −v_tol | 맞추지 않음 |
| −1, g₁ | — | 0 | +v_tol | 맞추지 않음 |

- 상대 위치 맞춤: 사건 위치 찾기가 경계를 조금 넘은 x를 주므로, 자기 상태 x를 경계값으로 바꾼다. 그래야 충돌 뒤 같은 사건이 다시 잡히지 않는다 (시제품, 기준해와 같다). Simscape와의 차이는 사건 위치 찾기 오차 크기다.

### 충격량 상태 되맞춤 (1.5)

`NetworkBlock.apply_event!`에서 부품이 목표 상대 속도 v*를 요청하면:

1. 지금 x, u, t에서 회로망을 풀어 사건 직전의 상대 속도 v⁻를 얻는다 (자유 모드 0으로 놓고 푼다).
2. 자유 모드에서 상태 미분 ẋ_free, 충격량 시험 모드 (2)에서 ẋ_probe를 구한다 (`simulation_derivatives!` 경로, 종속 상태 줄이기 포함). S = ẋ_probe − ẋ_free는 포트 사이에 단위 충격량을 주었을 때의 상태 변화다.
3. 운동량 상태 밖의 상태가 S에 반응하면 (|S_s| > 1e-12 · max|S|) `ArgumentError("impact impulse would change non-inertial states")`. 운동량 상태는 새 부품 함수 `momentum_states(component)` (부품 안의 상태 번호 튜플, 기본 ())로 정한다: `Mass`, `Inertia`, `TranslationalInerter`, `RotationalInerter`는 (1,), `SliderCrank`는 (2,) (ω).
4. 자유 모드에서 x + S의 상대 속도 v₁을 구한다. 기울기 a = v₁ − v⁻가 0이면 `ArgumentError("hard stop impact needs inertia at its ports")`. P = (v* − v⁻)/a, x ← x + P S.
5. 상대 위치 맞춤이 있으면 부품의 상태를 그 값으로 바꾼다 (3·4번 전에 한다: 상대 위치는 S에 반응하지 않는다).
6. 부품 모드를 새 모드로 바꾸고 `frozen`을 표시하고 캐시를 지운다 (지금 `apply_event!`와 같다).

- S는 회로망 식에서 나오므로 기어 (I3)처럼 단단히 묶인 관성에도 맞게 나뉜다. 두 질량 사이 (I4)에서는 Δv_a = P/m_a, Δv_b = −P/m_b라서 운동량이 보존된다.
- 접촉 모드로 들어간 뒤 첫 풀이에서 019의 줄이기가 모드를 준비하고 일관성을 검사한다 (되맞춤으로 v = 0이 반올림 안에서 맞는다). I3은 접촉과 기어의 숨은 제약 두 개를 함께 갖는다.
- 희소 작업 공간 (`SparseNetworkWorkspace`)도 같은 함수 경로 (`solve_network!`, `simulation_derivatives!`, `modes`)로 되맞춘다.
- 새 부품 함수: `velocity_reset(component, mode, guard, view, point)` (기본 `nothing`: 지금처럼 `next_mode`를 쓴다. 충돌 Hard Stop은 (새 모드, 목표 상대 속도, 맞춤 위치 또는 `nothing`)), `reset_free_mode(component)` (0), `reset_probe_mode(component)` (2), `momentum_states(component)`. 내보낸다. docstring에 위 식을 적는다.

### Simscape 모델 (`simscape_impact.m`, 2026-11-30, ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서도 같다) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| I1 | 질량 1 kg (a), 직선 충돌 Hard Stop (a − 기준; ±0.1 m, e 0.7, v_tol 0.001, f_tol 0.001), 힘 2 cos(πt/8) N | 6 s | 22 | 3.5e-8 |
| I2 | 질량 1 kg (a, 1 m/s), 질량 0.5 kg (b), 충돌 Hard Stop (a − 기준; e 0.5), 스프링 100 N/m (a − b) | 3 s | 7 | 7.4e-8 |
| I3 | 관성 0.01 (a, 2 rad/s), 관성 0.02 (c, 1 rad/s), 회전 충돌 Hard Stop (a − 기준; ±0.1 rad, e 0.5, ω_tol 0.1, τ_tol 0.001), 기어 상자 (S = a, O = c, ratio 2), 토크 −0.01 + 0.005 sin(2πt) N·m (a) | 7 s | 7 | 1.4e-8 |
| I4 | 질량 1 kg (a, 1 m/s), 질량 2 kg (b), 충돌 Hard Stop (R = a, C = b; e 0.6), 스프링 20 N/m (b − 기준) | 3 s | 5 | 9.3e-9 |

- 출력: I1 [v, x] (센서 a), I2 [v_a, x_a, v_b], I3 [ω_a, θ_a, ω_c], I4 [v_a, v_b, x_a − x_b] (운동 센서, 처음 0). fixture는 회로망 출력에서 이 행을 고른다 (시제품 `OUTPUT_ROWS`). 기록 101개.
- I1: 연속 충돌 뒤 약 2 s에 위 벽 접촉, (8/π) acos(−0.0005) = 4.001273239597787 s에 떨어짐 (힘 < −f_tol), 아래 벽 충돌. I3: 튀다가 아래 벽 접촉에 머문다.
- 도착 속도와 v_tol의 최소 상대 거리 I1 7.1%, I3 9.8%: 충돌·접촉 판정이 풀이기마다 바뀌지 않는다 (1.4).
- 기준해 (`reference.jl`): 손 미분식을 128비트 BigFloat 고정 간격 RK4로 풀고 사건은 이분법, 사건마다 위 표의 되맞춤 (충격량 P를 모델의 관성에 나눔). 간격 h, h/2, h/4 (기록 간격당 2000, 4000, 8000걸음)의 두 단계 외삽. 1000과 2000의 차이 0 (I3 1.9e-41).
- 파일: `benchmarks/data/impact_reference_<이름>.csv`, `benchmarks/data/simscape_impact_<이름>.csv`.
- 상대 오차: 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기)의 최대.

## 구현할 것

1. `hard_stops.jl`: `model = :impact` (CLI `"modechart"`). 새 키워드: `restitution` (0.7), `velocity_tolerance_m_s` (0.001) / 회전 `velocity_tolerance_rad_s` (0.1), `force_tolerance_N` (0.001) / 회전 `torque_tolerance_N_m` (0.001). CLI 키: `coeff_rest`, `v_tol`, `f_tol` (직선), `coeff_rest`, `w_tol`, `trq_tol` (회전). 충돌 모델의 `component_internals`는 1, 나머지 모델은 지금처럼 0. 감시 함수 2개 (방향 (1, 1)). 검사: 0 ≤ e ≤ 1, v_tol ≥ 0, f_tol ≥ 0, x_l ≤ x0 ≤ x_u (충돌 모델), 유한. 030의 세 모델은 바꾸지 않는다 (기존 결과가 비트 단위로 같다).
2. 새 부품 함수 (`component_interface.jl`): `velocity_reset`, `reset_free_mode`, `reset_probe_mode`, `momentum_states`. 기존 부품의 `momentum_states`: `Mass`, `Inertia`, `TranslationalInerter`, `RotationalInerter` (1,), `SliderCrank` (2,).
3. 새 파일 `packages/NuriNetwork/src/impulse_reset.jl`: 위 "충격량 상태 되맞춤" 1~6. `network_block.jl`의 `apply_event!`는 `velocity_reset`이 `nothing`이 아니면 이 경로를, 아니면 지금 경로를 쓴다.
4. 예제 `examples/system/hard_stop_impact.toml`: 모델 **I1** (블록 `sine_wave` → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 6, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (030과 같다): `bench_system_speed.jl` 이름 목록에 `hard_stop_impact` (`MersenneTwister(13)`, `initialize_rhs=true`), `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (사건 없이 푼다: 자유 모드로 벽을 지나도 식이 정의된다), `sparse_network.jl` (희소 경로의 되맞춤을 시험한다).
5. 공용 파일 `benchmarks/impact_fixtures.jl`: I1~I4 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차.
6. 속도 측정 `benchmarks/compare/impact_work_precision.jl`: 문제 4개, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (030과 같은 격자). CSV 4 × 67 = 268줄.
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"impact"`: MATLAB 함수 `simscape_impact_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/hard_stop_impact.jl`, `runtests.jl`에 더한다)

1. 인터페이스: 충돌 모델의 내부 미지수 1, 감시 함수 2, 방향 (1, 1), `is_linear` true, `initial_mode` 0, `next_mode`는 모든 (모드, 감시 함수)에서 모드 그대로, `reset_free_mode` 0, `reset_probe_mode` 2. `momentum_states`: `Mass()` (1,), `Inertia()` (1,), `SliderCrank()` (2,), `TranslationalSpring()` (). 030 모델 (smooth)의 내부 미지수는 0 그대로.
2. 검사 오류: e = 1.5, e = −0.1, v_tol = −1, f_tol = −1, x0 = 0.2 (경계 밖). CLI `model = "modechart"`는 받고 `coeff_rest = 2`는 오류.
3. 두 질량 닫힌 해 (스프링 없음, DOPRI5 rtol 1e-10, atol 1e-13, t_end 0.2, n_steps 2): `TranslationalMotionSensor` (a − 기준), 같은 센서 (b − 기준), `Mass(1, v 1)` (a), `Mass(2)` (b), 충돌 Hard Stop (R = a, C = b; ±0.1, e 0.6). 사건 1개, 시각 0.1 s (차이 ≤ 1e-12 s). t = 0.2에서 v_a = 1 − 1.6/1.5 = −1/15, v_b = 0.8/1.5 (차이 ≤ 1e-12). 시제품: 시각 0.10000000000000006, v_a −0.06666666666666665, v_b 0.5333333333333333.
4. I1 (DOPRI5 rtol 1e-10): 떨어짐 사건 시각 (3.9 s 뒤의 첫 사건)과 (8/π) acos(−0.0005)의 차이 ≤ 1e-9 s (시제품 2e-15 s). 접촉 중 기록 (t = 2.4~3.9 s)의 속도는 0, 위치는 0.1 (차이 ≤ 1e-12).
5. I3 (DOPRI5 rtol 1e-10): t = 7의 ω_a, ω_c가 0, θ_a가 −0.1 (차이 ≤ 1e-12). 사건 7개.
6. 오류 경우 (DOPRI5 기본값, t_end 1): (가) `ControlledVelocitySource` (a − 기준, 입력 상수 1) + 충돌 Hard Stop (a − 기준) → 첫 사건에서 `ArgumentError` (inertia at its ports). (나) 충돌 Hard Stop (a − 기준), `TranslationalDamper(10)` (a − b), `Mass(1, v 1)` (b) → `ArgumentError` (non-inertial states). 시제품이 같은 오류를 낸다.
7. 사건 경로: I1을 BDF·NDF (rtol 1e-10), 고정 간격 `RK4()` (n_steps 6000, 100칸마다 고른 기록)로 풀면 사건 22개, 기준해 상대 오차는 BDF·NDF B1 한계 안, RK4 ≤ 3e-13 (시제품 7.9e-14). I1의 `linear_solver=:sparse`와 `:dense` (DOPRI5 rtol 1e-10): 출력 차이 ≤ 1e-12 · max(1, 최대 크기), 사건 수 같음.
8. CLI 예제 (I1)가 fixture I1과 `==`. `translational_hard_stop`과 `rotational_hard_stop`의 충돌 모델 키 (`coeff_rest`, `v_tol`/`w_tol`, `f_tol`/`trq_tol`)가 API 부품과 같은 결과를 낸다.

## 벤치마크 (`benchmarks/bench_impact.jl`, `run.jl`에 더한다)

줄 `IMPACT <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 4개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ I1 2e-7, I2 2e-6, I3 1e-7, I4 4e-8 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 I1 22, I2 7, I3 7, I4 5 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| I1 | 7e-7, 2e-8, 6e-10 | 5e-4, 5e-6, 6e-8 | 3e-4, 6e-6, 6e-8 |
| I2 | 9e-4, 2e-5, 1e-7 | 5e-3, 2e-4, 2e-6 | 4e-3, 2e-4, 2e-6 |
| I3 | 8e-6, 2e-7, 4e-10 | 2e-4, 4e-6, 5e-8 | 2e-4, 3e-6, 5e-8 |
| I4 | 4e-6, 7e-8, 8e-10 | 9e-5, 8e-7, 7e-8 | 3e-4, 3e-6, 7e-8 |

시제품 측정:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| I1 | 2.25e-7, 4.45e-9, 1.83e-10 | 1.37e-4, 1.57e-6, 1.96e-8 | 7.60e-5, 1.74e-6, 1.93e-8 |
| I2 | 2.90e-4, 3.90e-6, 3.02e-8 | 1.54e-3, 3.42e-5, 6.25e-7 | 1.28e-3, 3.38e-5, 6.32e-7 |
| I3 | 2.66e-6, 6.66e-8, 1.04e-10 | 3.92e-5, 1.23e-6, 1.62e-8 | 4.93e-5, 9.21e-7, 1.45e-8 |
| I4 | 1.04e-6, 2.33e-8, 2.50e-10 | 2.78e-5, 2.66e-7, 2.09e-8 | 7.29e-5, 9.62e-7, 2.01e-8 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): I1 3.5e-8/5.5e-8/1.6e-8, I2 7.0e-8/6.1e-7/6.2e-7, I3 1.4e-8/3.0e-8/2.9e-8, I4 9.0e-9/1.2e-8/1.2e-8.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `impact_work_precision.jl`이 CSV를 쓴다 (268줄). 시제품 시험 실행 (2026-11-30)을 판정 함수로 시험 MATLAB CSV와 비교하니 12개 쌍 모두 판정 통과: 맞춘 점 13~15개, 시간 비 최대 0.18 (I2 dopri5/ode45). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

030의 `packages/NuriNetwork/test/friction_stop.jl` 단위 테스트 2 (102~105행)만 바꾼다 (문제 기록 031 1.7):
- CLI `model = "modechart"`를 오류로 단언하는 검사를 뺀다 (031에서 받는 값이 되었다. 받는 검사는 031 단위 테스트 2·8이 한다).
- `"rigid"`의 오류 검사는 남기고, 오류 문장의 받는 모델 목록을 `smooth, fullundamped, fulldamped, modechart`로 고친다.
- API의 `model=:modechart` 오류 검사 (90행, 96행)는 그대로 둔다: Nuri 기호는 `:impact`이고 `:modechart`는 여전히 받지 않는다.

## 범위 밖

- 관성이 없는 포트 (감쇠기나 스프링만 연결)와 속도 원천에 직접 연결한 포트의 충돌: 오류를 낸다 (단위 테스트 6).
- 충격량이 비선형 부품 (마찰, 다이오드)을 지나는 경우: S는 자유 모드에서의 선형화다. 질량이 있는 절점에서는 마찰이 S에 끼지 않는다. 관성 없는 절점의 비선형 부품은 위 오류로 막힌다.
- Simscape의 에너지 기록 변수 (mom_from_impacts 등): 출력하지 않는다.
- Driveline 클러치·브레이크 (같은 되맞춤 기능을 쓴다): 다음 작업.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 되맞춤을 회로망의 충격량 시험 (S)으로 | 회로망 식만으로 관성 분배를 정하므로 기어·두 질량·단단한 연결에 모두 맞는다. 부품별 특수 규칙이 필요 없다 | 1.2, 1.5 |
| 모드 전환을 `apply_event!`에서만 | 모드 맞추기 경로는 상태를 바꾸지 못하고 `next_mode`는 상태를 보지 못한다 | 1.5 |
| 운동량 상태 밖이 반응하면 오류 | 관성 없는 절점의 충격량은 Simscape와 같은 결과를 보장할 근거가 없다. 조용히 다른 답을 내지 않는다 | 029 단위 테스트 6 (속도 원천 오류) |
| 상대 위치를 경계에 맞춤 | 사건 위치 찾기가 경계를 조금 넘긴 상태에서 충돌 뒤 같은 사건이 다시 잡히는 것을 막는다 | 기준해와 시제품 |
| I3·I4에 시간에 따라 바뀌는 힘 | 다항식 궤적은 모든 풀이기가 정확해 속도 비교의 맞춘 점이 생기지 않는다 | 1.4 |
| B1 한계는 측정의 3배 | 023~030과 같은 규칙 | 030 B1 |
