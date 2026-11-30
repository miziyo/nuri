# 029 — Simscape Foundation Slider-Crank, Free End 2개와 상태 의존 계수의 종속 상태 줄이기

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/019-dependent-states.md`(종속 상태 줄이기), `docs/tasks/021-mechanisms.md`(같은 형식의 기구 작업), `docs/problems/029-slider-crank.md`를 읽는다. 참고: `benchmarks/matlab/simscape_slider_crank.m`(Simscape 시험 모델 SC1, SC2), `benchmarks/matlab/simscape_slider_crank_timing.m`(Simscape 속도 측정), `prototypes/029-slider-crank/slider_crank_prototype.jl`(부품 `SliderCrankP`, `FreeEndP`, 줄이기 갱신 `refresh_reduction!`, 모델 `build()`, B1 측정), `prototypes/029-slider-crank/reference.jl`(BigFloat 기준해), `prototypes/029-slider-crank/nuri_wp.jl`(속도 시험). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 짧은 이름, 패키지 함수 덮어쓰기, 전역 사전). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~028의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation `Mechanisms`의 `Slider-Crank`를 회로망 부품 `SliderCrank`로 더한다.
2. `Rotational Free End`, `Translational Free End`를 회로망 부품으로 더한다.
3. 019의 종속 상태 줄이기를 넓힌다: 상태 미분식의 계수 ∂ẋ/∂z가 상태 x에 따라 바뀌는 부품(Slider-Crank)이 종속 상태에 끼어도 바르게 푼다 (크랭크에 관성을 단 흔한 연결).
4. 시험 모델 SC1, SC2를 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Slider-Crank 식 (Simscape R2026a 소스 `+foundation/+mechanical/+mechanisms/slider_crank.ssc`, 보호되지 않은 파일)

포트 (C, S) = (`MechanicalRotational`, `MechanicalTranslational`). 두 포트 모두 기준에 대한 한 포트다 (Simscape `t : C.t -> *`, `f : S.f -> *`).

| 양 | 식 |
|---|---|
| 기구학 비 | ratio(θ) = −r sinθ − r² sinθ cosθ / √(L² − r² sin²θ)  (= dx_slider/dθ [m/rad]) |
| 크랭크 | ω_C = ω,  dθ/dt = ω,  t = −ratio f + J dω/dt  (t: C에서 부품으로 들어가는 토크 [N·m]) |
| 내부 슬라이더 | v_int = ratio ω = dx_int/dt |
| 슬라이더 | v_S = v = dx/dt,  f = −b (v_int − v) − k (x_int − x)  (f: S에서 부품으로 들어가는 힘 [N]) |

- 상태 4개: θ [rad], ω [rad/s], x_int [m], x [m]. 처음 값: θ0, ω0 (매개변수), x_int = x = 0.
- 내부 미지수 1개: q = t (C에서 들어가는 토크). 잔차: C 흐름량 += q, S 흐름량 += f, 식 행 ω_C − ω = 0. 미분식: dθ/dt = ω, dω/dt = (q + ratio f)/J, dx_int/dt = ratio ω, dx/dt = v_S.
- 야코비안 ∂F/∂z: (C 행, q 열) = 1, (S 행, S 열) = b (f의 v_S 계수), (식 행, C 열) = 1. 상수다. 그래서 `is_linear`는 true다 (017b 정의: F = Jz + b(x,u,t), J 일정). f의 θ, ω, x_int, x 의존은 b(x)에 들어간다.
- Simscape 기본값: crank 0.1 m, rod 0.2 m, inertia 0.01 kg·m², k 1e6 N/m, b 1e3 N·s/m, θ0 π/2 (우선순위 High), ω0 0 (High). Simscape 검사: crank > 0, rod > crank, inertia > 0, k > 0, b > 0.
- rod > crank이면 √ 안이 늘 양수다 (L² − r² sin²θ ≥ L² − r² > 0).

### Free End (`+foundation/+mechanical/+rotational/free_end.ssc`, `+translational/free_end.ssc`)

포트 하나 (W 또는 V). 흐름량 식이 없다 (Simscape `w == W.w`는 기록용 변수일 뿐이다). Nuri 부품은 잔차, 상태, 내부 미지수, 출력이 모두 없다.

### 상태 의존 계수의 종속 상태 (문제 기록 029 1.1, 1.4)

- 019는 숨은 제약 Wᵀ b(x) = 0을 시간 미분한 행 Wᵀ(B_x ẋ + b_t) = 0으로 바꾼다. ẋ = D z + d(x,u,t)이므로 줄인 계수의 제약 행은 (Wᵀ B_x) D다. 019는 W, Wᵀ B_x, D를 모드마다 한 번 구한다 (019의 부품은 D가 일정했다).
- Slider-Crank는 D가 θ에 따라 바뀐다 (∂ω̇/∂q = 1/J, ∂ω̇/∂v_S = ratio(θ) b/J). 크랭크에 관성을 달면 ω_C = ω (Slider-Crank)와 ω_C = ω_J (관성)가 숨은 제약 ω − ω_J = 0을 만든다. 처음 θ의 D를 계속 쓰면 SC2가 기준해와 49% 달랐다.
- 해결: 부품 표시 `has_state_dependent_coefficients`가 참인 부품이 회로망에 있고 줄이기가 쓰이면, x가 바뀔 때마다 D만 현재 x에서 다시 구하고, 줄인 계수의 제약 행 (Wᵀ B_x) D를 다시 쓰고, 다시 분해한다. W, 남길 행, Wᵀ B_x는 모드 준비 때 값을 쓴다.
  - 가정: 숨은 제약 Wᵀ b(x)는 x에 대해 일차다 (그래서 Wᵀ B_x가 일정하다). 지금 부품의 숨은 제약은 모두 가로량 저장 행 (`evaluate_across_store!`, Slider-Crank의 ω_C − ω)이나 흐름량 저장 행에서 나와서 x에 대해 일차다. docstring에 이 가정을 적는다.
  - 상태 일관성 검사 (`check_state_constraints`)는 모드 준비 때만 한다 (019와 같다). x마다 검사하면 BDF의 차분 야코비안이 상태 하나만 흔들어 "inconsistent dependent states"로 멈춘다 (1.4).
- 시제품의 시간: 갱신을 처음부터 다시 준비하는 방식 (B_x도 다시 구함, 할당 있음)은 SC2 DOPRI5가 두 배 느렸다. D만 다시 구하고 할당 없이 쓰는 방식에서 아래 속도 시험을 했다.

### Simscape 모델 (`simscape_slider_crank.m`, 2026-11-30, ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다) | 시간 | 출력 | Simscape 대 기준해 |
|---|---|---|---|---|
| SC1 | 토크 원천 τ = 0.05 + 0.1 sin(2πt − π/6) [N·m] (t = 0에서 0) → 절점 c. 회전 감쇠기 0.01 N·m·s/rad (c − 기준). Slider-Crank (C = c, S = s; crank 0.1 m, rod 0.25 m, inertia 0.01 kg·m², k 1e4 N/m, b 100 N·s/m, θ0 π/2, ω0 0). s에 질량 0.5 kg, 직선 감쇠기 2 N·s/m (s − 기준) | 2 s | 4 | 1.0e-9 |
| SC2 | τ = 0.05 + 0.1 sin(2πt). SC1과 같은 감쇠기·Slider-Crank. c에 관성 0.02 kg·m² (종속 상태), Rotational Free End. s에 질량 0.3 kg, 직선 스프링 200 N/m (s − 기준), Translational Free End | 2 s | 4 | 2.5e-9 |

- 출력 4개: 회전 운동 센서 (c − 기준)의 [각속도, 각 (처음 0)], 직선 운동 센서 (s − 기준)의 [속도, 위치 (처음 0)].
- SC1의 토크가 t = 0에서 0인 이유: 처음 토크가 0이 아니면 Simscape 초기화가 보호 변수 x, x_int를 ±2.358e-5 m로 옮겨서 (우선순위 없음) 블록 설명과 다른 처음 상태에서 시작한다 (문제 기록 029 1.2).
- 기준해 (`reference.jl`): 손 미분식 (상태 θ, ω, x_int, x, v; SC2는 (J + 0.02) dω/dt)을 128비트 BigFloat 고정 간격 RK4 (기록 간격당 2000, 4000걸음)로 풀고 Richardson 외삽. 외삽과 h/2 해의 차이 4.3e-18.
- 파일: `benchmarks/data/slider_crank_reference_<이름>.csv`, `benchmarks/data/simscape_slider_crank_<이름>.csv` (열: t_s, w, angle, v, x).
- 상대 오차: 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기)의 최대 (028과 같다).

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/slider_crank.jl`: `SliderCrank <: Component`. 키워드 생성자, docstring에 식·단위·기본값·포트 순서·상태 순서. 내보낸다.

| 키워드 (기본값) | CLI 키 |
|---|---|
| `crank_radius_m` (0.1) | `crank` |
| `rod_length_m` (0.2) | `rod` |
| `crank_inertia_kg_m2` (0.01) | `inertia` |
| `slider_stiffness_N_m` (1e6) | `k` |
| `slider_damping_N_s_m` (1e3) | `b` |
| `initial_angle_rad` (π/2) | `theta` |
| `initial_velocity_rad_s` (0) | `w` |

   - 인터페이스: `port_domains` (C 회전, S 직선), `component_states` 4, `component_internals` 1, `initial_states` [θ0, ω0, 0, 0], `is_linear` true, `has_state_dependent_coefficients` true, `evaluate!`, `state_derivatives!`. 출력, 감시 함수 없음.
   - 검사 (`ArgumentError`, 영어 문장): 모든 값 유한, crank > 0, rod > crank, inertia > 0, k > 0, b > 0.
2. 새 파일 `packages/NuriNetwork/src/free_ends.jl`: `RotationalFreeEnd`, `TranslationalFreeEnd` (인자 없는 생성자, 포트 하나, 식 없음). 내보낸다.
3. 부품 표시 (`component_interface.jl`): `has_state_dependent_coefficients(component)`, 기본값 false. docstring: 참이면 미분식의 z 계수 ∂ẋ/∂z가 x에 따라 바뀐다. 내보낸다.
4. 종속 상태 줄이기의 갱신 (`dependent_states.jl`, `algebraic_solve.jl`, `network_block.jl`):
   - `NetworkBlock`에 회로망의 부품 중 하나라도 표시가 참인지 저장한다.
   - `DependentStateReduction`에 모드 준비 때 구한 Wᵀ B_x (지금 `reduced_coefficients!` 안에서 만드는 `constraint_states`)와 갱신용 버퍼를 둔다. 줄이기를 준비한 x를 작업 공간에 저장한다.
   - `solve_network!` (조밀): 줄이기가 있고, 표시가 참이고, 모드가 바뀌지 않았고, x가 준비한 x와 다르면, 갱신한다: D를 현재 x (z = 0)에서 019와 같은 단위 차분 (`derivative_partial!`)으로 구하고, 남길 행은 J에서, 제약 행은 Σ_s (Wᵀ B_x)[c, s] D[s, 열]로 다시 쓰고 (019 `reduced_coefficients!`와 같은 덧셈 순서), 다시 분해하고, x를 저장한다. 일관성 검사는 하지 않는다.
   - 갱신은 할당하지 않는다 (027b 2.9의 교훈). 단위 테스트 7.
   - 표시가 거짓인 회로망은 지금과 같은 순서로 계산한다 (기존 결과가 비트 단위로 같다). 비선형 회로망의 종속 상태 오류 (`dependent states in nonlinear networks are not supported`)와 입력 구동 종속 상태 오류는 그대로다.
   - 희소 경로 (`SparseNetworkWorkspace`)는 종속 상태에서 조밀 작업 공간으로 넘어가므로 같은 갱신을 쓴다.
5. CLI (`network_case.jl`): `slider_crank` (위 표의 키), `rotational_free_end`, `translational_free_end` (키 없음).
6. 예제 `examples/system/slider_crank.toml`: 모델 **SC2** (블록 `sine_wave` → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 2, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (025 1.7, 028과 같다): `benchmarks/bench_system_speed.jl`의 구조 검사 (새 예제 이름 목록에 `slider_crank`를 더해 `MersenneTwister(13)`, `initialize_rhs=true`), `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `packages/NuriNetwork/test/sparse_network.jl`.
7. 공용 파일 `benchmarks/slider_crank_fixtures.jl`: SC1, SC2 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다. 시제품 `SliderCrankP(0.1, 0.25, 0.01, 1e4, 100.0, π/2, 0.0)`은 `SliderCrank(; crank_radius_m=0.1, rod_length_m=0.25, crank_inertia_kg_m2=0.01, slider_stiffness_N_m=1e4, slider_damping_N_s_m=100, initial_angle_rad=π/2)`), 출력 행렬 (회로망 출력 4개), 기준·Simscape CSV 읽기, 상대 오차, 종속 수 (021의 `TracedNetwork` 방식).
8. 속도 측정 `benchmarks/compare/slider_crank_work_precision.jl`: 문제 SC1, SC2, 방법 dopri5·bdf·ndf. dopri5는 m = 4, 6, ..., 48, bdf·ndf는 m = 4, 6, ..., 46 (아래 결정 이유, 문제 기록 1.7). 나머지는 028과 같다 (CSV 2 × (23 + 22 + 22) = 134줄).
9. `alternating_timing.jl`의 `MEASUREMENTS`에 `"slider_crank"`: MATLAB 함수 `simscape_slider_crank_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/slider_crank.jl`, `runtests.jl`에 더한다)

1. 인터페이스: `SliderCrank()`의 `port_domains`는 (`MechanicalRotational`, `MechanicalTranslational`), 상태 4, 내부 미지수 1, 출력 0, 감시 함수 0, `initial_states`는 [π/2, 0, 0, 0], `SliderCrank(; initial_angle_rad=1.0, initial_velocity_rad_s=2.0)`은 [1.0, 2.0, 0, 0]. `is_linear` true, `has_state_dependent_coefficients` true. `Inertia()`와 `Mass()`의 표시는 false. `RotationalFreeEnd()`는 포트 (`MechanicalRotational`,), `TranslationalFreeEnd()`는 (`MechanicalTranslational`,), 둘 다 상태·내부 미지수·출력 0.
2. 검사 오류 (`ArgumentError`): `crank_radius_m=0`, `rod_length_m=0.1` (crank 0.1과 같음), `crank_inertia_kg_m2=0`, `slider_stiffness_N_m=0`, `slider_damping_N_s_m=-1`, `initial_angle_rad=NaN`. CLI에서 `rod = 0.05`이면 오류.
3. 정적 미분값 (`NuriSystem.derivatives!(dx, block, x, [0.08], 0.0)`, `block`은 fixture의 회로망 블록, 입력 τ = 0.08 N·m). 상대 1e-12 · max(1, |기댓값|) 안에서 같다. 기댓값은 손 식 (256비트 BigFloat)이다.

| 모델 | 상태 x (fixture 상태 순서) | 기댓값 |
|---|---|---|
| SC1 | [θ_센서 0, x_센서 0, θ 2, ω 1.5, x_int −0.03, x −0.0299, v_질량 0.4] | dθ = 1.5, dω = −383.3494859693808, dx_int = −0.11202117105235593, dx = 0.4, dv = −106.00423421047118 |
| SC2 | [0, 0, θ 2, ω 1.5, x_int −0.03, x −0.0299, ω_관성 1.5, v_질량 0.4, 스프링 변형 −0.0299] | dω = dω_관성 = −127.78316198979358, dx_int = −0.11202117105235593, dv = −154.07372368411865 |

   (ratio(2) = −0.07468078070157062, f = 52.202117105235594 N. SC2의 첫 호출은 이 x에서 줄이기를 준비한다: ω = ω_관성이라서 일관하다.)
4. SC2 (DOPRI5 rtol 1e-10, atol 1e-13): 기준해와 상대 오차 ≤ 2e-10 (B1), 종속 수 1, 모든 기록에서 |ω − ω_관성| ≤ 1e-12 (fixture의 상태 기록).
5. SC2의 `linear_solver=:sparse`와 `:dense` (DOPRI5 rtol 1e-10): 출력 차이 ≤ 1e-12 · max(1, 최대 크기) (시제품 1.9e-14).
6. 크랭크 속도 원천: `ControlledAngularVelocitySource` (c − 기준, 입력 상수 1) + `SliderCrank` (C = c) + 질량 0.5 kg (s)을 풀면 `ArgumentError` (`dependent states driven by inputs are not supported`).
7. 할당: SC2 회로망 블록에서 일관한 x로 한 번 부른 뒤, θ만 바꾼 x로 `NuriSystem.simulation_derivatives!`를 부르면 (갱신 경로) 할당이 0 바이트다 (022 `sparse_rhs_allocations`와 같은 방식).
8. CLI 예제 (SC2)가 fixture SC2와 `==`. 새 CLI 종류 세 개가 API 부품과 같은 결과를 낸다 (`slider_crank`의 키 7개 모두 포함).

## 벤치마크 (`benchmarks/bench_slider_crank.jl`, `run.jl`에 더한다)

줄 `SLIDER <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> dependent=<종속 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | SC1, SC2 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 1e-8 (시제품 최대 3.1e-9, SC2 BDF) |
| B3 종속 수 | SC1 0, SC2 1 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SC1 | 9e-6, 1e-7, 2e-9 | 9e-6, 2e-7, 4e-9 | 9e-6, 2e-7, 4e-9 |
| SC2 | 3e-6, 2e-8, 2e-10 | 2e-5, 4e-7, 1e-8 | 2e-5, 4e-7, 1e-8 |

시제품 측정:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SC1 | 2.90e-6, 3.23e-8, 4.66e-10 | 2.69e-6, 4.68e-8, 1.14e-9 | 2.71e-6, 4.22e-8, 1.14e-9 |
| SC2 | 9.10e-7, 5.17e-9, 5.39e-11 | 6.02e-6, 1.09e-7, 3.04e-9 | 5.04e-6, 1.09e-7, 3.04e-9 |

Simscape 차이 (rtol 1e-10): SC1 DOPRI5 1.0e-9, BDF 2.1e-9, NDF 2.1e-9; SC2 DOPRI5 2.5e-9, BDF 3.1e-9, NDF 3.1e-9.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `slider_crank_work_precision.jl`이 CSV를 쓴다 (134줄). 시제품 시험 실행 (2026-11-30)을 판정 함수로 시험 MATLAB CSV와 비교하니 6개 쌍 모두 판정 통과: 맞춘 점 13~15개, 시간 비 최대 0.32 (SC2 dopri5/ode45). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 크랭크의 속도 원천 (`ControlledAngularVelocitySource`를 C에 직접 연결): 입력 구동 종속 상태다 (입력의 미분이 필요하다, 025 1.1). 지금 오류 (`dependent states driven by inputs are not supported`)를 그대로 낸다 (단위 테스트 6).
- 숨은 제약이 x에 대해 비선형인 경우의 줄이기: 지금 부품에는 없다.
- Simscape 초기화가 우선순위 없는 보호 변수를 옮기는 동작 (1.2): 따라 하지 않는다. Nuri는 블록 설명의 처음 값 (x = x_int = 0)을 쓴다.
- 묶음 3 (마찰, 멈춤 벽, 클러치, 브레이크): 다음 작업.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 029에 줄이기 갱신을 넣음 | 크랭크에 관성을 다는 것이 Slider-Crank의 흔한 연결이다. 갱신 없이는 그 연결이 49% 틀린 답을 오류 없이 낸다 | 1.1, 025 1.1 |
| D만 갱신하고 Wᵀ B_x는 모드 준비 값 | 선형 부품의 ∂F/∂z는 일정하고 숨은 제약은 x에 대해 일차라서 바뀌는 것은 D뿐이다. 시제품에서 처음부터 다시 준비하는 방식보다 두 배 빠르고 결과가 같다 | 1.4 |
| 일관성 검사는 모드 준비 때만 | BDF의 차분 야코비안이 일부러 제약을 어기는 상태를 넣는다. 019와 같은 시점이다 | 1.4 |
| SC1의 토크가 t = 0에서 0 | Simscape가 처음 토크가 있으면 보호 변수를 옮겨 다른 초기값 문제를 푼다. 그러면 같은 블록·같은 매개변수 비교가 성립하지 않는다 | 1.2 |
| BigFloat 기준해 | 속도 비교가 scd 13 근처까지 가므로 배정밀도 풀이기 기준해 (1e-14 수준)로는 부족할 수 있다 | 1.5, 025 기준해 |
| bdf·ndf 격자는 m = 46까지 | rtol 1e-15 (m = 48)에서 SC2의 BDF·NDF가 실패 조건 (걸음 < 16 eps)에 닿지 않고 1e-10 s 수준의 걸음으로 가다가 약 20분 뒤에 실패한다 (결과 NaN). NaN 점은 판정에 쓰이지 않으므로 판정은 같고, 번갈아 측정 10회차가 약 7시간 줄어든다. dopri5의 m = 48은 끝까지 풀리고 판정 보간에 쓰이므로 그대로 둔다 | 1.7, 028 1.5 (rtol 1e-15 근처의 BDF 한계) |
| B1 한계는 측정의 3배 | 023~028과 같은 규칙 | 028 B1 |
