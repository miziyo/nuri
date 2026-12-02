# 036 — Simscape Driveline Disc Brake

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/033-brakes-disc-clutch.md`(한 포트 브레이크 `BandBrake`, `DoubleShoeBrake`), `docs/tasks/030-friction-hard-stop.md`(Stribeck 마찰 `RotationalFriction`)를 읽는다. 참고: `prototypes/036-disc-brake/notes.md`(문서와 검은 상자 시험 결과), `prototypes/036-disc-brake/disc_prototype.jl`(부품 `DiscBrakeP`, 모델 `build()`), `prototypes/036-disc-brake/reference.jl`(BigFloat 기준해), `prototypes/036-disc-brake/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_disc_brake.m`(Simscape 시험 모델 R1, R2), `benchmarks/matlab/simscape_disc_brake_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 삼항 연산자, 짧은 이름). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~035의 규칙은 그대로 둔다.

## 목표

1. Disc Brake를 한 포트 회로망 부품으로 더한다 (Simscape 소스 암호화, 법칙은 검은 상자 시험으로 정함).
2. 시험 모델 R1, R2를 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Disc Brake (R2026a `disc_brake.sscp` 암호화, 문서 `sdl/ref/discbrake.html`, 열 포트와 고장 없는 경우)

- 포트 S 하나 (회전), 입력 P [Pa] (실린더 압력. Simscape 문서의 단위는 bar이지만 신호 단위는 Simscape가 바꾼다. Nuri 입력은 SI). 흐름 τ [N·m]가 S에서 부품으로 들어간다 (축에는 −τ). 033 브레이크와 같은 부호다.
- 법칙 (검은 상자 시험, `notes.md`. Simscape Rotational Friction과 Nuri 030 `RotationalFriction`의 Stribeck 식과 같다):
  - τ = k_v ω + √(2e) (T_brk − T_C) r exp(−r²) + T_C tanh(ω/ω_C)
  - r = ω/ω_St, ω_St = √2 ω_brk [rad/s], ω_C = ω_brk/10 [rad/s]
  - T_brk = μ_s P⁺ A R_m N, T_C = μ_k P⁺ A R_m N [N·m], A = π D_b²/4 [m²], P⁺ = P (P > 0), 0 (P ≤ 0)
  - ω = S의 각속도 [rad/s]. 점성 항 k_v ω는 P와 관계없이 있다 (R2에서 P < 0 구간으로 확인).
- 모드, 내부 미지수, 상태, 감시 함수가 없다. `is_linear`는 false다. Jacobian ∂τ/∂ω = k_v + (√(2e)(T_brk − T_C)/ω_St)(1 − 2r²) exp(−r²) + (T_C/ω_C)(1 − tanh²(ω/ω_C)).
- P = 0의 꺾임은 감시 함수를 두지 않는다 (033 문제 기록 1.5와 같다).
- 검은 상자 시험 (각속도 원천으로 ω를 −1 → 1 rad/s로 바꾸며 토크를 잼, 2001점): 기본값 P = 10 bar에서 식과의 최대 차이 5.3e-14, P = 3 bar 7.1e-15, P = −5 bar 토크 0, 기본값이 아닌 값 (아래 R2와 같은 값) 4.3e-13.
- 매개변수 (Simscape 기본값): `mean_radius_m` R_m (0.15), `bore_diameter_m` D_b (0.01), `pad_count` N (2), `static_coefficient` μ_s (0.9), `kinetic_coefficient` μ_k (0.7), `breakaway_velocity_rad_s` ω_brk (0.1), `viscous_N_m_s_rad` k_v (0).
- 검사: R_m > 0, D_b > 0, N은 1 이상의 정수 (정수가 아니면 오류), μ_k > 0, μ_s > μ_k, ω_brk > 0, k_v ≥ 0, 모두 유한. 어기면 `ArgumentError`.
- 기본값의 A R_m N = 2.3561944901923446e-5 m³ (시제품 Float64).

### 시험 모델 (`simscape_disc_brake.m`, `disc_prototype.jl`, 2026-12-02, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서도 같다) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| R1 | 관성 0.2 (a, 8 rad/s), Disc Brake (a; 기본값), 토크 1 + 0.8 sin 2t (a), P = 2e5 + 4e5 sin 1.2t Pa (3.054 s, 4.800 s에 0을 지난다) | 6 s | 0 | 4.2e-10 |
| R2 | 관성 0.5 (a, 6 rad/s), 관성 0.3 (b, 6 rad/s), 비틀림 스프링 3 (a − b), Disc Brake (b; R_m 0.12, D_b 0.015, N 4, μ_s 0.5, μ_k 0.4, ω_brk 0.25, k_v 0.3), 토크 0.5 sin 3t (a), P = 0.5e5 + 2e5 sin 0.8t Pa (4.243 s에 0을 지난다) | 6 s | 0 | 5.5e-9 |

- 출력: R1 [ω_a, θ_a], R2 [ω_a, ω_b] (운동 센서). fixture는 회로망 출력에서 이 행을 고른다 (시제품 `OUTPUT_ROWS`). 기록 101개. 회로망 입력 순서는 P, τ.
- 기준해 (`reference.jl`): 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다. P = 0 교차는 걸음 경계로 나눈다. 기록 간격당 800, 1600, 3200걸음의 두 단계 외삽 (두 단계 차이 R1 9.3e-17, R2 5.4e-18).
- 파일: `benchmarks/data/disc_brake_reference_<R1, R2>.csv`, `benchmarks/data/simscape_disc_brake_<R1, R2>.csv`.
- R1은 축이 거의 멈추는 구간이 있어 강성이 크다 (ω ≈ 0에서 ∂τ/∂ω ≈ 1000, 고유값 약 −5000 1/s).

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/disc_brake.jl`: `DiscBrake` (위 식, 검사, docstring에 식과 단위). Stribeck 계산은 이 파일 안의 도우미 함수로 쓴다. `friction.jl`은 바꾸지 않는다 (기존 결과 비트 불변). 내보낸다.
2. CLI (`network_case.jl`) 타입 `disc_brake`, 값은 SI: `r_mean`, `bore`, `n_pads`, `mu_static`, `mu_coulomb`, `brkwy_vel`, `visc_coef`.
3. 예제 `examples/system/disc_brake.toml`: 모델 **R2** (블록 `sine_wave` 둘 → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 6, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록에 `disc_brake`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (시제품 R2 차이 0), `sparse_network.jl` (시제품 R2 DOPRI5 1e-8 상대 2.3e-14). R1은 비선형 Newton 때문에 희소·조밀 차이가 커서 (5.3e-7) 예제로 쓰지 않는다.
4. 공용 파일 `benchmarks/disc_brake_fixtures.jl`: R1, R2 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차.
5. 속도 측정 `benchmarks/compare/disc_brake_work_precision.jl`: 문제 R1, R2, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 2 × 67 = 134줄. 세 방법 모두 `auto_scale_absolute_tolerance=true` (아래 "시험 속도 판정").
6. `alternating_timing.jl`의 `MEASUREMENTS`에 `"disc_brake"`: MATLAB 함수 `simscape_disc_brake_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/disc_brake.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 인터페이스: `DiscBrake()`는 포트 1개 (회전), 입력 1, 내부 미지수 0, 상태 0, 감시 함수 0, `is_linear` false. 기본 A R_m N이 위 값과 상대 1e-14 안에서 같다 (필드 이름은 구현이 정한다).
2. 검사 오류 (경계값을 쓰지 않는다): R_m = 0, D_b = −0.01, N = 0, N = 2.5, μ_k = 0, μ_s = 0.6 (< μ_k = 0.7), ω_brk = 0, k_v = −1. CLI: `n_pads = 1.5`는 오류.
3. 정적 토크: 회로망 `ControlledAngularVelocitySource` (n − 기준, 입력 상수 ω), `TorqueSensor` (n − a), 브레이크 (a), 브레이크 입력 P 상수 (033 단위 테스트 3과 같은 배치. 회로망 입력 순서는 원천, P). t_end 0.1, n_steps 2. 센서 출력이 시제품 값과 1e-12 · max(1, |값|) 안에서 같다 (부호 그대로):
   - 기본값, ω = 0.05, P = 1e6 → 19.920106658833546.
   - R2의 브레이크 매개변수, ω = −0.3, P = 1e6 → −42.18784705475911.
   - 기본값과 k_v = 0.3, ω = 0.2, P = −2e5 → 0.06 (점성 항만).
4. R1, R2 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 0.
5. 030 마찰과의 같음: R2의 브레이크를 `RotationalFriction(breakaway_torque_N_m = μ_s P A R_m N, coulomb_torque_N_m = μ_k P A R_m N, breakaway_velocity_rad_s = 0.25, viscous_coefficient_N_m_s_rad = 0.3)` (b − 기준)과 상수 P = 2e5로 바꾼 두 모델의 출력 차이 ≤ 1e-10 · max(1, 최대 크기), t = 3까지. (시제품 측정 0.0, 최대 크기 6.9. 구현의 곱셈 순서가 달라도 반올림 수준이어야 한다. 넘으면 측정값을 질문에 적는다.)
6. 희소·조밀 (`linear_solver=:sparse`와 `:dense`): R2는 출력 차이 ≤ 1e-11 · max(1, 최대 크기) (시제품 1.2e-12 절대). R1은 ≤ 1e-6 · max(1, 최대 크기) (시제품 9.0e-8 절대, 최대 크기 21. 비선형 Newton, 033 문제 기록 1.4).
7. CLI 예제 (R2)가 fixture R2 (DOPRI5 rtol 1e-8, atol 1e-11)와 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (R1, R2).

## 벤치마크 (`benchmarks/bench_disc_brake.jl`, `run.jl`이 자동으로 찾는다)

줄 `DISC_BRAKE <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 2개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ R1 7e-9, R2 2e-8 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 R1 0, R2 0 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| R1 | 2e-4, 8e-7, 7e-9 | 9e-6, 2e-7, 5e-9 | 2e-5, 3e-7, 7e-9 |
| R2 | 6e-6, 9e-8, 2e-9 | 2e-5, 4e-7, 9e-9 | 2e-5, 4e-7, 1e-8 |

시제품 측정 (자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| R1 | 5.01e-5, 2.43e-7, 2.08e-9 | 2.77e-6, 5.44e-8, 1.45e-9 | 3.50e-6, 7.89e-8, 2.15e-9 |
| R2 | 1.74e-6, 2.82e-8, 6.09e-10 | 5.23e-6, 1.31e-7, 2.89e-9 | 6.05e-6, 1.22e-7, 3.01e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): R1 2.1e-9/1.2e-9/1.9e-9, R2 5.5e-9/5.8e-9/5.8e-9.

## 시험 속도 판정 (검수 에이전트, 2026-12-02, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비). Nuri는 시제품 (`nuri_wp.jl`, `NURI_AUTO` 0과 1), MATLAB은 `simscape_disc_brake_timing.m`이다.

| 모델 | 쌍 | 고정 atol 중앙/최대 | 자동 atol 중앙/최대 |
|---|---|---|---|
| R1 | dopri5/ode45 | 0.62 / **1.74** | 0.22 / 0.56 |
| R1 | bdf/ode15s, ndf/ode15s | 0.060~0.063 / 0.15 | 0.036~0.039 / 0.066 |
| R2 | dopri5/ode45 | 0.29 / 0.70 | 0.19 / 0.39 |
| R2 | bdf/ode15s, ndf/ode15s | 0.084~0.091 / 0.15 | 0.061~0.063 / 0.11 |

판정: 고정 atol은 불합격 (R1 dopri5/ode45 15점 중 6점이 1을 넘음), 자동 atol은 합격 (최대 0.56). 033 D1 (밴드 브레이크, 축이 거의 멈추는 강성 구간)과 같은 원인이다. 그래서 `disc_brake_work_precision.jl`은 세 방법 모두 자동 절대 허용치를 켠다 (사용자 결정 033 1.11: 기본값 꺼짐, 속도 측정에서만 켬). B1~B3와 단위 테스트는 끈 상태 (기본값)를 쓴다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~7, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `disc_brake_work_precision.jl`이 CSV를 쓴다 (134줄). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 열 포트 (온도 의존 μ 표), 고장 (faults): 하지 않는다.
- Dog Clutch, Detent, Synchronizer: 다음 작업.
- P = 0의 꺾임 감시 함수: 두지 않는다 (033 1.5와 같다).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 법칙을 검은 상자 시험으로 정한다 | 소스가 암호화되어 있고 문서에 정지·운동 전환 식이 없다. 속도 훑기 시험이 Stribeck 식과 5.3e-14까지 맞는다 | 032 (암호화된 블록의 검은 상자 시험) |
| 모드 없는 매끄러운 법칙 | Simscape가 잠김 없는 Stribeck 식이다. 030 Friction, 033 브레이크와 같다 | 030, 033 |
| 한 포트, 입력 P [Pa] | Simscape 블록이 축 포트 하나와 압력 입력이다. 033 브레이크와 같은 모양이다 | 033 |
| `friction.jl`을 바꾸지 않는다 | 030 마찰의 벤치마크 줄을 비트 단위로 지킨다 | 035 (기존 결과 불변 원칙) |
| 예제는 R2와 DOPRI5 | R1은 비선형 Newton으로 희소·조밀 차이가 예제 검사 허용치를 넘는다 | 033 1.9 |
| 속도 측정은 자동 절대 허용치를 켠다 | 고정 atol은 R1에서 불합격 (033 D1과 같은 원인), MATLAB 쪽 AutoScaleAbsTol과 같은 정의로 비교한다 | 033 1.6, 1.11 |
| B1 한계는 측정의 3배 | 023~035와 같은 규칙 | 033 B1 |
