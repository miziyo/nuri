# 037 — Simscape Driveline Rotational Detent, Translational Detent

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/030-friction-hard-stop.md`(상태와 모드를 가진 두 포트 부품 `TranslationalHardStop`, `RotationalHardStop`), `docs/tasks/025-*.md`와 `docs/problems/025-*.md`(꺾임 감시 함수의 교훈), `docs/tasks/036-disc-brake.md`(암호화된 블록의 작업 형식)를 읽는다. 참고: `prototypes/037-detents/notes.md`(검은 상자 시험 결과와 Simscape 검사), `prototypes/037-detents/detent_prototype.jl`(부품 `DetentP`, 모드 판 `DetentModeP`, 모델 `build()`), `prototypes/037-detents/reference.jl`(BigFloat 기준해), `prototypes/037-detents/nuri_wp.jl`(속도 시험), `prototypes/037-detents/knot_table_check.jl`(표 규칙 확인), `benchmarks/matlab/simscape_detent.m`(Simscape 시험 모델 N1~N3), `benchmarks/matlab/simscape_detent_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 삼항 연산자, 한 줄 여러 문장, 짧은 이름). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~036의 규칙은 그대로 둔다.

## 목표

1. Rotational Detent와 Translational Detent를 두 포트 회로망 부품으로 더한다 (Simscape 소스 암호화, 법칙은 검은 상자 시험으로 정함).
2. 토크·힘 곡선의 꺾이는 점을 감시 함수로 찾는다 (표 구간 모드).
3. 시험 모델 N1~N3을 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### 법칙 (R2026a `rotational_detent.sscp`, `translational_detent.sscp` 암호화, 문서 `sdl/ref/rotationaldetent.html`, `translationaldetent.html`, 열 포트 없는 경우)

- 포트 R, C (같은 분야). 상태 φ = R − C의 상대 위치 [rad 또는 m], φ' = v = e_R − e_C. 처음값 φ0.
- R에서 C로 전달하는 흐름 (`RotationalSpring`, `TranslationalHardStop`과 같은 부호, 시제품 `evaluate_dissipator!` 사용):
  - q = q_d(φ) + μ_v v + r_f q_pk tanh(4 v / v_thr)
  - μ_v: 점성 계수, r_f: 마찰 비, v_thr: 마찰 속도 문턱 (회전 기본 10 rpm = π/3 rad/s, 직선 0.05 m/s).
  - q_pk: peak 방식은 최대 토크·힘, 표 방식은 max_j |y_j|.
- 노치 곡선 q_d (Simscape 검은 상자 시험과 1.5e-12 이하로 같다, `notes.md` "2차 검은 상자 시험"):
  1. 노치 하나의 표 점 (x_j, y_j), j = 1..m:
     - peak 방식 (회전 `:torque`, 직선 `:force`): m = 13, x_j = ξ_j W/2, y_j = η_j q_pk. ξ = (−1, −5/6, −2/3, −1/2, −1/3, −1/6, 0, 1/6, 1/3, 1/2, 2/3, 5/6, 1), η = (0, −1/4, −3/4, −1, −3/4, −1/4, 0, 1/4, 3/4, 1, 3/4, 1/4, 0). W = 노치 폭. 보간은 언제나 linear.
     - 표 방식 (`:tlu`): 사용자 표 (상대 위치, 값). 보간 `:linear` 또는 `:smooth` (MATLAB `makima`).
  2. 노치 중심 c_k (k = 1..K): 회전 `:regular`는 c_k = 2π (k − 1)/K, `:vector`는 주어진 벡터. 직선은 K = 1, c_1 = 0.
  3. 합친 표: 모든 k, j에 대해 X = w(c_k + x_j), Y = y_j를 모아 X의 오름차순으로 정렬한다 (n = K m 점). 회전은 w(a) = mod(a + π, 2π) − π, 직선은 w(a) = a. 점마다 따로 감는다.
  4. q_d(φ) = 합친 표의 보간 (입력 w(φ)). 범위 밖 (w(φ) < X_1 또는 > X_n)은 끝 값 Y_1, Y_n. makima 기울기는 합친 표 전체로 계산한다 (양 끝은 MATLAB makima의 늘인 기울기, 시제품 `makima_slopes`).
- 이 규칙의 결과 (Simscape와 같게 따른다):
  - 노치 사이 구간은 이웃 노치의 끝 값을 보간으로 잇는다 (끝 값이 0이 아닌 표에서 "노치별 합"과 다르다).
  - makima 기울기는 이웃 노치의 점에 영향을 받는다.
  - 회전에서 w(φ) = ±π에 토크 불연속이 있을 수 있다 (끝 값이 다를 때, 또는 ±π에 걸친 노치. `notes.md` 시험 Q, V, X).
- 노치 하나 (K = 1, 회전 기본값)에서는 위 규칙이 "노치 중심에서 잰 상대 위치의 곡선"과 같다.

### 매개변수 (Simscape 기본값, 단위는 SI)

`RotationalDetent`:

| 키워드 | Simscape | 기본값 |
|---|---|---|
| `parameterization` | `parameterization` (`:torque`, `:tlu`) | `:torque` |
| `peak_torque_N_m` | `peak_torque` | 0.25 |
| `notch_width_rad` | `width` | 5° = 0.08726646259971647 |
| `relative_angles_rad` | `rel_phi_vector` | [−5, −4, −3, −1, 1, 3, 4, 5]° |
| `torques_N_m` | `torque_vector` | [0, 0, −0.25, −0.1, 0.1, 0.25, 0, 0] |
| `interpolation` | `interp_method` (`:linear`, `:smooth`) | `:linear` |
| `spacing` | `spacing_parameterization` (`:regular`, `:vector`) | `:regular` |
| `detent_count` | `num_detents` | 1 |
| `centers_rad` | `spacing_vector` | [−40, 0, 30, 85]° |
| `viscous_N_m_s_rad` | `mu_visc` | 0.1 |
| `friction_ratio` | `friction_ratio` | 0.01 |
| `threshold_velocity_rad_s` | `w_thr` | 10 rpm = π/3 |
| `initial_angle_rad` | `phi0` | 0 |

`TranslationalDetent`:

| 키워드 | Simscape | 기본값 |
|---|---|---|
| `parameterization` | `parameterization` (`:force`, `:tlu`. `:geometry`는 이 작업에서 오류) | `:force` |
| `peak_force_N` | `peak_force` | 10 |
| `notch_width_m` | `width` | 0.03 |
| `relative_positions_m` | `rel_x_vector` | [−15, −12.3, −7.6, −1.1, 1.1, 7.6, 12.3, 15] mm |
| `forces_N` | `force_vector` | [0, 0, −8.365, −5.87, 5.87, 8.365, 0, 0] |
| `interpolation` | `interp_method` | `:linear` |
| `viscous_N_s_m` | `mu_visc` | 0.1 |
| `friction_ratio` | `friction_ratio` | 0.01 |
| `threshold_velocity_m_s` | `v_thr` | 0.05 |
| `initial_position_m` | `init_pos` | 0 |

- 쓰지 않는 방식의 매개변수 (peak 방식의 표, 표 방식의 peak와 폭, `:regular`의 중심 벡터, `:vector`의 노치 수)는 검사하지 않고 무시한다 (Simscape도 받는다, `notes.md` "3차 확인").
- 회전 기본 중심 벡터와 기본 표는 deg 값에 π/180을 곱한 Float64다.

### 검사 (Simscape와 같다, `notes.md` "Simscape 매개변수 검사"). 어기면 `ArgumentError`.

- 모든 수는 유한하다. 상수 기호 (`parameterization`, `interpolation`, `spacing`)는 위 목록 안이어야 한다.
- peak > 0, W > 0. 표: 점 3개 이상, 두 벡터 길이 같음, 상대 위치 순오름차순.
- `detent_count`는 1 이상의 정수. `centers_rad`는 비어 있지 않고 원소마다 −π ≤ c < π, 순오름차순.
- 중심 간격 s: `:regular`는 2π/K. `:vector`는 min(이웃 차이, 2π + c_1 − c_K) (원소 하나면 2π).
- 노치 범위 < s: peak 방식은 W < s, 표 방식은 (x_m − x_1) < s. (회전만. 같으면 오류.)
- μ_v ≥ 0, r_f ≥ 0, v_thr > 0.
- 직선 `:geometry`: "geometry parameterization is not supported" 오류.

### 꺾임과 모드 (표 구간 모드)

- 꺾이는 점은 합친 표의 X이다 (linear는 기울기가 꺾임, makima는 2계 도함수가 꺾임). 회전은 ±π도 경계다 (불연속일 수 있음).
- 구간 경계 P_1 < … < P_{S+1}: 회전은 (−π, ±π 안쪽의 서로 다른 X들, π), 직선은 (−∞, 서로 다른 X들, +∞). 중복된 X는 하나만 쓴다. 회전에서 X = −π인 점은 경계 −π와 같으므로 따로 넣지 않는다.
- 모드 = 구간 번호 s (1..S). 구간 s의 표 구간 번호 i_s를 미리 구한다 (구간 가운데 점의 `searchsortedlast(X, ·)`. 무한 구간은 유한 끝에서 1만큼 안쪽 점). i_s = 0이면 Y_1, i_s = n이면 Y_n (상수).
- 구간 안의 위치 d: 회전은 d = φ − 2π round((φ − m_s)/(2π)), m_s = (P_s + P_{s+1})/2. 직선은 d = φ. (주의: mod 식 `mod(φ − m + π, 2π) − π + m`은 φ가 경계와 같을 때 반올림 오차로 이웃 구간이 서로 넘겨 시작에서 "modes did not settle" 오류를 낸다. 시제품에서 확인.)
- q_d = 구간 i_s의 보간식을 d에서 계산 (구간 밖으로 조금 나간 d에도 같은 식을 쓴다).
- 감시 함수 2개, 방향 (+1, +1): g_1 = P_s − d, g_2 = d − P_{s+1} (무한 경계는 −1 상수). `next_mode`: 감시 1은 s − 1 (s = 1이면 S, 회전만. 직선 s = 1의 감시 1은 상수라 오지 않는다), 감시 2는 s + 1 (s = S이면 1).
- 처음 모드: w(φ0)의 구간 (`searchsortedlast(P, w(φ0))`를 1..S로 자름). 경계 위에서 시작하면 시작 시 모드 정리가 맞춘다.
- 상태 재설정, 충격량, 내부 미지수가 없다. `is_linear`는 false.
- Jacobian (회로망 미지수에 대한): ∂q/∂v = μ_v + r_f q_pk (4/v_thr)(1 − tanh²(4v/v_thr)). q_d는 상태의 함수라 Jacobian에 넣지 않는다.

### 시험 모델 (`simscape_detent.m`, `detent_prototype.jl`, 2026-12-02, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build`와 같다. 부품 순서도 같다) | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| N1 | 관성 0.001 (R, 처음 3 rad/s), Rotational Detent (R − 기준; peak 0.05, W 20°, `:regular` K 3, μ_v 0.0005, r_f 0.05) | 5 s | 70 | 3.7e-9 |
| N2 | 관성 0.002 (R), Rotational Detent (R − 기준; 기본 표, `:smooth`, `:vector` 기본 중심, μ_v 0.01, r_f 0.02), 비틀림 스프링 0.3 (R − 기준), 토크 0.4 sin 2t (R) | 5 s | 94 | 6.4e-9 |
| N3 | 질량 0.2 (R), Translational Detent (R − 기준; peak 10, W 30 mm, μ_v 0.1, r_f 0.01, v_thr 0.05, x0 −20 mm), 직선 스프링 100 (R − 기준), 힘 12 sin 2t (R) | 5 s | 100 | 2.2e-6 |

- 출력: 운동 센서 [속도, 위치] (회로망 출력 1, 2행). 기록 101개. 위치는 센서 변위 (N3은 x − x0).
- N3의 Simscape 차이는 Simscape 자신의 오차다 (Simscape는 꺾임을 사건으로 찾지 않는다: N1~N3에서 영점 교차를 켜도 꺼도 결과가 같다. ode45 RelTol 1e-11에서 기준해와 2.1e-9).
- 기준해 (`reference.jl`): 손 미분식을 128비트 BigFloat 고정 간격 RK4로 푼다. 구간 경계는 걸음 안 이분법 120회로 찾는다. 기록 간격당 2000, 4000, 8000걸음의 두 단계 외삽 (두 단계 차이 N1 3.4e-20, N2 1.5e-17, N3 4.3e-16). 사건 수는 Nuri와 같다.
- 파일: `benchmarks/data/detent_reference_<N1, N2, N3>.csv`, `benchmarks/data/simscape_detent_<N1, N2, N3>.csv`.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/detents.jl`: `RotationalDetent`, `TranslationalDetent` (위 법칙, 검사, 모드). 두 타입이 같은 계산을 쓰도록 합친 표 만들기, 보간, 구간 정보는 공용 도우미 함수로 쓴다 (030 `MechanicalHardStop`처럼 `Union` 별칭 가능). makima 기울기도 이 파일의 도우미 함수로 쓴다. docstring에 식, 단위, 표 규칙, 검사를 적는다. 내보낸다.
2. CLI (`network_case.jl`) 타입 `rotational_detent`, `translational_detent`. 키는 Simscape 이름, 값은 SI:
   - 회전: `parameterization` ("torque", "tlu"), `peak_torque`, `width`, `rel_phi_vector`, `torque_vector`, `phi0`, `interp_method` ("linear", "smooth"), `spacing_parameterization` ("regular", "vector"), `num_detents`, `spacing_vector`, `mu_visc`, `friction_ratio`, `w_thr`.
   - 직선: `parameterization` ("force", "tlu"), `peak_force`, `width`, `rel_x_vector`, `force_vector`, `init_pos`, `interp_method`, `mu_visc`, `friction_ratio`, `v_thr`.
   - 문자열 키는 Symbol로 바꾼다: Nuri 키워드 `:interpolation`, `:spacing`을 `network_component_from_params`의 문자열 → Symbol 키워드 목록 (`:orientation, :output_direction, :parameterization, ...`)에 더한다 (`:parameterization`은 이미 있다. 두 이름은 기존 부품에서 쓰지 않는다). 벡터 값은 TOML 배열이며 정수가 섞여도 받는다 (Float64로 바꾼다). 기존 `mu_visc` 특별 처리 (`keyword === :mu_visc`)는 Nuri 키워드 이름으로 고르므로 이 작업의 `mu_visc` 키에 걸리지 않게 한다.
3. 예제 `examples/system/detent.toml`: 모델 **N3** (검수에서 N2 → N3으로 바꿈, 문제 기록 1.1) (블록 `sine_wave` → `physical_network`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 5, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록에 `detent`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
4. 공용 파일 `benchmarks/detent_fixtures.jl`: N1~N3 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build`와 같다), 출력 행, 기준·Simscape CSV 읽기, 상대 오차.
5. 속도 측정 `benchmarks/compare/detent_work_precision.jl`: 문제 N1~N3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 3 × 67 = 201줄.
6. `alternating_timing.jl`의 `MEASUREMENTS`에 `"detent"`: MATLAB 함수 `simscape_detent_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/detents.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다. 각도는 deg 값에 `pi / 180`을 곱해 준다.

1. 인터페이스: `RotationalDetent()`, `TranslationalDetent()`는 포트 2개 (회전, 직선), 입력 0, 내부 미지수 0, 상태 1 (처음값 φ0), 감시 함수 2 (방향 +1, +1), `is_linear` false.
2. 검사 오류 (경계값을 쓰지 않는다): peak 0, W 0, `detent_count` 0과 2.5, `centers_rad` [0.5, −0.7] (내림차순)과 [3.2] (≥ π)와 [] (빈 벡터), W 5°와 중심 [−178°, 178°] (감은 간격 4°), W 5°와 K 80 (간격 4.5°), 기본 표와 K 40 (간격 9° < 범위 10°), 표 점 2개, 표 상대각 [−5, −3, −3, 5]°, 표 길이 다름, μ_v −0.1, r_f −0.1, v_thr 0, `interpolation = :pchip`, `spacing = :other`, `parameterization = :foo`. 직선: W 0, peak −1, v_thr 0, 상대 위치 순오름차순 아님, μ_v −1, `:geometry`. CLI: `num_detents = 1.5`는 오류.
3. 정적 토크·힘: 회로망 `ControlledAngularVelocitySource` (n − 기준, 입력 상수 0), `TorqueSensor` (n − a), Detent (a − 기준, `initial_angle_rad` = φ0) (033 단위 테스트 3과 같은 배치. 직선은 `ControlledVelocitySource`, `ForceSensor`). t_end 0.1, n_steps 2. 첫 기록 (t = 0)의 센서 출력이 아래 값과 1e-12 · max(1, |값|) 안에서 같다 (μ_v = r_f = 0. 표 h = 상대각 [−5, −3, 3, 5]°, 값 [−0.3, −0.1, 0.1, 0.4]):
   - 표 h, `:linear`, `:regular` K 3: φ0 60° → 0.050000000000000044, −100° → 0.30454545454545445, 150° → 0.4, 124° → 0.25000000000000766.
   - 기본 표, `:smooth`, `:vector` 기본 중심: φ0 3.48° → 0.13249599999999453, 2° → 0.19866071428571588, −4.48° → 0.
   - 표 h, `:smooth`, `:vector` 기본 중심: φ0 −10° → −0.4046588254921597, 6° → 0.43527366962306019, 60° → −0.090085572561824978.
   - peak 1, W 20°, `:regular` K 2: φ0 179° → −0.25, −179° → 0.14999999999999541, 175° → −1, 4° → 0.85000000000000231, 539° → −0.25.
   - 표 h, `:linear`, `:vector` [−40°, 178°]: φ0 −175° → 0.38939393939393951, 178° → −0.1, 160° → −0.25624999999999998.
   - 직선 표 상대 위치 [−15, −10, 10, 15] mm, 값 [−3, −1, 1, 4], `:smooth`: x0 −0.03 → −3, −0.012 → −1.6454117647058821, 0.005 → 0.23355263157894735, 0.0125 → 2.1795808966861605, 0.02 → 4.
   (이 값들은 Simscape 검은 상자 자료와 1.3e-12 안에서 같다.)
4. 마찰 (같은 배치, 원천 입력이 상수 v): 첫 기록이 아래 값과 1e-12 · max(1, |값|) 안에서 같다.
   - `RotationalDetent()` 기본값, φ0 90°, ω 0.05 → 0.0054717430212134176.
   - 표 h, `:smooth`, `:vector` 기본 중심, 기본 마찰 (q_pk = 0.4), φ0 150°, ω −0.2 → 0.37742642389448666.
   - `TranslationalDetent()` 기본값, x0 0.1, v 0.01 → 0.067403677026784889.
   - `TranslationalDetent(parameterization = :tlu)` 기본 표 (q_pk = 8.365), x0 0.005, v −0.02 → 7.2879024254238987.
5. N1~N3 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 N1 70, N2 94, N3 100.
6. 모드: (a) N1의 φ0 = 0은 표 점 (구간 경계) 위다. 시작이 오류 없이 끝난다 (5와 같은 실행). (b) ±π를 지나는 회전: peak 0.02, W 20°, `:regular` K 2 (노치 하나가 ±π에 걸친다), μ_v 0.0001, r_f 0.01, 관성 0.001 (처음 5 rad/s), 4 s. 각이 803°까지 돈다. DOPRI5 rtol 1e-10과 rtol 1e-12 (atol 1e-15)의 출력 차이 ≤ 1e-8 · max(1, 최대 크기) (시제품 3.9e-9 절대, 최대 크기 14), 사건 수 같음 (시제품 58). (c) `TranslationalDetent`에서 x가 표 범위 밖 (무한 구간)으로 나갔다 돌아온다 (N3). (d) 거울: N1을 처음 속도 −3 rad/s로 바꾼 모델의 출력이 N1 출력의 부호를 바꾼 값과 1e-12 · max(1, 최대 크기) 안에서 같고 사건 70 (시제품 2.6e-14. φ0 = 0은 표 점이라 음의 방향 시작을 시험한다).
7. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): N1, N2는 출력 차이 ≤ 1e-12 · max(1, 최대 크기) (시제품 0), N3는 ≤ 1e-10 · max(1, 최대 크기) (시제품 4.4e-12 절대, 최대 크기 0.94). 사건 수가 같다.
8. CLI 예제 (N3)가 fixture N3 (DOPRI5 rtol 1e-8, atol 1e-11)와 `==`, 케이스 글 N2도 fixture N2와 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (N1~N3, 그리고 단위 테스트 3의 직선 표 하나).

## 벤치마크 (`benchmarks/bench_detent.jl`, `run.jl`이 자동으로 찾는다)

줄 `DETENT <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ N1 8e-8, N2 2e-8, N3 8e-6 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 N1 70, N2 94, N3 100 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| N1 | 5e-6, 6e-8, 9e-10 | 6e-4, 6e-6, 8e-8 | 3e-4, 3e-6, 4e-8 |
| N2 | 6e-6, 7e-8, 6e-10 | 5e-5, 2e-6, 2e-8 | 3e-5, 7e-7, 2e-8 |
| N3 | 2e-4, 3e-6, 3e-8 | 2e-2, 2e-4, 8e-7 | 8e-3, 3e-5, 4e-7 |

시제품 측정 (표 구간 모드, 자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| N1 | 1.53e-6, 1.69e-8, 2.80e-10 | 1.84e-4, 1.76e-6, 2.58e-8 | 8.44e-5, 8.96e-7, 1.32e-8 |
| N2 | 1.82e-6, 2.27e-8, 1.82e-10 | 1.49e-5, 4.10e-7, 6.41e-9 | 7.48e-6, 2.33e-7, 4.03e-9 |
| N3 | 4.00e-5, 7.56e-7, 7.77e-9 | 5.61e-3, 3.93e-5, 2.62e-7 | 2.42e-3, 9.48e-6, 1.01e-7 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): N1 3.5e-9/2.4e-8/1.0e-8, N2 6.2e-9/5.9e-9/3.5e-9, N3 2.2e-6/2.4e-6/2.1e-6.

## 시험 속도 판정 (검수 에이전트, 2026-12-02, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`, 자동 절대 허용치 꺼짐), MATLAB은 `simscape_detent_timing.m`이다.

| 모델 | 쌍 | 모드 없음 | 표 구간 모드 |
|---|---|---|---|
| N1 | dopri5/ode45 | 0.24 / 0.46 | 0.097 / 0.18 |
| N1 | bdf, ndf / ode15s | 0.11~0.12 / 0.16 | 0.18~0.19 / 0.27 |
| N2 | dopri5/ode45 | 0.15 / 0.24 | 0.096 / 0.13 |
| N2 | bdf, ndf / ode15s | 0.12 / 0.14 | 0.19~0.20 / 0.22 |
| N3 | dopri5/ode45 | 0.20 / 0.41 | 0.092 / 0.14 |
| N3 | bdf, ndf / ode15s | 0.18 / 0.22 | 0.22~0.24 / 0.28 |

판정: 둘 다 합격. 표 구간 모드를 쓴다 (아래 "결정 이유"). `detent_work_precision.jl`은 자동 절대 허용치를 끈다 (기본값).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `detent_work_precision.jl`이 CSV를 쓴다 (201줄). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- Translational Detent의 `:geometry` 방식 (공과 원뿔 노치, 네 영역): 검은 상자 시험이 더 필요하다. 다음 작업.
- 열 포트: 하지 않는다.
- Dog Clutch, Synchronizer: 다음 작업.
- BDF의 사건 뒤 재출발 개선: 하지 않는다 (속도 판정에 여유가 있다).
- 다음 경우는 특별히 처리하지 않는다 (위 규칙 그대로 둔다. 테스트하지 않는다):
  - ±π의 토크 불연속이 양쪽에서 ±π 쪽으로 미는 경우 (Y_1 > 0, Y_n < 0 등): 그 자리에 갇혀 사건이 반복될 수 있다.
  - 표 점이 반올림 수준으로 ±π에 가까운 경우 (예: 중심 175°와 상대각 5°): 폭이 거의 0인 구간이 생긴다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 법칙을 검은 상자 시험으로 정한다 | 소스가 암호화되어 있고 문서에 곡선 식이 없다. 문서의 "토크와 기울기가 연속"도 틀렸다 (기울기가 꺾인다) | 032, 036 |
| "점마다 감은 표 하나" 규칙 | "노치별 합"은 노치 하나에서만 맞고, N2에서 Simscape와 5.8e-3 차이 (허용 오차와 무관). 합친 표 규칙은 시험 9개 모두와 1.5e-12 이하 | 036 (검은 상자 법칙을 그대로 따름) |
| ±π 불연속 같은 Simscape의 이상한 점도 따른다 | Simscape 모델을 옮긴 사용자가 같은 결과를 얻어야 한다. 기준 비교 대상이 Simscape다 | 034 (Simscape 동작 그대로) |
| 꺾임을 감시 함수로 찾는다 (표 구간 모드) | DOPRI5 정확도가 100~1000배 좋아지고 (N1 rtol 1e-10: 2.2e-7 → 2.8e-10) 같은 정확도 시간도 약 2배 빠르다. BDF는 약 1.6배 느려지지만 Simscape의 0.28배 이하다. Simscape는 꺾임을 찾지 않는다 | 025 (꺾임 감시 함수), 사용자 원칙 "더 빠르고 더 정확하게" |
| 모드는 구간 번호 하나, 감시 함수 2개 | 노치마다 구간 번호를 곱하는 방식은 노치 17개 이상에서 Int64를 넘는다. 합친 표에서는 꺾이는 점이 정렬된 목록 하나다 | 시제품 1차 |
| 구간 위치는 2π 정수배만 뺀다 | mod 식은 경계 위 시작에서 반올림 오차로 모드 정리가 끝나지 않는다 (시제품에서 재현) | 시제품 |
| Simscape 검사와 같은 검사, 쓰지 않는 매개변수는 무시 | 같은 모델이 두 도구에서 같이 받아들여지거나 거부되어야 한다 (`detent_checks.m`, `detent_checks2.m`) | 036 |
| 예제는 N3와 DOPRI5 (검수에서 바꿈) | N2는 makima 3차식을 구간 밖으로 늘이면 커져서, 사건 없이 푸는 기존 희소·조밀 BDF 검사 (`system_speed.jl`)가 "step size too small"로 멈춘다. N3 (직선 꺾임)은 그 검사에서 차이 0 | 036 (R2 예제), 037 문제 1.1 |
| B1 한계는 측정의 3배 | 023~036과 같은 규칙 | 036 B1 |
