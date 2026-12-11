# 050b — 행성 기어 속도: 구조 검사 건너뛰기, LU 경계 검사 끄기, 5차 기록 보간

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/problems/050-planetary-gears.md`, `docs/tasks/017a-dense-output.md`(합격 기준 7), `docs/tasks/047-bdf-event-accuracy.md`(B. 출력 기록 전후 저장·복원)를 읽는다. 참고:

- `prototypes/050b-network-speed/prototype.patch`: 검수 에이전트의 시제품 전체 변경 (이 명세 모양). 시제품은 건너뛰기 비율을 세는 전역 변수 `SKIP_STATS`를 쓰고, 검사 기억을 `DependentStateReduction`의 필드 세 개로 둔다. 구현에는 전역 변수를 넣지 않고 검사 기억은 아래 `StructuralCheckCache`로 한다.
- `prototypes/050b-network-speed/spec_probe.jl`, `event_probe.jl`, `skiprate.jl`: 아래 테스트 숫자와 건너뛰기 비율을 잰 스크립트 (`spec_probe.jl`은 이전 시제품 함수 이름 `record_output!`, `stiffness_ratio`를 쓴다. 지금 이름은 `record_state!`, `dopri5_stiffness_estimate`).
- `prototypes/050b-network-speed/onoff.jl`, `matlab_once.jl`, `onoff_matlab.jl`: 5차 보간 켬/끔 시간 비교.
- `prototypes/050-planetary-gears/diag/`: 버린 방법(기록 시각 착지, 토크 상태)의 시험 스크립트.

시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 기존 규칙은 그대로 둔다.

## 목표

050 속도 측정에서 1.0을 넘은 9개 점을 모두 1.0 이하로 만든다. 결과의 정확도는 같거나 더 좋아야 한다.

| 모델 | 쌍 | 050 최대 비 | 시제품 10회차 최대 비 |
|---|---|---|---|
| DP1 | dopri5/ode45 | 1.34 | 0.619 |
| RV1 | dopri5, bdf, ndf | 1.40, 1.17, 1.18 | 0.714, 0.859, 0.869 |
| RV2 | bdf, ndf | 1.04, 1.04 | 0.842, 0.843 |
| ST1 | dopri5, bdf, ndf | 1.68, 1.32, 1.32 | 0.912, 0.959, 0.951 |

## 배경

### 1. 구조 검사가 시간의 약 4분의 1을 쓴다

- 비선형 의존 상태 풀이(`solve_nonlinear_dependent_states!`)는 풀이마다 첫 Newton 반복에서 `check_structural_null`로 Wᵀ J(z) = 0을 확인한다. ST1에서 이 검사가 시간의 약 24%다.
- W는 수치 영공간이라 비선형 행에 1e-17 크기의 항이 남는다. 이 항을 빼면 W의 지지 행(support)에서 J의 행은 대부분 풀이마다 비트 단위로 같다 (시제품에서 99.9%).
- 지지 행의 J가 지난 검사와 같고 지난 검사가 여유를 두고 통과했으면, 이번 검사도 통과한다 (아래 증명). 그러면 검사를 건너뛴다. 결과는 비트 단위로 같다.

### 2. LU 분해의 경계 검사

- BDF/NDF에서 LU 분해(`try_factorize_lu!`)가 시간의 약 39%다. 몸체에 `@inbounds`를 쓰면 BDF 시간이 약 11% 준다. 결과는 비트 단위로 같다.

### 3. DOPRI5 기록 보간 오차가 정확도를 제한한다

- DOPRI5의 연속 확장(`dense_output!`)은 4차다. 엄격한 허용 오차에서는 걸음 끝 상태보다 기록 시각의 보간 오차가 크다. 그래서 같은 정확도에 더 엄격한 허용 오차(더 많은 걸음)가 필요하다.
- Simulink는 기록 시각(SpecifiedOutputTimes)에 걸음을 맞춘다. 017 문제 기록 1.22의 "Simscape는 보간한다"는 틀렸다.
- 시제품 결과 (rtol 1e-10, 정확도 자릿수 scd, 4차 → 5차): ST1 8.76 → 9.92, RV1 9.66 → 10.46, DP1 9.52 → 10.64, RV2 9.54 → 10.02.
- 버린 방법 (`docs/problems/050b-network-speed.md`에 기록한다):
  - 기록 시각 착지: 감시 함수가 둥근 기록 시각에서 정확히 0이 되어 클러치 잠김 사건을 놓쳤다 (전체 테스트 7개 실패). 사건이 없는 PG2 DOPRI5 1e-8도 나빠졌다.
  - 추가 호출 없는 두 걸음 Hermite: 4차보다 나빴다 (RV1 1e-10 scd 9.38 vs 9.90).
  - Newton 수렴 예측 정지: 0~2% 이득이라 넣지 않는다.

### 4. 5차 보간의 비용 (켬/끔 비교, MATLAB 한 번 측정)

- 기록이 있는 걸음마다 우변 호출이 2번 늘어난다. 같은 허용 오차에서는 6~28% 느리다.
- 같은 정확도에서 MATLAB 대비 시간 비 (점별 최대, 끔 → 켬): 행성 기어 ST1 1.283 → 0.917, RV1 1.024 → 0.706, DP1 0.992 → 0.620. 다른 판정 쌍은 모두 0.81 이하에서 0.80 이하로 남는다. 보고만 하는 c21_shockley는 1.017 → 1.096이다.
- delay 묶음의 DOPRI5 쌍은 켬/끔 모두 같은 정확도로 맞춘 점이 0개다. Nuri의 가장 느슨한 설정(scd 4.4)도 Simscape의 가장 엄격한 설정(scd 2.1~3.8)보다 정확하기 때문이다. 043(사건 시스템 기본 최대 걸음 t_end/50) 이후의 기존 문제이고 이 작업과 무관하다. 검수 에이전트가 따로 다룬다.
- 017a 합격 기준 7 ("기록 1만 개의 우변 호출 ≤ 기록 10개의 1.2배")은 DOPRI5에서 약 1.28배가 된다. 사용자가 2026-12-11에 DOPRI5 한계를 1.4배로 완화하기로 정했다. 기준의 원래 목적(기록 수가 걸음 수를 바꾸지 않음)은 아래 NuriODE 테스트 4로 직접 확인한다.

## 구현할 것

### A. 구조 검사 건너뛰기 (`packages/NuriNetwork/src/dependent_states.jl`)

1. 검사 기억 `StructuralCheckCache` (struct). 필드:
   - `support_rows::Vector{Int}`: W의 지지 행.
   - `checked_support_jacobian::Matrix{Float64}`: 지난 전체 검사 때 지지 행의 J 값 (`length(support_rows) × N`).
   - `skip_allowed::Base.RefValue{Bool}`: 지난 전체 검사가 여유를 두고 통과했으면 `true`. 처음은 `false`.
   - 생성자 `StructuralCheckCache(left_null, N)`이 지지 행을 구하고 나머지를 0과 `false`로 채운다.
   - `DependentStateReduction`에 마지막 필드 `structural_cache::StructuralCheckCache`를 더한다. 모드를 준비할 때 `full_left_null`(검사에 쓰는 W)로 만든다. `add_overlap_rows`는 앞의 값을 그대로 넘긴다.
2. `structural_support(left_null)`: 어떤 열 c에서 |W[r, c]| > 1e-12 · max_r' |W[r', c]|인 행 r의 목록 (오름차순). 모두 0인 열은 행을 더하지 않는다.
3. `structural_check_needed(cache, jacobian) -> Bool`: `skip_allowed`가 `false`이면 `true`. 아니면 지지 행의 J가 `checked_support_jacobian`과 하나라도 다르면 (`!=`) `true`, 모두 같으면 `false`.
4. `check_structural_null_with_skip!(cache, left_null, jacobian, block, modes, t)`:
   - `structural_check_needed`가 `false`이면 아무것도 하지 않는다.
   - 아니면 기존 `check_structural_null(left_null, jacobian, block, modes, t)`를 그대로 부른다 (판정과 메시지는 바꾸지 않는다).
   - 통과하면 지지 행의 J를 `checked_support_jacobian`에 복사하고, 아래 여유 조건으로 `skip_allowed`를 정한다.
   - 할당하지 않는다.
5. 여유 조건. n = J의 행 수, w_c = max_r |W[r, c]|, S = 지지 행이다. 모든 제약 c와 열 j에서
   - P^S_cj = Σ_{r∈S} W[r, c] J[r, j],  L^S_j = max_{r∈S} |J[r, j]|
   - |P^S_cj| ≤ (1e-9 − 2e-12 n) · w_c · L^S_j
   - 이면 `skip_allowed = true`다. 2e-12 n ≥ 1e-9이면 언제나 `false`다.
6. `solve_nonlinear_dependent_states!`의 첫 반복에서 `check_structural_null` 대신 `check_structural_null_with_skip!(reduction.structural_cache, reduction.full_left_null, ...)`를 부른다. Newton 반복과 수렴 판정은 바꾸지 않는다.
7. docstring에 아래 증명을 짧게 쓴다.
   - 전체 검사는 |P_cj| > 1e-9 w_c L_j이면 실패한다 (L_j = 모든 행의 max |J[r, j]|).
   - P = P^S + P^N이고 지지 밖 항은 |W[r, c]| ≤ 1e-12 w_c이므로 |P^N_cj| ≤ n · 1e-12 · w_c · L_j다.
   - 지지 행이 같으면 P^S와 L^S가 같고 L_j ≥ L^S_j다. 따라서 |P_cj| ≤ (1e-9 − 2e-12 n + 1e-12 n) w_c L_j < 1e-9 w_c L_j다. 남은 1e-12 n이 부동소수 반올림을 덮는다.

### B. LU 경계 검사 끄기 (`packages/NuriCore/src/lu_factorization.jl`)

- 지금 `try_factorize_lu!`에는 크기 검사가 없다. `N = length(permutation)` 다음에 `size(coefficients) != (N, N)`이면 `DimensionMismatch("coefficients must be N × N with N = length(permutation)")`를 던지는 검사를 더한다 (`if ... throw(...) end`).
- 그 뒤의 몸체(반복문 전체)를 `@inbounds begin ... end`로 감싸고 들여쓰기를 맞춘다.

### C. DOPRI5 5차 기록 보간 (`packages/NuriODE`)

새 파일 `packages/NuriODE/src/dormand_prince_record.jl`을 만들고 `dormand_prince_dense.jl` 다음에 include한다. `EventIntegrator`에 대한 메서드는 `stepping.jl`에 둔다 (include 순서).

1. 보간 자료 `DormandPrinceRecordSlopes` (mutable struct). 필드:
   - `slope_one_third::Vector{Float64}`, `slope_two_thirds::Vector{Float64}`: f(u(1/3)), f(u(2/3)).
   - `stage_state::Vector{Float64}`: u(θ)를 쓰는 작업 공간.
   - `weights::Vector{Float64}`: 길이 6.
   - `steps::Int`, `time_s::Float64`: 자료를 구한 걸음 (처음 −1, NaN).
   - `use_quintic::Bool`.
   - `rhs_evaluations::Int`: 기록 보간이 부른 우변 호출 수.
   `DormandPrinceIntegrator`에 마지막 필드 `record::DormandPrinceRecordSlopes`를 더하고 생성자에서 길이 N으로 만든다.
2. 강성 추정 `dopri5_stiffness_estimate(integrator) -> Float64` (Hairer DOPRI5의 hρ). 받아들인 걸음 [t_l, t_l + h]에서
   - hρ = h ‖k₇ − k₆‖₂ / ‖y₇ − y₆‖₂
   - k₇ = f(y₁)은 FSAL로 지금 `integrator.k1`에 있다. k₆는 `integrator.k6`이다.
   - y₇ − y₆ = (b₁ − a₆₁) h k₁⁰ + h(−a₆₂ k₂ + (b₃ − a₆₃) k₃ + (b₄ − a₆₄) k₄ + (b₅ − a₆₅) k₅ + b₆ k₆)
   - 걸음 시작 기울기는 덮였으므로 h k₁⁰ = r₂ + r₃로 되찾는다 (`integrator.dense`).
   - ‖y₇ − y₆‖ = 0이면 0을 반환한다.
3. 상수 `RECORD_STIFFNESS_LIMIT = 0.5`. hρ ≤ 0.5인 걸음에서만 5차 보간을 쓴다. 이유: 강성 걸음에서는 4차 상태의 오차가 추가 기울기로 커진다 (시제품 SC1 슬라이더, 한계 1.0에서 rtol 1e-6 점이 나빠졌다).
4. 상수 `QUINTIC_RECORD_BASIS` (6×6) = A⁻¹. A의 행은 다항식 p(θ) = Σⱼ cⱼ θ^(j−1) (j = 1…6)의 조건이다.
   - 행 1: p(0) → [1, 0, 0, 0, 0, 0]
   - 행 2: p(1) → [1, 1, 1, 1, 1, 1]
   - 행 3~6: p′(s) (s = 0, 1/3, 2/3, 1) → [0, 1, 2s, 3s², 4s³, 5s⁴]
5. `record_state!(y, integrator, t) -> y` (공개 함수, docstring에 아래 식을 쓴다).
   - **DormandPrinceIntegrator:** `interpolate_state!`와 같은 범위 검사를 한다 (`check_interpolation_time`). t가 오른쪽 끝이면 상태를 복사한다. 아니면 `dopri5_record_interpolate!`를 부른다.
   - **BDFIntegrator:** `interpolate_state!`와 같다.
   - **EventIntegrator:** `interpolate_state!`와 같은 범위 검사와 오른쪽 끝 처리를 한다. 그 밖에는 사건 전 풀이기로 보간한다: DOPRI5 풀이기면 `dopri5_record_interpolate!`, BDF 풀이기면 `bdf_interpolate!`.
6. `dopri5_record_interpolate!(y, integrator, t)`:
   1. 자료의 `steps`, `time_s`가 적분기의 `steps`, `time_s`와 다르면 이 걸음의 자료를 새로 구한다.
      - `use_quintic = dopri5_stiffness_estimate(integrator) <= RECORD_STIFFNESS_LIMIT`.
      - `use_quintic`이면 u(1/3) = `dense_output!`(t_l + h/3)를 구하고 `slope_one_third = f(u(1/3), t_l + h/3)`. 같은 방식으로 t_l + 2h/3에서 `slope_two_thirds`. `rhs_evaluations`에 2를 더한다. h = `last_step_s`, t_l = `previous_time_s`다.
   2. `use_quintic`이 `false`이면 `dense_output!`를 반환한다.
   3. θ = (t − t_l)/h. 가중치 w_m(θ) = Σⱼ₌₁⁶ B[j, m] θ^(j−1) (B = `QUINTIC_RECORD_BASIS`). θ의 거듭제곱을 j 순서로 곱하며 더한다.
   4. 성분마다 차분 형식으로 쓴다 (w₁ + w₂ = 1이므로 y₀의 계수를 따로 곱하지 않는다):
      - h f₀ = r₃ + r₂, h f₁ = r₂ − r₃ − r₄
      - y = r₁ + (w₂ r₂ + w₃ h f₀ + w₄ h f(1/3) + w₅ h f(2/3) + w₆ h f₁)
      - 이 덧셈 순서를 지킨다. 단항식 계수로 먼저 합치면 반올림이 커서 백래시 시험값(1e-12)을 넘었다.
   5. 할당하지 않는다.
7. `record_slopes_pending(integrator) -> Bool`: 다음 `record_state!`가 우변을 새로 부를 수 있으면 `true`. DOPRI5는 `steps > 0`이고 자료의 `steps` 또는 `time_s`가 적분기와 다르면 `true`. EventIntegrator는 풀이기의 값. 그 밖의 적분기는 `false`.
8. `dopri5_statistics`의 우변 호출 수에 `record.rhs_evaluations`를 더한다.
9. 새 함수는 export하지 않는다. NuriSystem은 `NuriODE.record_state!`, `NuriODE.record_slopes_pending`으로 부른다.
10. `interpolate_state!`와 `dense_output!`는 바꾸지 않는다. 사건 위치 찾기(`interpolate_event!`)도 4차 연속 확장을 그대로 쓴다.

### D. 기록에서 5차 보간 쓰기 (`packages/NuriSystem/src/simulate.jl`)

1. `interpolate_record_state!(state, integrator, t, rhs)`:
   - `NuriODE.record_slopes_pending(integrator)`가 `false`이면 `NuriODE.record_state!`만 부른다.
   - `true`이면 모든 `rhs.internal_states`에 `save_recording_state!`를 부르고, `record_state!`를 `try`에서 부르고, `finally`에서 모두 `restore_recording_state!`를 부른다. 추가 우변 호출이 회로망의 시작값(내부 상태)을 바꾸면 기록 수에 따라 결과가 달라지기 때문이다 (047 B, `packages/NuriNetwork/test/recording.jl`).
2. `record_dense_outputs!`와 `record_dense_history!`의 기록 시각 보간 두 곳, `record_dense_history!`의 걸음 내부 이력 표본 세 곳(θ = 0.25, 0.5, 0.75)에서 `NuriODE.interpolate_state!` 대신 `interpolate_record_state!`를 쓴다. 걸음 오른쪽 끝의 `interpolate_state!`는 그대로 둔다.

### 바꾸지 않는 것

- BDF/NDF의 걸음, 보간, 결과 (A와 B는 결과를 비트 단위로 바꾸지 않는다).
- 고정 간격 풀이기와 공동 시뮬레이션 경로.
- 사건 위치 찾기, 감시 함수, 사건 수.
- DOPRI5의 걸음 크기 제어와 걸음 끝 상태. 예외: 과거 값을 기록하는 블록(지연, 주기 추정기)이 있는 시스템은 D.2의 걸음 내부 이력 표본이 5차가 되므로 지연값이 우변에 들어가 걸음 끝 상태도 바뀐다. 이것은 의도한 변화다 (Codex 질문, 2026-12-11). 시제품에서 DELAY 벤치마크의 DOPRI5 기준해 오차가 모두 줄었다: D1 1e-6 1.48e-5 → 4.47e-6, D2 1e-10 2.84e-9 → 1.73e-9, D3 1e-6 5.72e-5 → 1.97e-5.

## 기존 테스트 변경

- `packages/NuriSystem/test/dense_recording.jl` "밀집 기록 수와 우변 호출 수": DOPRI5는 `dense_calls <= 1.4 * sparse_calls`, BDF는 지금처럼 `1.2`. 반복문을 풀이기별 한계로 바꾼다. 주석에 이유를 쓴다: "DOPRI5 5차 기록 보간이 기록이 있는 걸음마다 우변을 2번 더 부른다 (050b, 사용자 결정 2026-12-11). 걸음 수가 기록 수와 무관함은 NuriODE `record_state!` 테스트가 확인한다."
- 다른 테스트의 기준값과 허용 오차는 바꾸지 않는다. 이 명세 모양의 시제품(`prototype.patch`, 환경 변수 없음)으로 전체 테스트를 돌리니 이 테스트 하나만 실패했다 (DOPRI5 344 → 440, 1.28배). 벤치마크 2697개는 모두 통과했고 BDF/NDF와 고정 간격 줄은 050과 같았다.
- 시제품의 구조 검사 건너뛰기 비율 (여유 조건 포함): 행성 기어 ST1, RV1, RV2, DP1, PG2의 BDF 1e-10, 1e-6, DOPRI5 1e-10에서 99.5~99.98%, 여유 조건 실패 0회.

## 단위 테스트

### NuriODE (`packages/NuriODE/test/dormand_prince_record.jl` 새 파일, `runtests.jl`에 더한다)

시험 문제: 조화 진동자 x₁′ = x₂, x₂′ = −x₁, x(0) = [1, 0], 정확해 [cos t, −sin t]. 우변이 호출 수를 `Ref{Int}`로 센다.

1. **한 걸음 보간 차수:** h = 0.1, 0.05, 0.025마다 `DormandPrince(relative_tolerance=1e-2, absolute_tolerance=1e-2, maximum_step_s=h)`로 한 걸음 간다. 걸음 크기가 h인지 확인한다. 내부 시각 θ = k/100 (k = 1…99)에서 정확해와의 최대 오차를 `dense_output!`와 `record_state!`로 잰다.
   - 관측 차수 (이웃한 h 두 쌍): `dense_output!` 4.8~5.2, `record_state!` ≥ 5.8.
   - 각 h에서 `record_state!` 오차 ≤ 0.1 × `dense_output!` 오차.
   - 시제품: dense 3.085e-9, 9.656e-11, 3.019e-12 (차수 5.00, 5.00). 5차 2.776e-10, 4.335e-12, 6.772e-14 (6.00, 6.00).
2. **걸음당 추가 호출 2번:** h = 0.2로 한 걸음 간 뒤 `record_slopes_pending`이 `true`. 걸음 안의 시각 10개에서 `record_state!`를 부르면 우변 호출이 정확히 2번 는다. 그 뒤 `record_slopes_pending`은 `false`. 다음 걸음 뒤 다시 `true`.
3. **강성 걸음은 4차 그대로:** x′ = −1000 (x − cos t), x(0) = 1, rtol 1e-3, atol 1e-6, t ∈ [0, 1]. 30걸음 동안 걸음마다 `dopri5_stiffness_estimate`와 중점의 두 보간을 비교한다. hρ > 0.5인 걸음에서 `record_state!` == `dense_output!` (비트 단위). 10번째 걸음부터 hρ > 0.5 (시제품 최소 3.23). 진동자(회전 행렬, ‖Av‖ = ‖v‖)의 hρ는 h와 같다 (상대 1e-10, 한 걸음 h = 0.1. 시제품 3.3e-13).
4. **기록이 걸음을 바꾸지 않음:** 같은 문제(진동자, rtol 1e-8, t ∈ [0, 10])로 적분기 두 개를 만든다. 하나는 걸음마다 `record_state!`를 시각 5개에서 부르고, 다른 하나는 부르지 않는다. 끝까지 모든 걸음의 시각과 상태가 비트 단위로 같다. 걸음 수도 같다.
5. **경계:** 걸음 오른쪽 끝에서 상태와 같다 (`==`). 범위 밖이면 `interpolate_state!`와 같은 `ArgumentError`. 걸음 전 시작 시각이면 초기 상태.
6. **사건 적분기:** `EventIntegrator`로 x′ = −x, x(0) = 1, t ∈ [0, 3], 감시 함수 g = x + 1 (교차하지 않음), rtol = atol = 1e-8을 끝까지 간다. 걸음마다 내부 시각 19개(θ = k/20)에서 정확해 exp(−t)와 비교한다.
   - DOPRI5: `record_state!` 최대 오차 ≤ `interpolate_state!` 최대 오차, 두 값이 비트 단위로 같지 않은 시각이 있다 (5차 경로를 탔다는 확인). 시제품 (감시 함수 x − 0.5): 1.61e-9 vs 2.03e-9.
   - BDF: 모든 시각에서 두 함수가 비트 단위로 같다.
   - 재설정 직후 사건 시각에서는 두 함수가 같다 (기존 `sawtooth_problem`, DOPRI5).
7. **할당 없음:** 자료를 구한 뒤 같은 걸음의 `record_state!`는 할당하지 않는다 (`@allocated == 0`, 한 번 부른 뒤 잰다).
8. **통계:** 기록 보간으로 우변을 2번 부른 뒤 `dopri5_statistics`의 우변 호출 수가 2 는다.

### NuriNetwork (`packages/NuriNetwork/test/`의 알맞은 파일, 예: `network_robustness.jl`)

1. `structural_support`: W = [1.0 1e-13; 1e-17 0.5; 0.0 2e-13]이면 지지 행은 [1, 2] (열 1의 기준 1e-12에서 행 1, 열 2의 기준 5e-13에서 행 2). W의 한 열이 모두 0이면 그 열은 행을 더하지 않는다.
2. 건너뛰기 (회로망 없이 `StructuralCheckCache`와 기존 시험 `block`, `work.modes`로). W = [1, −1, 1e-17]ᵀ/√2 (3 × 1), J = [1 2; 1 2; 5 7].
   - 처음 `structural_check_needed`는 `true`. `check_structural_null_with_skip!` 뒤 같은 J면 `false` (`skip_allowed`는 `true`).
   - J[1, 1]을 `nextfloat(1.0)`로 바꾸면 `true`.
   - 지지 밖 행 3만 [50 70]으로 바꾸면 `false`.
   - J = [1 2; 1 − 0.997e-9 2; 5 7]: 전체 검사는 통과한다 (|P| ≈ 0.705e-9 ≤ 1e-9 · w · 5). 여유 조건은 실패한다 (n = 3, 0.997e-9 > 1e-9 − 6e-12). 그래서 `skip_allowed`는 `false`이고 다음 호출에서 `structural_check_needed`는 `true`.
   - 같은 J로 두 번 불러도 할당하지 않는다 (`@allocated == 0`, 두 번째 호출).
3. 실패하는 J(기존 `dependent_jacobian`, W = [1, −1]ᵀ/√2)는 `check_structural_null_with_skip!`를 거쳐도 기존과 같은 `ArgumentError`를 던지고 `skip_allowed`는 `false`로 남는다.

### NuriSystem

- `dense_recording.jl`의 바뀐 테스트 (위).
- 기존 `packages/NuriNetwork/test/recording.jl` (기록 수 11 vs 많음, 결과가 같음)가 DOPRI5에서 통과해야 한다. 이 테스트는 바꾸지 않는다.

## 벤치마크

- 기존 벤치마크의 한계는 바꾸지 않는다. 모두 통과해야 한다.
- BDF/NDF와 고정 간격 줄은 050 결과와 비트 단위로 같아야 한다 (검수 에이전트가 비교한다).
- 새 벤치마크는 없다.

## 속도

- 검수 에이전트가 `benchmarks/compare/alternating_timing.jl planetary 10`을 실행한다. 모든 판정 쌍의 점별 중앙값 ≤ 1.0이 합격이다.
- DOPRI5 쌍이 있는 다른 묶음도 검수 에이전트가 확인한다 (시제품에서 모두 0.80 이하).
- 구현 에이전트는 `benchmarks/run.jl`만 실행한다.

## 허용 의존성

새 의존성 없음 (`LinearAlgebra`의 `inv`는 표준 라이브러리).

## 합격 기준

1. 위 단위 테스트를 모두 만들고 통과한다.
2. 전체 테스트(`Pkg.test()`)와 `benchmarks/run.jl`이 통과한다.
3. 환경 변수 스위치, 전역 가변 상태, `IdDict` 캐시가 없다. 보간 자료는 적분기의 필드에 둔다.
4. 새 함수(`record_state!`, `record_slopes_pending`, `dopri5_stiffness_estimate`, `structural_support`, `structural_check_needed`, `check_structural_null_with_skip!`)와 새 struct는 수식이나 규칙을 담은 docstring을 가진다.

## 범위 밖

- BDF 감시 함수 재계산(시간의 약 23%) 줄이기: 감시 함수가 대수 미지수 z에 기댈 수 있어 인터페이스를 바꿔야 한다.
- 고정 Jacobian (chord) Newton: 안전하지 않다 (050 문제 기록).
- 기록 시각 착지, 두 걸음 Hermite, Newton 수렴 예측 정지 (배경 3).
- BDF/NDF 기록 보간의 차수 올리기.

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 지지 행 비교 + 여유 조건으로 건너뛴다 | 비교만 하면 지지 밖 행이 바뀔 때 L_j가 바뀌어 판정이 뒤집힐 수 있다. 여유 조건이 있으면 증명된다 | 시제품은 비교만으로 99.9% 건너뜀, 결과 비트 단위 같음 |
| 1e-12 지지 기준 | 수치 영공간이 비선형 행에 1e-17 항을 남긴다. 1e-12는 그보다 크고 검사 한계 1e-9보다 1000배 작다 | 시제품 측정 |
| 5차 Hermite-Birkhoff (θ = 0, 1/3, 2/3, 1의 기울기) | 걸음 끝 두 기울기(FSAL)는 이미 있다. 추가 2번으로 한 차수를 올린다 | 한 걸음 차수 5.00 → 6.00 |
| hρ ≤ 0.5에서만 5차 | 강성 걸음은 4차 상태 오차가 기울기로 커진다 | SC1, K3가 한계 1.0에서 나빠짐 |
| 차분 형식 | 단항식 합산은 반올림으로 백래시 시험값 1e-12를 넘었다 (1.35e-12) | 시제품 |
| 추가 기울기를 기록 저장·복원 안에서 | 우변 호출이 회로망 시작값을 바꾸면 기록 수에 따라 결과가 달라진다 | 시제품의 기록 수 테스트 실패 |
| 017a 한계 DOPRI5 1.4배 | 5차 보간이 걸음마다 2번 더 부른다 (시제품 344 → 440 = 1.28배) | 사용자 결정 2026-12-11 |
| `interpolate_state!`는 그대로 | 한 걸음 API와 사건 위치 찾기의 기존 보간식 테스트를 지킨다. 기록 경로만 바꾼다 | `packages/NuriODE/test/stepping.jl` |
