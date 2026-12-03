# 044 — 회로망 풀이 견고성: 비선형 회로망의 종속 상태, 겹친 잠김, 묶인 포트의 충격량 되맞춤, detent Newton 걸음, cone 뒤 멈춤 반올림 진입

먼저 `AGENTS.md`, `docs/tasks/019-dependent-states.md`(종속 상태 줄이기: 왼쪽 영공간 W, 미분한 제약), `docs/tasks/031-hard-stop-impact.md`(충격량 되맞춤 `impulse_reset!`), `docs/tasks/032-driveline-clutches.md`(마찰 클러치 잠김), `docs/tasks/034-cone-clutch.md`(`ConeClutch{:conserving}` 연결 모드), `docs/tasks/037-detents.md`(detent 법칙)를 읽는다. 참고: `prototypes/044-network-robustness/experiment_core.patch`(검수 에이전트의 시험 고침. 디버그 출력 (`NURI_DEBUG_NULL`)은 옮기지 않는다. 동작은 이 명세의 글을 따른다), `prototypes/044-network-robustness/repro.jl`(재현 시험 R1~R5), `prototypes/044-network-robustness/double_lock.m`(Simscape 병렬 잠김 시험), `prototypes/046-synchronizer/notes.md`("044 시험 결과": 결함을 찾은 경위).

## 목표

다음 작업 (046 Synchronizer: Dog Clutch + Cone Clutch + Translational Detent를 안쪽 마디로 묶은 합성 블록)을 손으로 조립하면 다섯 곳에서 막힌다. 다섯 결함을 일반 규칙으로 고친다. 모두 지금 오류로 끝나는 경우만 바꾸고, 지금 풀리는 회로망의 결과는 바꾸지 않는다 (예외: detent Newton 걸음 제한으로 바뀌는 DETENT 줄, 아래 합격 기준).

## 배경 (`prototypes/046-synchronizer/notes.md` 표 A~E)

- A. detent의 tanh 마찰 때문에 회로망이 비선형이면, 잠긴 클러치가 두 관성을 묶을 때 "dependent states in nonlinear networks are not supported"로 끝난다. 숨은 제약 (ω_H = ω_R)은 일차이고 비선형 부분 (tanh)과 섞이지 않는다.
- B. 클러치 둘이 병렬로 함께 잠기면 (Synchronizer의 dog와 cone, 병렬 Fundamental 둘) 선형 회로망에서도 "singular network equations"로 끝난다. 잠김 제약 두 개가 같은 식이라 왼쪽 영공간의 한 조합은 Wᵀ F ≡ 0 (상태 계수 0)이고, 토크 나눔이 정해지지 않는다. Simscape (`double_lock.m`)는 토크를 똑같이 나눈다 (둘 다 −9.36 N·m) 그리고 한쪽이 자기 한계를 넘으면 그쪽만 풀린다.
- C. 다른 잠긴 부품이 포트를 이미 묶은 상태에서 부품이 잠기려 하면 (충격량 되맞춤), 단위 충격량에 대한 상대 속도 기울기가 0이라 "impulse reset needs inertia at the component ports"로 끝난다. 이때 상대 속도는 이미 목표 (0)다.
- D. TranslationalDetent의 마찰 r_f F_pk tanh(4v/v_thr)이 포화된 구간 (|4v/v_thr| 큼)에서 기울기는 μ_v (0.1 N·s/m)뿐이다. 마디 속도를 detent 식 하나가 정하면 (Synchronizer의 cone이 빈 구간일 때 안쪽 마디) Newton이 v = +50과 −50을 오가며 수렴하지 않는다.
- E. `ConeClutch{:conserving}`가 위치 0 (빈 구간과 뒤 멈춤의 경계)에서 시작하면, 시작 시험점에서 반올림 위치 (−6e-57 m)로 뒤 접촉 모드에 들어간다. 그 뒤 위치 0에서 재시작해 떠나는 교차를 잃고, 링이 앞으로 가는 동안 뒤 멈춤 힘 k x + c v가 남는다.

## 구현할 것

### A. 비선형 회로망의 종속 상태 (`dependent_states.jl`, `algebraic_solve.jl`)

1. `prepare_dependent_states`에서 비선형 회로망 오류를 없앤다.
2. 비선형 회로망이면 준비할 때 Wᵀ B_x를 두 섭동 크기 (지금의 단위 섭동과 1e-3 섭동을 1e-3로 나눈 값)로 구하고, 최대 차이가 1e-6 max|Wᵀ B_x|를 넘으면 `ArgumentError("dependent states whose constraint is nonlinear in the states are not supported (t = $t): $labels")`. (`labels`는 `network_mode_labels`.)
3. 새 함수 `solve_nonlinear_dependent_states!(work, block, point, reduction)`: 줄인 식

       F_keep(z) = 0,   W_sᵀ (B_x ẋ(z) + b_t) = 0,   Vᵀ z = 0 (B가 있을 때)

   을 Newton 반복 (최대 200번, 기존 `group_step_scale`과 수렴 판정 `scale == 1 && max|Δz| ≤ 1e-12 max(1, max|z|)`)으로 푼다. Jacobian은 [J_keep(z); W_sᵀ B_x D; Vᵀ]이고 (D = ∂ẋ/∂z, 준비 때 값) 반복마다 다시 분해한다. 수렴하지 않으면 기존과 같은 `ConvergenceError("network Newton iteration did not converge at t = $t")`.
4. 반복마다 Wᵀ J(z)가 0인지 확인한다 (W는 준비 때의 왼쪽 영공간 전체). 열마다 |Σ_r W_rc J_r,col| > 1e-9 (max_r |W_rc|)(max_r |J_r,col|)이면 `ArgumentError("dependent states whose constraint depends on algebraic unknowns are not supported (t = $t): $labels")`.
5. `solve_network!`: 줄임이 있으면 선형 회로망은 지금처럼 `solve_dependent_states!`, 비선형 회로망은 `solve_nonlinear_dependent_states!`를 부른다.

### B. 겹친 제약 (`dependent_states.jl`)

1. 준비할 때 C = Wᵀ B_x (k × 상태 수)에서 상태 계수가 0인 조합 α (Cᵀ α = 0, `NuriCore.null_space(transpose(C))`, k × m)를 찾는다. m = 0이면 지금과 같다.
2. m > 0이면 상태 제약 조합 W_s = W · null_space(transpose(α)) (N × (k − m))만 미분한 제약 행에 쓴다. 지울 행은 지금처럼 W 전체의 피벗 k개다.
3. 줄인 행렬의 앞부분 [J_keep; W_sᵀ B_x D] ((N − m) × N)의 오른쪽 영공간 V (N × m)를 구하고 행 Vᵀ z = 0을 더한다 (오른쪽 변 0). V의 열 수가 m이 아니면 `singular_network`.
4. V의 절점 성분 (z의 앞 절점 수만큼, 절점 수 = 모든 view의 `nodes` 최댓값)이 max |V_node| > 1e-9 max |V|이면 `singular_network` (땅에 연결되지 않은 섬은 지금처럼 오류). 내부 미지수 (토크, 반력)만 정해지지 않을 때만 허용한다.
5. `DependentStateReduction`에 W 전체 (A의 검사용)와 Vᵀ (m × N)를 더한다. `reduced_coefficients!`, `solve_dependent_states!`, `solve_nonlinear_dependent_states!`가 Vᵀ 행을 쓴다.
6. docstring에 규칙과 이유 (Simscape와 같은 균등 분배)를 쓴다.

### C. 묶인 포트의 충격량 되맞춤 (`impulse_reset.jl`)

`velocity_slope`의 크기가 1e-12 max(1, |v_before|, |v_unit|) 이하이면 (v_unit = 단위 충격량 뒤 상대 속도):
- |목표 − v_before| ≤ 1e-9 max(1, |목표|, |v_before|)이면 충격량 0으로 진행한다 (상태는 snapped 위치만 바뀐다. 그 뒤 `resolves_after_reset`과 `mode_after_reset`은 지금과 같다).
- 그 밖은 지금 오류 ("impulse reset needs inertia at the component ports").

`check_impulse_response(block, response)`의 문턱을 1e-12 max(max|response|, max|free_rates|)로 바꾼다 (`free_rates`는 같은 함수의 자유 모드 상태 미분 ẋ_free. 인자로 넘긴다). 이유: 포트가 묶이면 응답 S 자체가 반올림 수준 (최대 1.8e-15)이라 지금 문턱 (1e-12 max|S| = 1.8e-27)에서는 비관성 상태의 반올림 잡음 (1.7e-18)이 "impulse reset would change non-inertial states" 오류를 낸다 (검수 측정: 손 조립 Synchronizer SY3 BDF rtol 1e-6, Double-Sided DS1 NDF rtol 1e-8, DS3 DOPRI5 rtol 1e-6). 응답이 실제로 비관성 상태를 바꾸면 그 크기는 응답 크기와 같은 차수라 계속 오류다.

### D. detent Newton 걸음 제한 (`detents.jl`)

`newton_step_scale(component::MechanicalDetent, view, p, step)`: a = 4 v/v_thr (v = 지금 상대 속도), Δa = 4 Δv/v_thr (Δv = Newton이 더할 상대 속도 변화 = −(step 포트1 − step 포트2)). a Δa ≥ 0이면 1. |Δa| ≤ max(2, |a| − 1)이면 1. 그 밖은 max(2, |a| − 1)/|Δa|. 이유를 주석에 쓴다.

### E. cone 뒤 멈춤 반올림 진입 (`cone_clutch.jl`)

`cone_next_link_mode`에서 빈 구간 (l = 0)의 감시 2 (뒤 멈춤에 닿음)는 링 속도 dir · v_S < −1e-12 m/s일 때만 −1 (뒤 접촉)로 간다. 그 밖은 0에 남는다. docstring 또는 주석에 이유 (시작 시험점의 반올림 위치)를 쓴다.

### 단위 테스트 (`packages/NuriNetwork/test/network_robustness.jl`, `runtests.jl`에 더한다)

`repro.jl`의 모델을 쓴다.
1. R1 (A): 잠긴 Fundamental 클러치로 묶인 관성 둘 + `RotationalDetent()` + 토크 2 sin(10t)이 관성 0.15 하나 + 같은 detent와 같다: NDF rtol 1e-10 (atol 1e-13), t_end 2, 기록 21개, ω 최대 상대 차이 ≤ 1e-8. DOPRI5 rtol 1e-10도 같은 한계.
2. R2 (B): τ 20, 30, 60 N·m. NDF rtol 1e-9 (atol 1e-12), t_end 1. 끝 ω_A, ω_B가 Simscape 값 (20: 53.883575, 53.883575. 30: 81.2326311, 80.1210118. 60: 563.3516, 76.0775526)과 상대 1e-6 안. τ 20에서 ω_A = ω_B (차이 ≤ 1e-12 max(1, |ω|)).
3. R3 (B, C): 미끄러지는 Fundamental 둘 (tK 2, tP 3; tK 1, tP 1.5)이 한계를 더한 클러치 하나 (tK 3, tP 4.5)와 같다: NDF rtol 1e-10, t_end 1, ω_A와 ω_B 최대 차이 ≤ 1e-12. DOPRI5, BDF도 같은 한계.
4. R4 (A~E 함께, D가 없으면 SY1, SY2가 0.64 s에서 Newton 실패): Synchronizer 손 조립 (`prototypes/046-synchronizer/sy_nuri.jl`의 `sy_system`과 `sy_detent` (중심 매듭 없는 `:tlu` 12점 detent)를 테스트 파일에 옮긴다. 하중은 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (2 s)). dog 모델 clutch, backlash, dynamicmodal 셋. NDF rtol 1e-8 (atol 1e-11), t_end 3, 기록 3001개. 오류 없이 돌고 끝 ω_H, ω_R가 Simscape 끝 값과 상대 1e-5 안: clutch (0.0259716893, 0.00354979956), backlash (0.0144185845, 0.00454571568), dynamicmodal (0.0258236113, 0.003532848). (검수 에이전트의 시험 고침: 상대 차이 최대 2.4e-7.)
5. R5 (B 제한): `ArgumentError`이고 메시지에 "singular network equations"가 있다.
6. 병렬 dog와 cone (선형): `FrictionDogClutch(; shift_linkage=:conserving, ring_hub_gap_m=0.005, initial_engaged=true, initial_position_m=0.0145)`와 `ConeClutch(; shift_linkage=:conserving, initial_state=:locked, initial_position_m=0.0035, linkage_viscous_N_s_m=0.0)`를 관성 0.05 (5 rad/s), 0.1 (5 rad/s) 사이에 병렬 (dog H = h, R = r; cone B = r, F = h), 질량 1 kg (s, 힘 100 N), 질량 0.1 kg (sc, 힘 300 N), 감쇠 0.3 (r − 기준). NDF rtol 1e-8, t_end 0.5: 오류 없이 돌고 끝 ω_H = ω_R.
7. A 검사 오류: `check_structural_null`이 W = [1, −1]/√2, J = [1 0; 0 2]이면 오류, J = [1 1; 1 1]이면 오류 없음 (함수를 직접 부른다. 이름이 다르면 같은 뜻의 함수).
8. D 직접 검사: `TranslationalDetent()`, 상대 속도 50 m/s 점에서 Δv = −100 (Newton step의 포트 1 성분 +100)이면 scale = max(2, 4000 − 1)/8000 = 0.499875. Δv = −0.01이면 1. Δv = +10이면 1.
9. E 직접 검사: `ConeClutch(; shift_linkage=:conserving)`, l = 0, 감시 2, 위치 −1e-60, v_S = 0 → 모드의 연결 부분 0. v_S = −0.1 → −1.
10. C 문턱: `prototypes/046-synchronizer/ds_nuri.jl`의 `ds_system("clutch")`를 NDF rtol 1e-8 (atol 1e-11), t_end 3, `n_steps` 3000으로 풀면 오류가 없다 (고치기 전: "impulse reset would change non-inertial states"). 끝 ω_HA가 Simscape 0.0432495184와 상대 1e-5 안.

## 기존 테스트 변경

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/dependent_states.jl` 46~49행 | RC + `ExponentialDiode` (직렬 저항 0)가 "dependent states in nonlinear networks are not supported" 오류 | 오류 없이 돌고, 두 커패시터 전압이 같다 (차이 ≤ 1e-12) | A로 지원한다 |
| `packages/NuriNetwork/test/cone_clutch.jl` 95~96행 | `next_mode(linked, cone_clutch_mode(2, 0), 2, nothing, nothing) == cone_clutch_mode(2, -1)` | 같은 검사를 링 속도가 음수인 점 (예: v_S = −0.1 m/s, 위치 −1e-6 m)으로 한다. 기대값은 그대로 (2, −1) | E 규칙이 점의 링 속도를 본다 (`nothing` 점에서는 계산할 수 없다) |

그 밖의 기존 테스트와 기준값, 허용 오차는 바꾸지 않는다. 검수 에이전트의 시험 고침으로 `Pkg.test()`는 이 두 검사만 실패했다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 새 단위 테스트 통과, 루트 `Pkg.test()` 통과.
2. 벤치마크 2324줄 통과. 기존 줄 중 바뀌는 줄은 `prototypes/044-network-robustness/expected_benchmark_changes.diff`의 줄이고 (D 때문인 DETENT rtol 1e-6 줄), 그 값과 같아야 한다 (실행 시간 값 제외). 다른 줄이 바뀌면 보고서에 적는다.
3. 기존 CLI 예제 출력 불변.

## 범위 밖

- Synchronizer, Double-Sided Synchronizer 블록과 합성 부품 방법: 046.
- D3 (사건 재시작 δ 안의 교차): 045에서 다시 다룬다 (Synchronizer 손 조립의 느슨한 허용치에서 cone이 간격 경계에 붙는 결함).
- 희소 경로 (`sparse_algebraic_solve.jl`)의 종속 상태: 지금처럼 오류.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 비선형 회로망의 종속 상태를 Wᵀ J(z) = 0 검사와 함께 허용 | 숨은 제약은 잠김 같은 일차 관계이고 비선형 부분은 W 밖에 있다. 검사가 실패하면 지금처럼 오류 | 019 (선형만) |
| 겹친 잠김은 Vᵀ z = 0 (균등 분배) | Simscape `double_lock.m`이 균등 분배하고 한계를 넘는 쪽만 푼다. R2의 τ 30, 60에서 Nuri 끝 값이 Simscape와 1.7e-8 안 | — |
| V에 절점 성분이 있으면 오류 | 땅에 연결되지 않은 섬 (전위가 정해지지 않음)을 조용히 풀면 안 된다 | — |
| 기울기 0이고 이미 목표면 충격량 0 | 포트가 다른 잠김으로 묶여 상대 속도가 이미 0이다. 운동량은 바뀌지 않는다 | 031 되맞춤 |
| detent 걸음 제한 | 포화 구간의 Newton 순환을 끊는다. 수렴한 Newton에서는 쓰이지 않는다 | 017 다이오드 `newton_step_scale` |
| cone 뒤 멈춤 진입에 속도 조건 | Simscape는 s < 0 (엄격)일 때만 뒤 접촉이다. 반올림 위치로 들어가면 떠나는 교차를 잃는다 (D3) | 041 반올림 미끄럼 규칙 |
