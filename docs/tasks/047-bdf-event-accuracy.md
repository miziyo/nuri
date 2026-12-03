# 047 — BDF·NDF 반올림 줄이기 (차이 형태)와 출력 기록이 풀이를 바꾸지 않게 하기

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/problems/046-synchronizer.md` (문제 0.7)를 읽는다. 참고:

- `prototypes/047-bdf-event-accuracy/notes.md`: 조사 경위와 측정.
- `prototypes/047-bdf-event-accuracy/experiment_difference_form.patch`: 검수 에이전트의 시험 고침 A (차이 형태).
- `prototypes/047-bdf-event-accuracy/experiment_record_restore.patch`: 시험 고침 B (기록 전후 저장·복원). 시제품이라 `deepcopy`로 할당한다. 구현은 아래 글대로 할당 없이 한다.
- `prototypes/047-bdf-event-accuracy/final_numbers.jl`: 새 테스트의 측정 스크립트.
- `prototypes/046-synchronizer/sy_nuri.jl`, `ds_nuri.jl`, `reference.jl`: 시험 모델.

시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다.

## 목표

1. BDF·NDF가 걸음마다 남기는 반올림 오차를 줄인다. 설정 (rtol)을 엄격하게 하면 오차가 계속 줄게 한다.
2. 출력 기록이 풀이 결과를 바꾸지 않게 한다 (기록 개수와 상관없이 같은 결과).

## 배경

### 결함 1: BDF 반올림 (046 문제 0.7)

- Synchronizer backlash 모델 SY2, DS2에서 BDF·NDF 오차가 rtol 1e-11 아래로 줄지 않았다 (DS2 BDF rtol 1e-12 6.6e-9). 그래서 046 시험 속도 측정의 한 점 (DS2 ndf/ode15s)이 1.28로 불합격했다.
- 매끄러운 구간에서도 같다: SY1 0~0.03 s (첫 사건 전) BDF 오차 한계 약 1e-13 (DOPRI5 1e-15). 시간이 지날수록 한계가 오른다 (걸음마다 쌓임).
- 원인: BDF가 과거 상태값 x_j (크기 |x|)에 큰 계수를 곱해 더한다. 예측값 (계수 합 1), 알려진 항과 Newton 잔차 (계수 합 0), 이력 재보간 (라그랑주 기저 합 1), 조밀 출력 (합 1)이 모두 그렇다. 큰 수끼리 지워져 걸음마다 |x| 기준의 반올림이 남는다. 엄격한 설정은 걸음이 많아 반올림이 더 쌓인다.
- SY2는 모델 자체가 민감하다 (이빨 정렬이 풀리는 순간, 처음 ω_H를 상대 1e-12 바꾸면 X1이 7.9e-10 바뀜, 791배. `sensitivity.jl`). 그래서 BDF의 작은 오차가 크게 보인다. 민감도는 고칠 대상이 아니다.

### 결함 2: 출력 기록이 풀이를 바꾼다

- 같은 설정의 SY1 (t_end 1.1 s) 끝 값이 기록 개수 (`n_steps` 11, 1100)에 따라 다르다: BDF rtol 1e-12 2.9e-11, NDF 5.6e-12, DOPRI5 1.7e-14.
- 원인: 기록 값을 계산할 때 (`record_dense_sample!` → `evaluate_all_outputs!`) 회로망을 기록 시각의 상태로 푼다. 그때 회로망 작업 공간의 Newton 시작값 `z`와 캐시가 바뀌고, 다음 풀이기 호출이 그 값에서 시작한다.

### 시험 고침의 효과 (`final_numbers.jl`, 두 고침 함께)

| 시험 | 고친 뒤 | 지금 (main) |
|---|---|---|
| SY1 기록 11개 대 1100개 끝 값 (BDF, NDF, DOPRI5 rtol 1e-12) | 모두 `==` | 2.9e-11, 5.6e-12, 1.7e-14 |
| DS2 BDF / NDF rtol 1e-12 기준해 오차 | 1.19e-10 / 1.39e-10 | 6.56e-9 / 4.57e-9 |
| SY2 BDF / NDF rtol 1e-12 | 5.43e-10 / 1.17e-9 | 9.53e-9 / 8.41e-9 |
| SY1 0~0.03 s 최대 (BDF, NDF × rtol 1e-10~1e-13) | 2.8e-14 | 7.8e-13 |
| 046 시험 속도 SY2, DS2 최대 (지금 판정 규칙) | 0.64 | 1.28 |

## 구현할 것

### A. BDF·NDF 차이 형태 (NuriODE)

모든 합을 최근 상태 x_n = `history[:, 1]`과의 차이로 쓴다. 계수의 합이 맞으므로 수학적으로 같은 식이다. 주석에 그 이유를 쓴다.

1. `predict_state!` (`bdf.jl`): x_pred = x_n + Σ_{j≥2} c_j (history[:, j] − x_n). (예측 계수의 합이 1이다.)
2. 알려진 항 (`known_history!`, `bdf_newton.jl`): `BDFWork`에 최근 상태 `base::Vector{Float64}` 필드를 더한다. `known_history!(work, coefficients, history)`가 `base = history[:, 1]`을 채우고 known = Σ_{j≥1} a_{j+1} (history[:, j] − base)로 쓴다 (j = 1 항은 0이라 j ≥ 2부터). 계수의 합이 0이라 원래 known = 이 값 − a₁ base다.
3. NDF의 κ 항 (`bdf.jl`의 `advance_bdf_step!`): known에 κγ (x_pred − base)를 더한다.
4. Newton 잔차 (`newton_correction!`): R = a (x − base) + known − h f(x), a = 앞 계수 (`leading`). x − base는 x가 base에 가까우므로 반올림이 거의 없다.
5. 고정 걸음 BDF (`bdf_fixed_step.jl`)도 새 `known_history!`를 쓴다.
6. 이력 재보간 (`reinterpolate_history!`, `bdf_history.jl`): 새 마디 값 = history[:, 1] + Σ_{source≥2} L_source (history[:, source] − history[:, 1]) (라그랑주 기저의 합이 1이다).
7. 조밀 출력 (`bdf_interpolate!`, `bdf_dense.jl`): y = last_history[:, 1] + Σ_{source≥2} L_source (last_history[:, source] − last_history[:, 1]).
8. 할당을 늘리지 않는다 (새 배열은 `BDFWork` 생성자에서 한 번 만든다).

`experiment_difference_form.patch`가 이 여덟 가지다 (docstring과 주석은 보강한다).

### B. 출력 기록 전후 저장·복원 (NuriSystem, NuriNetwork)

1. NuriSystem 블록 인터페이스에 두 함수를 더한다 (`block_interface.jl`, 기본은 아무것도 하지 않음):
   - `save_recording_state!(internal_state)`: 출력 기록 전에 풀이기 쪽 내부 상태를 저장한다.
   - `restore_recording_state!(internal_state)`: 기록 뒤에 되돌린다.
   기본 메서드는 모든 타입 (`nothing` 포함)에 대해 `nothing`을 돌려준다. docstring에 "출력 기록은 풀이 결과를 바꾸면 안 된다"는 이유를 쓴다.
2. `record_dense_sample!` (`simulate.jl`): `evaluate_all_outputs!` 전에 모든 `rhs.internal_states`에 `save_recording_state!`를, 기록을 `recorded`에 복사한 뒤에 `restore_recording_state!`를 부른다. 다른 기록 경로 (`record_indexed_sample!`, `record_dense_history!`의 출력 기록)는 `record_dense_sample!`을 거치므로 따로 고치지 않는다. 과거 값 기록 (`record_history_sample!`)은 풀이의 일부라 바꾸지 않는다.
3. NuriNetwork (`algebraic_solve.jl`, `sparse_algebraic_solve.jl`, 메서드는 `network_block.jl`):
   - `NetworkWorkspace`와 `SparseNetworkWorkspace`에 저장용 필드를 더한다: `saved_z`, `saved_cached`, `saved_cache_time_s`, `saved_cache_x`, `saved_cache_u`, `saved_cache_modes` (생성자에서 같은 크기로 만든다).
   - 저장: `z`, `cached`, `cache_time_s`, `cache_x`, `cache_u`, `cache_modes`를 저장용 필드로 복사한다. 복원: 거꾸로 복사한다. 모드, 분해, 줄인 식 (`reduction`)은 건드리지 않는다.
   - `SparseNetworkWorkspace`는 안쪽 조밀 작업 공간 (`dense`)이 있으면 그것도 저장·복원한다.
   - 할당이 없어야 한다 (`copyto!`와 필드 대입만).
4. `experiment_record_restore.patch`는 같은 동작을 `deepcopy`로 한 시제품이다.

## 기존 테스트 변경

사용자 결정 (2026-12-03): 아래 기준값을 새 값으로 바꾼다.

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/sparse_network.jl` 373행 | `maximum(abs, sparse - dense) <= 1e-10` | `<= 1e-11 * maximum(abs, dense.outputs["grid"])` (값 최대 400 → 4e-9) | 시험 고침에서 4.7e-10 (값 315, 상대 1.5e-12). BDF Newton은 수정량이 허용치의 1%이면 멈추므로 두 선형 풀이의 차이는 rtol 1e-8에서 3e-8까지 가능하다. 지금 한계는 우연히 지켜졌다 |
| `packages/NuriNetwork/test/synchronizer.jl` 560~561행 사건 수 (DOPRI5 rtol 1e-10) | DS3 50 | 아래 "새 사건 수" 표 | 링이 경계에 힘 없이 쉬는 곳의 경계 사건 ±1 (045 문제 2.3) |
| `packages/NuriNetwork/test/synchronizer.jl` 583행 | `length(sparse_result.events) == length(dense_result.events)` | `abs(length(sparse_result.events) - length(dense_result.events)) <= 1` | 같은 이유 (시험 고침: 30 대 29, 52 대 51). 출력 차이 한계는 그대로 |
| `benchmarks/bench_synchronizer.jl` B3 사건 수 | 046 표 | 아래 "새 사건 수" 표 | 같은 이유 |
| `benchmarks/bench_synchronizer.jl` B4 SI3, SI4 BDF | 16 | 15 | DOPRI5와 같아짐 |

새 사건 수 (rtol 1e-10. 검수 에이전트가 두 시험 고침을 함께 넣은 벤치마크에서 확인, `prototypes/047-bdf-event-accuracy/trial_bench.log`와 같은 실행):

| 모델 | DOPRI5, BDF, NDF | 046 값 | B3에서 검사하는 방법 |
|---|---|---|---|
| SY1 | 47, 47, 47 | 47, 47, 47 | 셋 |
| SY2 | 55, 55, 55 | 55, 55, 55 | 셋 |
| SY3 | 29, 30, 45 | 29, 39, 44 | DOPRI5만 (046과 같음) |
| SY4 | 44, 45, 44 | 44, 45, 44 | DOPRI5만 (046과 같음) |
| SY5 | 30, 30, **31** | 30, 30, 30 | 셋 |
| SY6 | 12, 12, 12 | 12, 13, 12 | DOPRI5만 (046과 같음) |
| DS1 | 50, **51**, 50 | 50, 50, 50 | 셋 |
| DS2 | 63, 63, 63 | 63, 63, 63 | 셋 |
| DS3 | **51**, 50, 50 | 50, 50, 50 | 셋 |

- 단위 테스트 `synchronizer.jl` 560~561행 (DOPRI5 rtol 1e-10): DS3 50 → 51. 나머지는 그대로다.
- B4 (DOPRI5, BDF): SI1 43, 43 / SI3 15, **15** / SI4 15, **15** / DY1, DY2 12, 12 / DY4, DY5 27, 27 (굵은 글씨가 바뀐 값, 046은 16).

나머지 기준값과 허용 오차는 바꾸지 않는다. 다른 테스트가 실패하면 구현을 고치고, 고칠 수 없으면 보고서의 "질문"에 적고 멈춘다.

## 단위 테스트

### NuriODE (`packages/NuriODE/test/`에 새 파일 `bdf_difference_form.jl`, `runtests.jl`에 더한다)

1. 같은 식: 무작위가 아닌 고정 이력 (N = 3, q = 1~5, 성분 크기 1e6 근처와 1 근처를 섞음)에서 새 `known_history!`의 known − a₁ base와 옛 식 Σ a_{j+1} history[:, j]의 차이 ≤ 1e-9 · max|history| (반올림 범위). 예측값, 재보간, 조밀 출력도 옛 식과 같은 방식으로 비교한다 (≤ 1e-12 · max|history|).
2. 반올림: x₁' = cos t, x₁(0) = 1e6, x₂' = −0.35 x₂, x₂(0) = 1, [0, 2] s. BDF와 NDF rtol 1e-14 (atol 1e-17)에서 |x₁ − (1e6 + sin 2)| ≤ 2e-8, |x₂ − e^(−0.7)|/e^(−0.7) ≤ 2e-12. (검수 측정: 고친 뒤 4.1e-9, 5.8e-10 / 5.5e-13, 4.4e-13. 지금 2.9e-8, 3.9e-8.)

### NuriSystem (`packages/NuriSystem/test/`의 알맞은 파일 또는 새 파일 `record_independence.jl`)

3. 기본 메서드: `save_recording_state!(nothing)`과 `restore_recording_state!(nothing)`이 `nothing`을 돌려준다.

### NuriNetwork (`packages/NuriNetwork/test/recording.jl` 새 파일, `runtests.jl`에 더한다. 모델은 `benchmarks/synchronizer_fixtures.jl`의 SY1, SY2, DS2)

4. 기록 개수와 상관없음: SY1을 t_end 1.1, `n_steps` 11과 1100으로 BDF, NDF, DOPRI5 (rtol 1e-12, atol 1e-15) 풀면 끝 시각의 회로망 출력이 `==`로 같다. 희소 (`linear_solver=:sparse`)도 BDF로 같은 검사.
5. 저장·복원: `NetworkWorkspace`와 `SparseNetworkWorkspace`에서 저장 → `z`와 캐시 필드를 바꿈 → 복원하면 원래 값과 `==`. 저장과 복원의 할당이 0 바이트 (`@allocated`, 두 번째 호출).
6. 반올림 회귀 (046 문제 0.7): 기준해 CSV (`synchronizer_reference_<이름>.csv`) 대비 출력 상대 오차 (B1 지표). DS2 BDF rtol 1e-12 ≤ 4e-10, NDF ≤ 5e-10. SY2 BDF ≤ 2e-9, NDF ≤ 4e-9 (측정의 3배를 유효 숫자 1개로 올림. 지금 6.6e-9, 4.6e-9, 9.5e-9, 8.4e-9).
7. 매끄러운 구간: SY1 t_end 0.03 (`n_steps` 30), BDF와 NDF × rtol 1e-10, 1e-11, 1e-12, 1e-13 (atol 1e-3 rtol)의 ω_H, ω_R (출력 1, 3행) 오차가 DOPRI5 rtol 1e-13 (atol 1e-16) 해 대비 max|차| / max(max|기준|, 1) ≤ 9e-14 (측정 최대 2.8e-14의 3배. 지금 7.8e-13).

## 벤치마크

새 벤치마크 파일은 없다. 기존 벤치마크의 BDF·NDF 줄 값이 반올림 수준으로 바뀐다 (한계 안). 바뀌는 사건 수는 위 "기존 테스트 변경" 표다.

## 속도

- 구현은 시제품보다 느려지면 안 된다. 차이 형태는 걸음마다 뺄셈 몇 개를 더한다.
- 검수 에이전트가 번갈아 측정한다: synchronizer 3회차 (시험 최대 0.64), 그리고 BDF를 많이 쓰는 기존 측정 하나 (cone 또는 electrical)로 다른 모델의 속도가 그대로인지 본다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~7 통과. 루트 `Pkg.test()` 통과.
2. 벤치마크 모두 통과. 바뀐 사건 수가 위 표와 같다.
3. 기존 CLI 예제 출력: BDF·NDF 예제의 값이 반올림 수준으로 바뀔 수 있다. 보고서에 바뀐 예제와 최대 상대 변화를 적는다.

## 범위 밖

- 경계 사건 ±1 자체를 없애는 고침 (링이 경계에 힘 없이 쉬는 곳의 사건 쌍): 045 문제 2.3, 다른 작업.
- SY2의 모델 민감도 (791배).
- 속도 판정 규칙 (포락선 규칙): 이 고침으로 필요 없어졌다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 차이 형태 | 수학적으로 같은 식이고 반올림만 준다. SY1 매끄러운 구간 한계 1e-13 → 5e-15, DS2 rtol 1e-12 55배 | 이 작업 |
| 기록 전후 저장·복원 (Newton 시작값과 캐시만) | 기록이 풀이를 바꾸면 결과가 `n_steps`에 기대고 정확도가 들쭉날쭉해진다. 매번 0에서 시작하면 Newton 반복이 늘어 느려진다. 모드와 분해는 기록이 바꾸지 않는다 | 이 작업 (`NURI_COLD_START` 시험) |
| 사건 수 기준값을 새 값으로 | 경계 사건은 반올림에 따라 ±1 움직인다. 출력 값은 한계 안이다 | 사용자 결정 2026-12-03 |
| 판정 규칙은 그대로 | 고친 뒤 지금 규칙으로 합격 (최대 0.64) | 사용자: 원인을 해소해야 한다 |
| 기각: Newton 최소 두 번, 걸음 키우는 최소 비율 1.5·2.0 | 효과 없음 | 이 작업 |
