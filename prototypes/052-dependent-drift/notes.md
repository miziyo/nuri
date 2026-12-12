# 052 BDF·NDF 종속 상태 어긋남: 조사 기록 (2026-12-12)

모든 스크립트는 저장소 루트에서 `julia --project=. prototypes/052-dependent-drift/<파일>`로 실행한다.
시제품은 `@eval`로 패키지 함수를 덮어쓴다. 코드 규칙을 따르지 않는다.

## 1. 현상 (051a 문제 0.9)

- 051a 속도 CSV에서 느슨한 허용치의 BDF·NDF 5점이 "inconsistent dependent states"로 멈췄다:
  SL1 BDF 3.16e-5, SL1 NDF 1e-4, SL1 NDF 3.16e-5, ST1 BDF 1e-5, VE2 NDF 1e-4.
- 모드를 다시 준비할 때 `check_state_constraints`가 |Wᵀ r(x, z=0)| > 1e-9 max(1, scale)을 본다. 속도 0 사건에서는 scale이 0에 가까워 절대 1e-9 문턱이 된다.
- 051 CD1 (모드 없음)도 rtol 1e-4에서 출력의 제약 어긋남이 상대 1.4e-10 (BDF), 4.9e-10 (NDF)이다. 모드가 없어 검사가 돌지 않을 뿐이다.

## 2. 원인 확인 (`diagnose.jl`, `diagnose.log`)

기호: C = W_sᵀ ∂r/∂x (회로망 모드 준비 때의 상태 제약 계수, `reduction.constraint_states`). 회로망의 ẋ는 C ẋ = 0을 만족한다 (CD1에서 |C f| / (|C| |f|) = 8e-17, `correction_projection.jl`의 변형으로 잼).

- BDF 해 (Newton 고정점)는 C x를 보존한다. 예측값과 이력은 계수 합이 1인 조합이고 C f = 0이기 때문이다.
- Newton은 허용치까지만 수렴한다. 남은 반복 오차가 C 방향 성분을 가지면 C x가 걸음마다 조금씩 바뀐다.
- 차분 Jacobian의 C J는 0이어야 하지만 반올림 잡음으로 |C J| / (|C| |J|) = 2e-6 ~ 2e-5다. 그래서 Newton 수정량이 C 방향 성분을 가진다.
- 시험: 차분 Jacobian을 J ← J − Cᵀ (C Cᵀ)⁻¹ C J로 투영했다 (Newton 행렬만 바뀌고 고정점은 같다).

| 경우 | 투영 전 | 투영 뒤 |
|---|---|---|
| 실패 5점 | 모두 "inconsistent dependent states" (모드 준비 검사 최대 2e-9) | 모두 풂, 사건 수 맞음 (7, 7, 7, 17, 2), 검사 최대 2.7e-13 |
| 기준해 상대 오차 | — | SL1 BDF 3.16e-5 7.40e-5, SL1 NDF 1e-4 3.00e-4, SL1 NDF 3.16e-5 8.01e-5, ST1 BDF 1e-5 5.31e-5, VE2 NDF 1e-4 1.81e-4 |
| 상태의 제약 어긋남 max \|C x\| / (\|C\| \|x\|) | 최대 6.0e-10 | 최대 2.1e-15 |
| SL1 BDF 1e-6, 1e-8, VE1 BDF 1e-4 오차 | 4.629e-6, 7.810e-8, 2.225e-4 | 같음 (유효 숫자 4자리) |
| CD1 BDF 1e-4 / NDF 1e-4 / BDF 1e-6 오차 | 9.70e-5 / 1.49e-4 / 2.82e-6 | 6.82e-5 / 1.49e-4 / 2.82e-6 |

## 3. 버린 방법: Newton 수정량 투영 (`correction_projection.jl`, `.log`)

- δ ← δ − Cᵀ (C Cᵀ)⁻¹ C δ (Newton 수정량을 투영)는 크게 나빴다: 8점 모두 "inconsistent dependent states", CD1 BDF rtol 1e-6 오차 0.71.
- 이 방법은 Newton의 고정점을 바꾼다 (P M⁻¹ R = 0이 R = 0과 같으려면 C R = 0이어야 한다). 측정한 C R의 상대 크기는 3.6e-3이었다. 원인을 끝까지 밝히지는 않았다. Jacobian 투영은 고정점을 바꾸지 않으므로 이쪽을 택한다.

## 4. 전체 벤치마크, 첫 시제품 (7절의 결함이 있음. 고친 결과는 8절)

- 투영은 `NuriSystem.simulate`의 BDF·NDF 풀이 안에서만, 회로망 상태가 전체 상태와 같은 크기일 때만 켰다 (시제품 제한. 구현은 블록 범위로 전체 C를 만든다).
- 3044개 통과. Jacobian 투영 9164번. 희소 구조 밖으로 나간 값 최대 0 (연결된 회로망의 상태 행은 같은 열 집합을 가진다).
- 바뀐 줄은 549개 수치 줄 + MODAL_PROBE 7개 + SYNCHRONIZER_INIT 5개, 모두 BDF·NDF다. DOPRI5 줄과 종속 상태가 없는 모델의 줄은 그대로다.
- 바뀐 값의 비 (새/옛): 중앙값 1.00, 범위 0.76 ~ 1.89 (최악 SY2 BDF rtol 1e-8 simscape 1.89, SG1 bdf 1e-6 1.69). 모든 한계를 지킨다.
- 사건 수가 바뀐 줄 3개: SY2 BDF rtol 1e-8 53 → 55, SY3 BDF rtol 1e-8 31 → 32, SY3 NDF rtol 1e-10 31 → 32. 모두 링이 경계에 힘 없이 쉬는 알려진 사건이다 (045 문제 2.3, 046 문제 0.5). 벤치마크는 이 모델의 DOPRI5 사건 수만 본다.

## 5. CD1 출력 어긋남 (`cd1_output.jl`)

max |0.2 ω_1 + ω_3| / max |ω_1| (출력 기록):

| 방법 | 투영 전 | 투영 뒤 |
|---|---|---|
| BDF rtol 1e-4 | 1.416e-10 | 2.033e-16 |
| NDF rtol 1e-4 | 4.873e-10 | 3.969e-16 |
| BDF rtol 1e-6 | 1.319e-12 | 4.269e-16 |

## 6. NuriODE 단위 시험 시제품 (`invariant_unit.jl`)

ẋ₁ = g, ẋ₂ = −g, ẋ₃ = x₁ − x₃, g = −10 (x₁ − x₂) + cos 3t, x(0) = (1, 0.25, 0), t ∈ [0, 5]. 불변량 x₁ + x₂ = 1.25, C = [1 1 0].
`jacobian!`이 J[1, 1]에 섭동 p를 더한 틀린 Jacobian을 준다 (C J ≠ 0). max |x₁ + x₂ − 1.25|:

| p | 방법 | 투영 없음 | 투영 |
|---|---|---|---|
| 0 | BDF 1e-4, NDF 1e-4, BDF 1e-8 | 1.3e-15, 1.3e-15, 3.8e-15 | 같음 (걸음 수 81, 78, 296 같음) |
| 0.5 | BDF 1e-4, NDF 1e-4, BDF 1e-8 | 9.9e-7, 2.9e-6, 3.2e-11 | 6.7e-16, 8.9e-16, 3.6e-15 |
| 5 | BDF 1e-4, NDF 1e-4, BDF 1e-8 | 3.1e-5, 8.0e-5, 3.5e-9 | 2.0e-15, 2.2e-15, 3.1e-15 |

## 7. 첫 시제품의 결함과 고침 (`check_points.jl`, `check_points.log`)

- 첫 시제품은 C를 "마지막으로 준비한 reduction"의 전역 값으로 썼다. 회로망은 종속 상태가 있는 모드에서만 reduction을 만들고, 없는 모드에서는 `reduction = nothing`이다 (`factorize_network!`). 그래서 종속 상태가 없는 모드에서도 지난 모드의 C로 Jacobian을 깎았다.
- 증상: 047 회귀 시험 DS2 BDF rtol 1e-12가 1.06e-10 → 4.67e-10 (한계 4e-10), NDF 1.92e-10 → 4.99e-10. 차분 하한을 0.5~2배 바꿔도 투영 쪽이 늘 3~10배 나빴다 (잡음이 아니라 체계적).
- 고침: C를 현재 작업 공간의 `reduction`에서 읽는다 (명세 B, C와 같다). `reduction === nothing`이면 투영하지 않는다.
- 고친 뒤: DS2, SY2 rtol 1e-12 값이 투영 전과 같다 (1.063e-10, 1.917e-10, 1.251e-9, 9.766e-10). 실패 5점과 CD1 값은 2절, 5절과 같다. 투영 153번, 구조 밖 값 0.
- 4절의 전체 벤치마크 수치는 첫 시제품의 것이다. 고친 시제품의 수치는 8절에 적는다.

## 8. 고친 시제품의 전체 벤치마크 (`bench_diff.txt`)

- 3044개 통과. 투영 2068번, 구조 밖 값 최대 0.
- 바뀐 줄 194줄 (값 355개), 모두 BDF·NDF: BRAKE 3, CLUTCH 10, CONE 5, DOG_CLUTCH 6, FRICTION_DOG_CLUTCH 1, GEARS 80, GEARS_LOAD 27, MODAL_DOG_CLUTCH 2, PLANETARY 48, SLIDER 5, SYNCHRONIZER 7.
- 새/옛 비: 0.874 ~ 1.688, 중앙값 1.000. 가장 나쁜 값: SG1 bdf rtol 1e-6 1.688 (한계 안), RV2 NDF 1.50.
- 사건 수가 바뀐 줄 없음. DOPRI5 줄과 종속 상태가 없는 모델의 줄은 그대로다.
- 첫 시제품의 4절 결과 (549개, 사건 수 변화 3개)는 7절의 결함 때문이었다.
