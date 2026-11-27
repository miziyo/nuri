# 019 — 회로망의 종속 상태 줄이기

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/017b-electrical-network.md`(회로망 핵심), `docs/problems/017-electrical-diode.md`의 1.18·1.37을 읽는다. 참고 시제품은 `prototypes/019-dependent-states/reduction_check.jl`이다. 시제품은 코드 규칙을 따르지 않고 `LinearAlgebra.svd`, `qr`을 쓴다. 패키지는 아래 1절의 순수 Julia 분해를 쓴다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~018의 규칙은 그대로 둔다.

## 목표

1. 회로망의 대수 야코비안 J = ∂F/∂z가 특이하면 지금은 "singular network equations" 오류로 멈춘다 (017b). 원인은 종속 상태다: 병렬 커패시터(r = 0)는 v₁ = v₂, 가운데 절점에 다른 것이 없는 직렬 인덕터는 i₁ = i₂. 묶음 2의 기계 부품에서는 한 절점의 두 질량, 직렬 스프링, 기어로 묶인 관성이 같은 일을 만든다 (문제 기록 017 1.18).
2. 이 작업은 선형 회로망(모드마다 J가 일정)에서 종속 상태를 수치 지수 줄이기로 푼다. 기계 부품은 다음 작업에서 이 핵심 위에 더한다.
3. J가 정칙인 회로망의 결과는 비트 단위로 바뀌지 않는다.

## 배경

### 방법 (시제품 `reduction_check.jl` 머리 주석)

선형 모드의 회로망: F(z; x, u, t) = J z + b(x, u, t) = 0, 상태 미분 ẋ = D z + d(x, u, t) (D = ∂ẋ/∂z).

1. J의 왼쪽 영공간 W (n × r, Wᵀ J = 0)를 구한다. 그러면 c(x, u, t) = Wᵀ b(x, u, t) = 0은 z가 없는 숨은 제약이다 (예: 병렬 커패시터에서 v₁ − v₂ = 0).
2. J의 행 r개를 지우고 그 자리에 제약의 시간 미분을 넣는다: Wᵀ (B_x (D z + d) + b_t) = 0 (B_x = ∂b/∂x, b_t = ∂b/∂t). 그러면 z가 정해진다.
3. 제약은 ẋ에 대해 선형이므로 RK와 선형 다단계 방법이 c를 정확히 지킨다 (반올림만 남는다). 그래서 종속 상태가 벌어지지 않는다.

### 시제품 측정 (2026-11-27, 끝 시각 상태의 상대 오차, atol = 1e-3 rtol)

| 회로 | 종속 | DOPRI5 (1e-6 / 1e-8 / 1e-10) | BDF | NDF |
|---|---|---|---|---|
| (가) 1 V − 1 Ω − (1 µF ‖ 2 µF), r = 0, 6 µs | 1 | 7.4e-8 / 8.4e-10 / 9.6e-12 | 9.7e-7 / 2.7e-8 / 6.8e-10 | 9.3e-7 / 2.5e-8 / 6.9e-10 |
| (나) 1 V − 1 Ω − L₁ 1 mH − L₂ 2 mH, g = 0, 6 ms | 1 | 5.9e-8 / 8.6e-10 / 9.6e-12 | 9.7e-7 / 2.7e-8 / 6.8e-10 | 9.3e-7 / 2.5e-8 / 6.9e-10 |
| (다) 1 V − 10 Ω − (L₁ + L₂) − (C₁ ‖ C₂), 2 ms | 2 | 2.1e-7 / 2.7e-9 / 2.8e-11 | 1.4e-6 / 5.4e-8 / 1.4e-9 | 1.5e-6 / 4.7e-8 / 1.3e-9 |
| (라) 교류 2 V 50 Hz ‖ 1 kΩ ‖ 1 µF (r = 0), 13 ms | 1 | 3.1e-7 / 3.0e-9 / 7.1e-11 | 1.1e-5 / 1.5e-7 / 3.3e-9 | 2.4e-6 / 1.6e-7 / 4.8e-9 |

- 기준: (가) v = 1 − e^{−t/τ}, τ = R(C₁ + C₂). (나) i = 1 − e^{−tR/(L₁+L₂)}. (다) 같은 값의 L = 3 mH, C = 3 µF 직렬 RLC 닫힌 해. (라) v_C = V sin(2π f t).
- 두 종속 상태는 모든 자리까지 같았다.
- 시제품은 (라)의 b_t를 중앙 차분으로 구했다. 패키지는 원천의 해석적 시간 미분을 쓴다 (2절).

## 구현할 것

### 1. `NuriCore`: 열 피벗 QR (새 파일 `qr_column_pivoted.jl`)

```julia
null_space(A::AbstractMatrix; relative_tolerance=1e-10) -> Matrix{Float64}   # A v = 0의 바탕 (열이 바탕 벡터)
```

- 알고리즘: Householder QR, 열 피벗(남은 열 중 2-노름이 가장 큰 열을 고른다), A P = Q R. 계수 k는 |R_kk| > relative_tolerance · |R_11|인 대각 성분 수다. 영공간 바탕은 P [−R₁₁⁻¹ R₁₂; I]의 열이다 (R₁₁은 k × k 윗삼각, 뒤 대입으로 푼다). 열마다 2-노름을 1로 맞춘다.
- `A`가 모두 0이면 바탕은 단위 행렬이다. 정칙이면 열 0개짜리 행렬을 돌려준다.
- docstring에 A P = Q R, 계수 판정식, 바탕 식을 적는다. 내보낸다.

### 2. `NuriNetwork`: 부품 인터페이스 더하기 (`component_interface.jl`)

```julia
time_derivative!(dF, component, view, p, mode)   # 기본: 아무것도 하지 않음
```

점 p에서 부품 잔차의 시간 편미분 ∂F/∂t를 dF에 누적한다 (`add_equation!`, `add_flow!`와 같은 위치·부호). `ACVoltageSource`의 식 행은 F = (e₊ − e₋) − A sin(ωt + φ)이므로 ∂F/∂t = −A ω cos(ωt + φ)를 그 식 행에 더한다. `ACCurrentSource`의 흐름량은 q = −A sin(ωt + φ)이므로 ∂q/∂t = −A ω cos(ωt + φ)를 `evaluate_through_source!`와 같은 방법(+ 포트에 더하고 − 포트에 뺌)으로 더한다. DC 원천과 다른 부품은 기본값(0)이다.

### 3. `NuriNetwork`: 종속 상태 줄이기 (새 파일 `dependent_states.jl`)

새 모드에서 처음 분해할 때 (선형 회로망은 모드마다 한 번, 017b의 재사용 규칙과 같다):

1. 열과 행을 크기로 맞춘다: 행 i를 maxⱼ |J_ij|로 나누고, 그다음 열 j를 maxᵢ |Ĵ_ij|로 나눈다 (0인 행·열은 1로 나눈다). Ĵ = R J C.
2. W₀ = `null_space(Ĵᵀ)`, W = R W₀ (원래 J의 왼쪽 영공간: Wᵀ J = W₀ᵀ R J = W₀ᵀ Ĵ C⁻¹ = 0). r = W의 열 수.
3. r = 0이면 017b의 LU 경로를 그대로 쓴다 (비트 단위로 같아야 한다).
4. r > 0이고 회로망이 비선형(`block.linear == false`)이면 `ArgumentError`를 던진다: `"dependent states in nonlinear networks are not supported (t = …): …"` (문장 끝에 기존 `singular_network`의 모드 목록을 붙인다).
5. 행렬을 유한 차분(단위 섭동 1.0, 선형이므로 정확)으로 만든다: B_x = ∂b/∂x (z = 0에서 F의 x 섭동), D = ∂ẋ/∂z (`state_derivatives!`의 z 섭동), B_u = ∂b/∂u (u 섭동).
6. 입력 의존 검사: ‖Wᵀ B_u‖_max > 1e-12 · max(1, ‖W‖_max ‖B_u‖_max)이면 `ArgumentError("dependent states driven by inputs are not supported (input derivatives are unknown)")`.
7. 지울 행: `null_space`와 같은 열 피벗 QR을 Wᵀ에 적용해 처음 r개의 피벗 열 번호를 지울 행으로 한다. 남긴 행 K.
8. 줄인 행렬 A_red = [J[K, :]; Wᵀ B_x D]를 `NuriCore.factorize_lu!`로 분해한다. 이 분해가 특이하면 (지수 3 이상 같은 경우) 기존 `singular_network` 오류를 던진다.
9. 일관성 검사: c = Wᵀ b(x, u, t)에서 |c_k| > 1e-9 · max(1, Σ_j |W_jk| |b_j|)인 k가 있으면 `ArgumentError("inconsistent dependent states at t = …")`. 이 검사는 처음 모드를 정할 때와 모드가 바뀐 뒤 첫 풀이에서 한다.

풀이 (매 `solve_network!`, 캐시 규칙은 017b와 같다): b = F(0; x, u, t), d = ẋ(0; x, u, t), b_t = `time_derivative!` 누적값. 오른쪽 변 [−b[K]; −Wᵀ (B_x d + b_t)]로 z를 푼다. 비선형 회로망과 r = 0은 기존 경로다.

- 작업 공간(`NetworkWorkspace`)에 W, K, B_x, D, 분해를 담는 필드를 더한다. 할당은 새 모드의 준비에서만 하고, 매 풀이는 할당 0 B를 지킨다 (017b 성능 요구).
- 감시 함수, 출력, 사건은 같은 z를 쓴다.

## 단위 테스트

`packages/NuriCore/test/` (새 파일 `qr_column_pivoted.jl`):
1. 3 × 3 계수 2 행렬 [1 2 3; 2 4 6; 1 0 1]: 영공간 열 1개, ‖A v‖ ≤ 1e-14, ‖v‖ = 1.
2. 5 × 5 정칙 행렬 (예: 대각 우세): 열 0개. 0 행렬 3 × 3: 단위 행렬. 4 × 6 무작위(시드 고정) 행렬: 열 2개, ‖A V‖ ≤ 1e-12.

`packages/NuriNetwork/test/` (새 파일 `dependent_states.jl`):
3. 배경의 (가)~(라)를 NetworkBlock + `simulate` (DOPRI5 rtol 1e-10, atol 1e-13)로 풀어 끝 상태가 닫힌 해와 상대 3e-11 (가·나), 1e-10 (다), 3e-10 (라) 안에서 같고, 종속 상태 쌍이 1e-13 안에서 같다.
4. (가)의 r = 1e-3 Ω 판(정칙)은 017b 경로를 쓴다: 작업 공간의 종속 수가 0이다. 끝 상태가 r = 0 판의 닫힌 해와 상대 2e-3 안이다 (r/R = 1e-3의 효과, DOPRI5 1e-10). 비트 단위 불변은 합격 기준 2(기존 벤치마크 줄)가 확인한다.
5. 오류: (i) 병렬 커패시터 처음 전압 1 V와 0 V → "inconsistent dependent states". (ii) `ControlledVoltageSource`(입력) 양단의 r = 0 커패시터 → "driven by inputs". (iii) 지수 다이오드가 있는 회로의 병렬 커패시터 (r = 0) → "nonlinear networks are not supported".
6. 모드 의존: 1 V − 1 Ω − 절점 a, a − C₁ (1 µF, r = 0) − 접지, a − 이상 다이오드 − b, b − C₂ (2 µF, r = 0) − 접지. 두 커패시터 0 V에서 시작하면 다이오드가 처음부터 켜진다 (017b 시작 탐침). v_a = v_b = 1 − e^{−t/(3 µs)}와 상대 1e-9 안 (DOPRI5 1e-10, 6 µs).

7. **기존 테스트 변경 (017b `packages/NuriNetwork/test/assembly.jl`의 "4. 종속 상태에서 특이 오류").** 다섯 회로는 그대로 두고, 테스트 집합 이름을 "4. 종속 상태 처리 (019)"로 바꾸고 기대 결과를 아래로 바꾼다 (BDF 1e-8, t_end = 10 ms, 기존과 같다). 이 변경은 명세가 허락한 기존 테스트 변경이다.
   - (가) 병렬 커패시터 r = 0: 오류 없이 풀린다. 전압 센서의 끝 값이 1 V와 1e-6 안.
   - (나) 1 V 전압원에 바로 붙은 r = 0 커패시터 (처음 0 V): `ArgumentError`, 메시지에 "inconsistent dependent states".
   - (다) 직렬 인덕터: 오류 없이 풀린다 (이 회로는 출력이 없으므로 예외가 없는 것만 확인한다).
   - (라) 전류원과 병렬인 g = 0 인덕터 (처음 0 A, 전류원 1 mA): `ArgumentError`, "inconsistent dependent states".
   - (마) 이상 다이오드와 병렬인 r = 0 커패시터: 오류 없이 풀린다 (다이오드 켜짐 모드에서 v_C = 0 제약, 처음 0 V이므로 일관).

## 벤치마크

새 파일 `benchmarks/bench_dependent_states.jl`. 줄은 `DEPENDENT <회로> <방법> rtol=<값> relative=<오차> dependents=<r>` 형식이다. 기존 줄은 글자 하나도 바뀌지 않는다.

| 검사 | 판정 |
|---|---|
| B1 (가)~(라) × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol = 1e-3 rtol) | 상대 오차 ≤ 시제품의 3배 (아래 표). 종속 수 (가)·(나)·(라) 1, (다) 2 |
| B2 시간 (보고만) | (가)~(다)를 같은 값의 단일 부품 회로(C = 3 µF, L = 3 mH)와 같은 방법·허용 오차로 풀 때 시간 비. 판정하지 않는다 |

B1 한계 (상대 오차):

| 회로 | DOPRI5 (1e-6 / 1e-8 / 1e-10) | BDF | NDF |
|---|---|---|---|
| (가), (나) | 2.3e-7 / 2.6e-9 / 3e-11 | 3e-6 / 8.2e-8 / 2.1e-9 | 2.8e-6 / 7.6e-8 / 2.1e-9 |
| (다) | 6.2e-7 / 8.1e-9 / 8.5e-11 | 4.3e-6 / 1.6e-7 / 4.1e-9 | 4.5e-6 / 1.4e-7 / 4e-9 |
| (라) | 9.4e-7 / 9e-9 / 2.2e-10 | 3.3e-5 / 4.5e-7 / 9.9e-9 | 7.2e-6 / 4.8e-7 / 1.5e-8 |

## 허용 의존성

새 의존성 없음. `LinearAlgebra`는 테스트의 비교(예: `norm`)에만 쓴다. 분해는 1절의 순수 Julia 구현이다.

## 합격 기준

1. 단위 테스트 1~7과 벤치마크 B1이 통과한다. B2 표를 보고서에 적는다.
2. `benchmarks/run.jl`의 기존 줄과 기존 CLI 예제 출력이 글자 하나도 바뀌지 않는다.
3. 루트 `Pkg.test()`가 통과한다.
4. 기존 회로망 시간 측정이 느려지지 않는다 (검수 에이전트: `alternating_timing.jl electrical 10` 합격, 우변 할당 0 B 유지).

## 범위 밖

- 비선형 회로망의 종속 상태 (위 4번 오류). 필요한 묶음(3, 4)에서 한다.
- 입력이 만드는 제약 (입력의 시간 미분이 없다). Simscape도 이 경우 입력 미분을 요구한다.
- 모드가 바뀔 때 서로 다른 상태가 이어지는 경우 (전하 나눔 같은 충격). 위 9번 오류.
- 기계·회전·열·자기 부품 (다음 작업).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 수치 지수 줄이기 (영공간 + 미분 제약) | 분야와 부품 종류를 모르고도 같은 방법으로 질량, 스프링, 기어, 커패시터의 종속을 푼다 | 017 1.18: 다섯 가지 종속 회로가 모두 같은 특이 J를 만들었다 |
| 상태를 줄이지 않고 미분 제약을 넣음 | 상태 번호와 블록 인터페이스가 바뀌지 않는다. RK·다단계 방법이 선형 불변량을 지키므로 벌어짐이 없다 | 시제품: 종속 쌍이 모든 자리까지 같음 |
| 크기 맞춤 뒤 열 피벗 QR로 계수 판정 | 기계 부품은 값의 크기가 10⁻³~10⁶으로 다르다. 피벗 LU는 작은 피벗을 0과 구분하지 못한다 | 017 1.25 (순수 Julia 분해 요구) |
| 비선형 회로망은 오류 | 비선형이면 W, B_x, D가 점마다 바뀌어 비용과 검증이 커진다. 묶음 2 부품은 모두 선형이다 | — |
