# 028 — Simscape Foundation 벡터 신호 블록 6개와 State-Space 다입출력

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/026-physical-signal-blocks.md`(같은 형식의 이전 작업), `docs/problems/028-vector-signals.md`를 읽는다. 참고: `benchmarks/matlab/simscape_vector.m`(Simscape 시험 모델 V1), `benchmarks/matlab/simscape_vector_timing.m`(Simscape 속도 측정), `prototypes/028-vector/vector_prototype.jl`(블록, 모델 `build_v1()`, 기준해, B1 측정), `prototypes/028-vector/nuri_wp.jl`(속도 시험). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 짧은 이름, 한 줄 정의). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 014~027b의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation 물리 신호의 벡터 블록 6개를 더한다: PS Concatenate, PS Dot Product, PS Sum of Elements, PS Selector, PS Three-Element Demux, PS Vector Norm.
2. 기존 `StateSpace`를 다입출력으로 넓힌다 (PS State-Space의 B n×m, C p×n, D p×m).
3. 시험 모델 V1을 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### 벡터 신호의 표현 (문제 기록 028 1.1)

- NuriSystem의 연결은 포트마다 스칼라 하나다. 벡터·행렬 신호는 **연속한 스칼라 포트 묶음**이다. 행렬 r×c는 **열 우선 순서** (MATLAB `A(:)`)로 r·c개 포트에 펼친다. 벡터는 r×1 (열) 또는 1×r (행)이고 포트 순서는 같다.
- 블록은 입력 크기를 매개변수로 받는다. 연결 구조(`connect!`, CLI `[[connection]]`)는 바꾸지 않는다. 벡터 신호 하나를 잇는 것은 원소마다 잇는 것이다.

### 블록과 식 (Simscape R2026a 소스 `+foundation/+signal`, 보호되지 않은 파일)

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| PS Concatenate | `Concatenate` | `catColumns`가 거짓이면 O = [I1; I2] (세로, 열 수가 같아야 함), 참이면 O = [I1 I2] (가로, 행 수가 같아야 함) |
| PS Dot Product | `DotProduct` | O = dot(I1, I2) = Σ I1ₖ I2ₖ (같은 길이의 벡터) |
| PS Sum of Elements | `SumOfElements` | `sumAll`이 참이면 O = sum(I(:)) (스칼라). 아니면 MATLAB sum(I): 벡터(r×1, 1×c)는 스칼라, 행렬(r, c > 1)은 열 합 1×c |
| PS Selector | `Selector` | O = I(ix) (선형 번호, 1부터, 같은 번호 반복 가능) |
| PS Three-Element Demux | `ThreeElementDemux` | [a, b, c] = abc (입력 1×3, 출력 스칼라 3개) |
| PS Vector Norm | `VectorNorm` | O = √(dot(I, I)) |
| PS State-Space | 기존 `StateSpace` 넓히기 | E dx/dt = A x + B u, y = C x + D u. u 길이 m, y 길이 p |

- Vector Norm은 영벡터에서 꺾이지만 Simscape에 사건이 없다. Nuri도 사건을 두지 않는다 (V1의 v는 영벡터를 지나지 않는다).

### Simscape 모델 (`simscape_vector.m`, 2026-11-30, ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build_v1`과 같다) | 시간 | 출력 | Simscape 대 기준해 |
|---|---|---|---|---|
| V1 | a = sin 2πt + 0.5, b = 0.7 sin(2π 1.7 t + 0.3), c = 0.4 sin(2π 0.6 t + 1) − 0.2, 상수 1, −2, 0.5. bc = [b c], v = [a bc] (가로, 1×3), w = [1 [−2 0.5]] (가로), M = [Selector(v; [3 1]); bc] (세로, 2×2 = [c a; b c]), ab = [a; b] (세로). 출력: ThreeElementDemux(v) 3, Selector(v; [3 1]) 2, VectorNorm(v), DotProduct(v, w), SumOfElements(v), SumOfElements(M) 2 (열 합 [c + b, a + c]), SumOfElements(M; sumAll), StateSpace(A [0 1; −4 −0.8], B [0 0; 1 0.5], C [1 0; 0 1; 1 1], D [0 0; 0 0; 0.2 0], x0 [0.1; −0.2])(ab) 3 | 2 s | 14 | 정적 출력 2.4e-15, State-Space 6.3e-10 |

- Simscape Three-Element Demux가 행 벡터만 받아서 v를 행 벡터로 만들었다 (문제 기록 028 1.2). 행 벡터 출력은 Simulink Reshape로 펼쳐 저장했다 (1.3).
- 기준해 (`vector_prototype.jl`): 정적 출력은 닫힌 꼴. State-Space는 정현 입력의 특수해 x_p = Im(X e^{i(ωt+φ)}), X = (iωI − A)⁻¹ B eⱼ Aⱼ (상수 성분은 −A⁻¹ B eⱼ bias)와 e^{At} = e^{αt}[cos βt I + sin βt (A − αI)/β] (A의 고윳값 α ± iβ)로 x = x_p(t) + e^{At}(x0 − x_p(0)) (BigFloat 128비트).
- 파일: `benchmarks/data/vector_reference_V1.csv`, `benchmarks/data/simscape_vector_V1.csv` (열: t, 출력 14개).
- 상대 오차: 출력마다 (기록 101개의 최대 절대 오차) / (기준 최대 크기, 0이면 1)의 최대 (027과 같다).

## 구현할 것

1. 새 파일 `packages/NuriSystem/src/signal_vectors.jl`: 블록 6개. 모두 내보낸다. 키워드 생성자, docstring에 식·크기·단위. 모두 직통이 있고 상태와 사건이 없다.

| 블록 | 생성자 (기본값) | 입력 / 출력 개수 | CLI 종류와 키 |
|---|---|---|---|
| `Concatenate` | `Concatenate(; first_size=(1, 1), second_size=(1, 1), columns=false)` | r₁c₁ + r₂c₂ / 같음 | `concatenate`: `first_size` ([r, c]), `second_size`, `catColumns` |
| `DotProduct` | `DotProduct(; width=3)` | 2·width / 1 | `dot_product`: `width` |
| `SumOfElements` | `SumOfElements(; size=(3, 1), all=false)` | r·c / 위 규칙 (1 또는 c) | `sum_of_elements`: `size` ([r, c]), `sumAll` |
| `Selector` | `Selector(; width=1, indices=[1])` | width / length(indices) | `selector`: `width`, `ix` (배열) |
| `ThreeElementDemux` | `ThreeElementDemux()` | 3 / 3 | `three_element_demux` |
| `VectorNorm` | `VectorNorm(; width=3)` | width / 1 | `vector_norm`: `width` |

   - 검사 (`ArgumentError`, 영어 문장): 크기는 양의 정수; Concatenate 세로는 c₁ = c₂, 가로는 r₁ = r₂; width ≥ 1; Selector 번호는 1~width의 정수, 1개 이상.
   - `output_dependencies`를 정확히 정의한다 (출력마다 그 출력이 쓰는 입력 포트만): Concatenate와 ThreeElementDemux는 출력 k가 한 입력에, Selector는 출력 k가 입력 ix[k]에, SumOfElements의 열 합은 그 열의 입력에 의존한다. DotProduct, VectorNorm, sumAll은 모든 입력. 이유: 대수 루프 검출과 희소 구조가 원소 단위로 맞아야 한다 (026 1.7의 희소 직통 규칙과 같은 이유).
   - 출력 계산은 할당 없이 반복문으로 쓴다 (027b 2.9: 출력마다 할당하면 속도 판정이 실패했다).
2. **StateSpace 다입출력** (`signal_linear.jl`): `StateSpace(A, B, C, D; E=I, x0=nothing)`. B는 길이 n 벡터(단일 입력) 또는 n×m 행렬, C는 길이 n 벡터(단일 출력) 또는 p×n 행렬, D는 스칼라(단일 입출력), 길이 p 또는 m 벡터는 받지 않고 p×m 행렬. 크기 검사 `ArgumentError`. 직통은 D에 0이 아닌 원소가 있을 때다. **계산 순서:** 출력 yₚ = Σᵢ Cₚᵢ xᵢ를 먼저 더하고, 직통이 있으면 Σⱼ Dₚⱼ uⱼ를 더한다. 미분 dxᵣ = (Σ_c (E⁻¹A)ᵣ꜀ x꜀) + (Σⱼ (E⁻¹B)ᵣⱼ uⱼ). 단일 입출력에서 지금의 반복문과 같은 순서라서 기존 결과가 비트 단위로 같아야 한다 (문제 기록 028 1.4). CLI `state_space`의 `B`, `C`, `D`는 수, 배열, 행 배열의 배열을 받는다 (지금 형식 유지).
3. CLI (`case_solver.jl`의 `__init__`): 위 표의 종류.
4. 예제 `examples/system/ps_vector_signals.toml`: 모델 V1 (원소마다 `[[connection]]`), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 2, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다 (025 1.7): `benchmarks/bench_system_speed.jl`의 구조 검사 (새 예제 이름 목록에 `ps_vector_signals`를 더해 따로 `MersenneTwister(13)`), `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값" (State-Space 상태가 있어 실행된다), `packages/NuriNetwork/test/sparse_network.jl` (회로망 예제만).
5. 공용 파일 `benchmarks/vector_fixtures.jl`: V1 (패키지 블록, 블록 추가 순서와 이름은 시제품 `build_v1`과 같다. 시제품 `SineP(A, bias, f, φ)`는 `SineWave(; amplitude=A, bias, frequency_Hz=f, phase_rad=φ)`), 출력 행렬 (`v1_outputs` 순서), 기준·Simscape CSV 읽기, 상대 오차.
6. 속도 측정 `benchmarks/compare/vector_work_precision.jl`: 문제 V1, 방법 dopri5·bdf·ndf, m = 4, 6, ..., 48, 나머지는 026과 같다 (CSV 3 × 23 = 69줄).
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"vector"`: MATLAB 함수 `simscape_vector_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriSystem/test/signal_vectors.jl`, `runtests.jl`에 더한다)

1. 블록마다 입력·출력 개수와 직통. `output_dependencies`: Selector(width 3, [3 1])는 [[3], [1]], Concatenate((2, 1), (2, 1), 가로)는 출력 k가 입력 k, SumOfElements((2, 2))는 [[1, 2], [3, 4]].
2. 검사 오류: `Concatenate(; first_size=(2, 1), second_size=(1, 2))` (세로, 열 수 다름), `Concatenate(; first_size=(2, 1), second_size=(1, 1), columns=true)` (가로, 행 수 다름), `Selector(; width=3, indices=[4])`, `Selector(; width=3, indices=Int[])`, `DotProduct(; width=0)`, `SumOfElements(; size=(0, 2))`, `StateSpace([0.0 1; -4 -0.8], [0.0 0; 1 0.5], [1.0 0], [0.0 0 0])` (D 크기).
3. 정적 값 (`outputs!`): Concatenate 세로 [1; 2] + [3; 4] → 1, 2, 3, 4; 가로 (2, 1) + (2, 1)의 [1; 2], [3; 4] → 1, 2, 3, 4 (열 우선); 세로 (1, 2) + (1, 2)의 [1 2], [3 4] → 1, 3, 2, 4. SumOfElements (2, 2)의 1, 2, 3, 4 → 3, 7, sumAll → 10, (1, 3) → 스칼라. Selector [3, 1, 3] → u₃, u₁, u₃. DotProduct [1, 2, 3]·[4, 5, 6] = 32. VectorNorm [3, 4] = 5.
4. 기존 단일 입출력 StateSpace와 같은 매개변수를 행렬 형식 (B n×1, C 1×n, D 1×1)으로 준 블록이 026 P2의 결과와 `==`.
5. 모델 V1 (DOPRI5 rtol 1e-10, atol 1e-13): 기준해와 상대 오차가 B1 한계 안.
6. CLI 예제 (V1)가 fixture V1과 `==`. 새 CLI 종류마다 블록 하나짜리 TOML 사례 (입력은 `constant` 블록들)가 API 시스템과 `==`. `state_space`의 행렬 B, C, D 포함.

## 벤치마크 (`benchmarks/bench_signal_vectors.jl`, `run.jl`에 더한다, 줄 `VECTOR <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`)

| 검사 | 판정 |
|---|---|
| B1 기준해 | V1 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10. 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 8e-9 (시제품 최대 2.6e-9) |

B1 한계 (시제품 측정의 3배, 유효 숫자 1개로 올림): DOPRI5 2e-5, 3e-7, 4e-9; BDF 2e-5, 4e-7, 9e-9; NDF 2e-5, 4e-7, 9e-9. 시제품 측정: DOPRI5 5.13e-6, 7.52e-8, 1.29e-9; BDF 4.99e-6, 1.16e-7, 2.90e-9; NDF 5.56e-6, 1.31e-7, 2.69e-9. Simscape 차이: DOPRI5 1.5e-9, BDF 2.6e-9, NDF 2.4e-9.

## 허용 의존성

새 의존성 없음 (`LinearAlgebra`는 표준 라이브러리).

## 합격 기준

1. 단위 테스트 1~6, 벤치마크 B1~B2 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `vector_work_precision.jl`이 CSV를 쓴다 (69줄). 시제품 시험 실행을 판정 함수로 시험 MATLAB CSV와 비교하니 3개 쌍 모두 맞춘 점 15개, 시간 비 최대 0.19 (dopri5/ode45)였다. 속도 판정은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 묶음 4: PS Lookup Table 6개.
- 벡터 포트를 한 번에 잇는 CLI 문법 (원소마다 잇는다).
- 신호 크기 검사를 연결에서 하는 것 (Simscape는 컴파일에서 크기를 검사한다. Nuri는 블록 매개변수의 크기만 검사한다).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 벡터를 스칼라 포트 묶음으로 | 연결 구조와 사건·희소 구조 코드를 바꾸지 않는다. 블록 매개변수로 크기를 받으면 충분하다 | 문제 기록 028 1.1 |
| 행렬은 열 우선으로 펼침 | Simscape (MATLAB)의 `A(:)`, `reshape`와 같은 순서라서 Simscape 결과와 열 순서가 맞는다 | — |
| `output_dependencies`를 원소 단위로 | 묶음 블록의 직통을 모두로 두면 거짓 대수 루프와 넓은 희소 구조가 생긴다 | 026 1.7 |
| StateSpace 계산 순서를 지킴 | 덧셈 순서가 바뀌면 기존 출력이 마지막 자리에서 바뀐다 | 문제 기록 028 1.4 |
| B1 한계는 측정의 3배 | 023~027b와 같은 규칙 | 027b B1 |
