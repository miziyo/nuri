# 006b — 남은 문제의 정리 (001~006 전체)

먼저 `AGENTS.md`를 읽는다. 특히 "코드 규칙"의 모든 항목을 읽는다.

## 목표

검수에서 "남은 문제"로 기록한 항목을 모두 없앤다. 대상은 저장소의 모든 `.jl` 파일이다
(`packages/*/src/`, `packages/*/test/`, `test/`, `benchmarks/`, `bin/`).

**수치 결과와 공개 API는 바꾸지 않는다.** 동작 변경은 아래 항목 6 하나뿐이다.
독자는 수치해석을 배우는 엔지니어다. 이 독자가 모든 줄을 읽는다.

## 고칠 것

### 1. 부정을 감싼 조건

`if !(...)` 형태를 모두 없앤다. 조건을 직접 쓴다.

```julia
if !(k > 0)                      →  if k <= 0
if !(length(a) == length(b))     →  if length(a) != length(b)
if !(haskey(table, key))         →  if !haskey(table, key)
if !(n isa Integer && n >= 1)    →  if !(n isa Integer) || n < 1
if !(isfinite(t) && t > 0)       →  if !isfinite(t) || t <= 0
```

- 복합 조건은 드모르간 법칙으로 푼다. 풀어 쓴 조건은 원래 조건과 정확히 같은 경우에 참이어야 한다.
- **주의:** `!(x > 0)`과 `x <= 0`은 `x`가 `NaN`일 때 다르다. 원래 코드가 `NaN`을 거부했으면 고친 코드도 거부해야 한다. 이 경우에는 `if !isfinite(x) || x <= 0` 또는 `if isnan(x) || x <= 0`처럼 쓴다. 해당하는 검사마다 `NaN` 입력 테스트를 1개 추가한다.
- 타입 검사 하나의 부정(`!(x isa T)`)과 함수 호출 하나의 부정(`!haskey(...)`, `!isempty(...)`)은 허용한다.

### 2. 논리값과의 비교

`== false`와 `== true`를 모두 없앤다. `isempty(x) == false`는 `!isempty(x)`로 쓴다.
`while isempty(pending) == false`는 `while !isempty(pending)`으로 쓴다.

### 3. docstring

001~005의 docstring은 모두 같은 틀(`수식:` / `인자와 단위:` / `반환값:` / `오류:`)을 기계적으로 채웠다. 다시 쓴다.

```julia
"""
    solve_tridiagonal(lower, diagonal, upper, rhs) -> Vector{Float64}

Thomas 알고리즘으로 삼중대각 연립방정식을 푼다.

    lower[i-1] x[i-1] + diagonal[i] x[i] + upper[i] x[i+1] = rhs[i]

# 인자
- `lower`: 아래 대각 (길이 N-1)
- ...

피벗이 0이면 `ArgumentError`를 던진다.
"""
```

- 첫 줄은 공백 4칸으로 들여 쓴 함수 서명이다. 타입의 docstring은 생성자 서명을 쓴다.
- 그다음은 한두 문장의 요약이다.
- 수식은 공백 4칸으로 들여 쓴 독립된 줄에 쓴다. 문장 속 백틱 안에 수식과 설명을 섞지 않는다.
- 인자 목록에는 단위를 적는다. 인자가 하나이고 뜻이 분명하면 목록을 생략한다.
- 반환값과 오류는 말할 내용이 있을 때만 쓴다.
- 다음과 같은 빈 문장을 모두 지운다: "별도의 오류 조건은 없다", "별도의 유효성 검사는 없다", "필드 변환 오류 외 별도 검사는 없다", "직접 생성하지 않는다. 오류: 추상 타입에는 생성자가 없다".
- 006에서 쓴 docstring은 이미 이 형식에 가깝다. 규칙에 어긋나는 부분만 고친다.

### 4. 타입 검사 사슬을 다중 디스패치로

`packages/NuriSystem/src/thermal_network.jl`과 `thermal_network_block.jl`은 부품 타입을 `if component isa ... elseif ...` 사슬로 구분한다. 이것을 부품 타입별 메서드로 바꾼다.

- 부품의 성질은 타입별 작은 함수로 정의한다. 예: `node_count(::ThermalResistor) = 2`, `node_count(::ThermalComponent) = 1`, `is_temperature_source(::FixedTemperature) = true`.
- 블록 조립은 부품 타입별 메서드 하나씩으로 나눈다. 예: `add_to_assembly!(assembly, component::ThermalResistor, nodes)`. 각 메서드는 그 부품의 정의 식을 주석으로 가진다. 조립 중간 값은 이름 있는 가변 구조체 하나에 모은다 (함수 안에서만 쓴다).
- 출력 종류(`TemperatureOutput`, `HeatFlowOutput`)도 같은 방법으로 나눈다.
- 메서드는 `thermal_components.jl`의 해당 부품 정의 아래 또는 조립 파일에 모은다. 한 곳을 고른다.
- 합격 조건: 이 두 파일에 부품 타입 또는 출력 타입에 대한 `isa`가 없다.
- 새 부품 타입을 추가하는 사람이 기존 함수를 고치지 않고 메서드만 추가하면 되는 구조가 목표다.
- 조립된 행렬과 벡터의 값, 절점 순서, 상태 순서, 입력·출력 포트 순서는 바뀌지 않는다. 부동소수점 연산의 순서도 바뀌지 않는다.
- 케이스 파일의 입력 검증(`nodes isa AbstractVector`, `value isa String` 등)은 그대로 `isa`를 쓴다.

### 5. "왜"를 설명하는 주석

현재 주석은 "무엇을 하는가"를 말한다. 아래 목록의 원리를 해당 코드 바로 위에 주석으로 설명한다. 주석 하나는 2~5줄이다. 이미 설명이 있으면 부족한 부분만 보탠다.

| 파일 | 설명할 원리 |
|---|---|
| `NuriCore/src/errors.jl` | L2 오차에 셀 크기 가중치를 쓰는 이유(격자를 바꿔도 같은 적분량을 비교한다). 관측 차수 식이 `E ≈ C h^p` 가정에서 나오는 과정. |
| `NuriCore/src/dense_solve.jl` | 피벗팅이 없으면 생기는 문제(0 또는 작은 피벗으로 나누면 반올림 오차가 커진다). 계산량이 `O(N³)`인 이유. |
| `NuriHeat/src/tridiagonal.jl` | 피벗팅 없이도 안전한 조건(대각 지배). 계산량이 `O(N)`인 이유. |
| `NuriHeat/src/steady.jl` | 유한체적법이 에너지를 보존하는 이유(한 면의 열유속을 두 셀이 같은 값으로 쓴다). 경계 면 계수가 `2k/dx`인 이유(셀 중심에서 경계까지의 거리가 `dx/2`). |
| `NuriHeat/src/time_integrators.jl` | `θ`의 뜻(새 시각의 식과 옛 시각의 식의 가중 평균). 세 기법의 정확도 차수와 그 이유(Crank-Nicolson은 시간 중심이라서 2차). |
| `NuriHeat/src/transient.jl` | 좌변 행렬과 우변의 구성. 양해법의 안정 한계 `dt <= ρc dx²/(2k)`와 이 한계를 넘으면 생기는 현상. 음해법이 연립방정식을 풀어야 하는 이유. |
| `NuriSystem/src/ode_methods.jl` | Heun: 예측 기울기와 수정 기울기의 평균. RK4: 네 기울기의 뜻과 가중치 `1/6, 1/3, 1/3, 1/6`(Simpson 공식과 같다). 각 기법의 차수. |
| `NuriSystem/src/execution_order.jl` | 출력 계산에 순서가 필요한 이유. 적분기가 순환을 끊는 이유. 대수 루프를 이 방법으로 계산할 수 없는 이유. |
| `NuriSystem/src/simulate.jl` | 블록 상태를 하나의 벡터로 잇는 이유(중앙 적분기 하나가 모두 적분한다 = 모델 교환). 미분을 구하기 전에 출력을 먼저 계산하는 이유. RK 단계마다 출력을 다시 계산하는 이유. |
| `NuriSystem/src/thermal_network_block.jl` | 대수 절점을 먼저 푸는 이유. `G`가 대칭인 이유. 온도가 across 변수이고 열유량이 through 변수라는 뜻. 떠 있는 절점에서 `G_aa`가 특이 행렬이 되는 이유. |

주석은 사실만 쓴다. 확신이 없는 수학적 주장은 쓰지 않는다.

### 6. `observed_order`의 입력 검사 (유일한 동작 변경)

`NuriCore.observed_order(spacings, errors)`는 인접한 두 격자 간격이 같으면 0으로 나누어 `Inf` 또는 `NaN`을 반환한다. 다음 경우에 `ArgumentError`를 던지게 한다.

- 격자 간격 중 하나가 양수가 아니거나 유한하지 않다.
- 인접한 두 격자 간격이 같다.

각 경우의 테스트를 추가한다. 기존 호출의 결과는 바뀌지 않는다.

### 7. 그 밖의 규칙 위반

작업 중에 `AGENTS.md` 코드 규칙의 다른 위반을 찾으면 함께 고친다. 예: 한 줄에 두 문장, 한 글자 변수, 한 줄 `&&`/`||` 동작 사슬, 파일 첫머리 설명의 누락. 고친 것을 보고서에 적는다.
동작을 바꿔야 고칠 수 있는 문제는 고치지 않는다. 보고서의 "질문"에 적는다.

## 하지 않는 것

- 성능 최적화 (배열 할당 줄이기, 행렬 분해의 재사용). 부동소수점 연산의 순서를 바꾸지 않는다.
- 공개 API의 이름과 인자 변경. 오류 메시지 문장의 변경.
- 새 기능.

## 허용 의존성

표준 라이브러리만.

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다. 통과 수는 459개 이상이다.
2. `benchmarks/run.jl`의 출력에서 `Test Summary`와 그 다음 줄을 뺀 모든 줄이 이 작업 전과 문자 단위로 같다.
3. `examples/` 아래의 케이스 파일 5개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 저장소의 `.jl` 파일에 다음 문자열이 없다: `if !(`, `== false`, `== true`.
   (`!(x isa T)` 형태가 필요하면 `if`와 붙지 않게 쓰지 말고 `if !isa(x, T)` 또는 드모르간 법칙으로 쓴다.)
5. `.jl` 파일에 "별도"로 시작하는 빈 docstring 문장과 `인자와 단위:` 틀이 없다.
6. 모든 공개(export된) 함수와 타입의 docstring 첫 줄이 공백 4칸으로 들여 쓴 서명이다.
7. 항목 4의 두 파일에 부품·출력 타입에 대한 `isa`가 없다.
8. 항목 5의 표에 있는 원리가 각 파일에 주석으로 있다.
9. 항목 6의 테스트와 항목 1의 `NaN` 테스트가 있다.
10. 모든 파일은 BOM 없는 UTF-8이다.
11. `docs/reports/006b-cleanup.md`가 있다. 보고서는 항목별로 고친 파일과 개수, 출력 동일성의 확인 방법을 포함한다.
