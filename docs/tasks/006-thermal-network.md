# 006 — 물리 회로망 블록 (열회로망)

먼저 `AGENTS.md`와 `ROADMAP.md`의 "시스템 구조" 절을 읽는다.

## 목표

방향이 없는 물리 연결(Simscape 방식)을 블록 시스템에 추가한다. 첫 물리 분야는 열이다.

- 사용자는 열저항, 열용량, 열원, 고정 온도를 **절점**에 연결하여 열회로망을 만든다.
- 열회로망은 `Block` 하나로 바뀐다. 이 블록은 004의 신호 블록과 같은 `BlockSystem` 안에서 함께 적분된다 (모델 교환).

## 물리와 수식

절점 `i`는 온도 `T_i` [K]를 가진다. 부품은 절점에 열유량 [W]을 넣거나 뺀다.

| 부품 | 기호 | 식 | 단위 |
|---|---|---|---|
| 열저항 (절점 a, b 사이) | `R` | `Q_ab = (T_a - T_b) / R` | `R` [K/W], `Q` [W] |
| 열용량 (절점 하나) | `C` | `C dT/dt = (그 절점에 들어오는 열유량의 합)` | `C` [J/K] |
| 열원 (절점 하나) | `Q` | 절점에 `Q`를 넣는다 | [W] |
| 고정 온도 (절점 하나) | `T` | 절점 온도를 `T`로 정한다 | [K] |

### 절점 해석

절점을 세 종류로 나눈다.

- **고정 절점 (f):** 온도원이 연결된 절점. 온도를 안다.
- **상태 절점 (s):** 열용량이 연결된 절점. 온도는 ODE의 상태다.
- **대수 절점 (a):** 나머지 절점. 열용량이 없으므로 열유량의 합이 0이다.

컨덕턴스 행렬 `G` [W/K]를 조립한다. 열저항 `R`(절점 a, b)마다 `g = 1/R`을 다음과 같이 더한다.

```
G[a,a] += g    G[b,b] += g    G[a,b] -= g    G[b,a] -= g
```

`q` [W]는 각 절점에 들어오는 열원의 합이다. 절점을 (s, a, f) 순서로 묶으면 식은 다음과 같다.

```
대수 절점:   G_aa T_a = q_a - G_as T_s - G_af T_f               (선형 연립방정식)
상태 절점:   C_s dT_s/dt = q_s - G_ss T_s - G_sa T_a - G_sf T_f  (ODE)
```

계산 순서: 먼저 대수 절점의 식을 풀어 `T_a`를 구한다. 그다음 상태 절점의 `dT_s/dt`를 계산한다.
대수 절점이 없으면 선형 연립방정식을 풀지 않는다.

## 구현할 것

### 1. `NuriCore`: 밀집 선형 연립방정식 풀이 (`packages/NuriCore/src/dense_solve.jl`)

```julia
solve_dense(A::AbstractMatrix, b::AbstractVector) -> Vector{Float64}
```

- 부분 피벗팅을 쓰는 Gauss 소거법을 직접 구현한다. `LinearAlgebra`의 `\`, `lu`를 쓰지 않는다.
- 입력 `A`, `b`를 바꾸지 않는다 (복사본에서 계산한다).
- 주석으로 각 단계를 설명한다: 피벗 선택(왜 절댓값이 가장 큰 행을 고르는가), 행 교환, 전진 소거, 후진 대입.
- `ArgumentError`를 던지는 경우: `A`가 정사각이 아님, `b`의 길이가 맞지 않음, 피벗 열의 최대 절댓값이 0임(특이 행렬).
- `NuriCore`에서 export한다.

### 2. `NuriSystem`: 열 부품 (`thermal_components.jl`)

```julia
abstract type ThermalComponent end
ThermalResistor(R)            # R [K/W] > 0, 유한
ThermalCapacitor(C, T0)       # C [J/K] > 0, 초기 온도 T0 [K], 둘 다 유한
HeatSource(Q)                 # 일정한 열유량 Q [W], 유한
ControlledHeatSource()        # 열유량 [W]을 블록 입력 포트에서 받는다
FixedTemperature(T)           # 일정한 온도 T [K], 유한
ControlledTemperature()       # 온도 [K]를 블록 입력 포트에서 받는다
```

조건을 어기면 생성자가 `ArgumentError`를 던진다.

### 3. `NuriSystem`: 열회로망 조립 (`thermal_network.jl`)

```julia
network = ThermalNetwork()
add_component!(network, "wall", ThermalResistor(0.5), "tank", "ambient")   # 절점 2개
add_component!(network, "mass", ThermalCapacitor(1.0, 400.0), "tank")      # 절점 1개
add_component!(network, "outside", FixedTemperature(300.0), "ambient")
add_temperature_output!(network, "tank")      # 출력 포트: 절점 온도 [K]
add_heat_flow_output!(network, "wall")        # 출력 포트: 열저항의 열유량 [W]
```

- 절점은 이름(문자열)이다. 처음 쓰인 이름이 새 절점을 만든다.
- 열저항만 절점 2개를 받는다. 나머지 부품은 절점 1개를 받는다.
- 열저항의 열유량 출력은 `(T_a - T_b)/R`이다. 첫째 절점에서 둘째 절점으로 흐를 때 양수다.
- 각 함수는 `network`를 반환한다.
- `ArgumentError`를 던지는 경우 (메시지에 해당 이름을 넣는다):
  - 부품 이름이 중복됨.
  - 열저항의 두 절점이 같음.
  - 한 절점에 열용량이 2개 연결됨.
  - 한 절점에 온도원(`FixedTemperature` 또는 `ControlledTemperature`)이 2개 연결됨.
  - 한 절점에 열용량과 온도원이 함께 연결됨 (연결 순서와 관계없음).
  - 온도 출력의 절점 이름이 없음. 열유량 출력의 부품 이름이 없거나 열저항이 아님.

### 4. `NuriSystem`: 열회로망 블록 (`thermal_network_block.jl`)

```julia
block = ThermalNetworkBlock(network)   # <: Block
```

- 생성자가 절점을 분류하고 `G`의 부분 행렬과 `C_s`를 조립한다. 생성 후에 `network`를 바꿔도 블록은 변하지 않는다.
- **상태:** 상태 절점의 온도 [K]. 순서는 열용량을 추가한 순서다. `initial_state`는 각 열용량의 `T0`다.
- **입력 포트:** `ControlledHeatSource`와 `ControlledTemperature`마다 1개. 순서는 부품을 추가한 순서다.
- **출력 포트:** `add_temperature_output!`과 `add_heat_flow_output!`을 호출한 순서다.
- **`has_direct_feedthrough`:** 입력 포트가 없으면 `false`. 입력 포트가 있으면, 모든 출력이 상태 절점의 온도일 때만 `false`이고 그 밖에는 `true`다.
  이유: 상태 절점의 온도는 상태만으로 정해진다. 대수 절점의 온도와 열유량은 현재 입력에 직접 의존할 수 있다.
- `derivatives!`와 `outputs!`는 위 "절점 해석"의 계산 순서를 따른다. 대수 절점은 `NuriCore.solve_dense`로 푼다.
- 생성자가 `ArgumentError`를 던지는 경우:
  - 부품이 하나도 없음.
  - **떠 있는 대수 절점:** 어떤 대수 절점이 열저항을 따라가도 상태 절점이나 고정 절점에 닿지 않음. 이때 `G_aa`가 특이 행렬이 된다. 그래프 탐색으로 검사하고 메시지에 절점 이름을 넣는다.
- 블록은 전역 상태를 쓰지 않는다. 같은 블록을 두 번 시뮬레이션하면 결과가 같다.

### 5. 케이스 파일

블록 타입 `"thermal_network"`를 등록한다. 형식:

```toml
[[block]]
name = "room"
type = "thermal_network"
temperature_outputs = ["tank"]
heat_flow_outputs = ["wall"]

[[block.component]]
name = "wall"
type = "resistor"
nodes = ["tank", "ambient"]
R = 0.5

[[block.component]]
name = "mass"
type = "capacitor"
nodes = ["tank"]
C = 1.0
T0 = 400.0

[[block.component]]
name = "outside"
type = "fixed_temperature"
nodes = ["ambient"]
T = 300.0
```

- 부품 타입 이름: `resistor`(`R`), `capacitor`(`C`, `T0`), `heat_source`(`Q`), `controlled_heat_source`, `fixed_temperature`(`T`), `controlled_temperature`.
- 출력 포트 순서: `temperature_outputs`가 먼저, `heat_flow_outputs`가 다음이다. 두 키는 생략할 수 있다.
- 알 수 없는 부품 타입, 빠진 키, `nodes`의 개수가 틀린 경우에 `ArgumentError`를 던진다. 메시지에 블록 이름과 부품 이름을 넣는다.
- 예제 2개를 추가한다.
  - `examples/system/thermal_rc.toml`: 아래 벤치마크 1의 회로. RK4, `t_end = 1.0`, `n_steps = 100`.
  - `examples/system/thermostat.toml`: 아래 벤치마크 4의 회로. RK4, `t_end = 0.5`, `n_steps = 100`.

## 벤치마크 (`benchmarks/bench_thermal_network.jl`)

모든 기준값은 해석해다. 회로를 만드는 코드는 이름 있는 도우미 함수로 쓴다.
기존 벤치마크 출력 줄은 바뀌지 않아야 한다. 새 줄은 그 뒤에 추가된다.

### 벤치마크 1 — RC 냉각 (상태 절점 1개)

- 회로: 절점 `tank`에 `C = 1 J/K`, `T0 = 400 K`. `tank`와 `ambient` 사이에 `R = 0.5 K/W`. `ambient`는 `FixedTemperature(300)`.
- 해석해: `T(t) = 300 + 100 exp(-t/(R C))`, `R C = 0.5 s`.
- `t_end = 1 s`, 단계 수 `[20, 40, 80, 160]`, `t = 1 s`의 오차로 관측 차수를 계산한다.
- 합격: Euler의 모든 차수가 [0.9, 1.1], Heun은 [1.9, 2.1], RK4는 [3.9, 4.1].

### 벤치마크 2 — 열용량 2개와 질량 없는 중간 절점 (대수 절점 1개, 고정 절점 없음)

- 회로: `hot`에 `C = 2 J/K`, `T0 = 400 K`. `cold`에 `C = 1 J/K`, `T0 = 300 K`. `hot`–`mid` 사이에 `R = 0.25 K/W`(이름 `r_hot`). `mid`–`cold` 사이에 `R = 0.25 K/W`(이름 `r_cold`).
- 출력: `hot`, `cold`, `mid`의 온도, `r_hot`와 `r_cold`의 열유량.
- 해석해: 평균 온도 `T_avg = 1100/3 K`, 온도차 `D(t) = 100 exp(-3 t)`.
  `T_hot = T_avg + D/3`, `T_cold = T_avg - 2D/3`, `T_mid = (T_hot + T_cold)/2`.
- RK4, `t_end = 1 s`, 단계 수 `[40, 80, 160, 320]`.
- 합격:
  1. `t = 1 s`의 `T_hot` 오차로 계산한 모든 차수가 [3.9, 4.1].
  2. 에너지 보존: 단계 수 320에서 모든 기록 시각의 `|2 T_hot + 1 T_cold - 1100| < 1e-9` [J].
  3. 단계 수 320에서 모든 기록 시각의 `|T_mid - (T_hot + T_cold)/2| < 1e-10` [K].
  4. 단계 수 320에서 모든 기록 시각의 `|Q_r_hot - Q_r_cold| < 1e-9` [W].

### 벤치마크 3 — 저항 사슬 = 002의 FVM 결과 (대수 절점 N개, 상태 없음)

- 막대: `L = 1 m`, `k = 2 W/(m K)`, 단면적 `A = 1 m²`, 균일 열원 `q = 1000 W/m³`, `T_left = 300 K`, `T_right = 400 K`.
- 셀 수 `N`에 대해 `dx = L/N`이다. 회로:
  - 절점 `cell_1` … `cell_N`.
  - 이웃한 셀 사이의 열저항 `R = dx/(k A)`.
  - `cell_1`과 고정 절점 `left`(300 K) 사이, `cell_N`과 고정 절점 `right`(400 K) 사이의 열저항 `R = dx/(2 k A)`.
  - 각 셀 절점에 `HeatSource(q dx A)`.
  - 출력: 모든 셀 절점의 온도.
- 이 블록은 상태와 입력이 없다. `outputs!(y, block, Float64[], Float64[], 0.0)`으로 온도를 얻는다.
- 비교 대상: `NuriHeat.solve(SteadyHeat1D(UniformGrid1D(1.0, N), 2.0, q, 300.0, 400.0))`.
- 합격: `N = 10`과 `N = 40`에서 두 결과의 최대 절댓값 차이 `< 1e-9` K.
- 뜻: FVM의 이산 방정식과 열저항 회로의 절점 방정식은 같은 식이다. 이 내용을 벤치마크 주석에 적는다.

### 벤치마크 4 — 비례 제어 가열기 (신호 블록과 열회로망의 피드백)

- 열회로망: `room`에 `C = 1 J/K`, `T0 = 300 K`. `room`–`ambient` 사이에 `R = 0.5 K/W`. `ambient`는 `FixedTemperature(300)`. `room`에 `ControlledHeatSource`. 출력은 `room`의 온도.
- 신호 블록: `Constant(350)`(설정 온도) → `Sum([1, -1])`(설정 온도 − `room` 온도) → `Gain(8)`(`Kp = 8 W/K`) → 열회로망의 입력 포트.
- 이 시스템은 대수 루프가 아니다 (`has_direct_feedthrough`가 `false`).
- 해석해: `T(t) = 340 - 40 exp(-10 t)`.
  유도: `C dT/dt = Kp (T_set - T) - (T - T_amb)/R`. 정상값은 `(Kp T_set + T_amb/R)/(Kp + 1/R) = 340 K`, 시정수는 `C/(Kp + 1/R) = 0.1 s`.
- RK4, `t_end = 0.5 s`, 단계 수 `[40, 80, 160, 320]`.
- 합격: `t = 0.5 s`의 오차로 계산한 모든 차수가 [3.9, 4.1]. 단계 수 320의 오차 `< 1e-8` K.

각 벤치마크는 단계 수, 오차, 관측 차수를 한 줄씩 출력한다.

## 단위 테스트 (`packages/*/test/runtests.jl`에 추가)

합격 기준을 모두 테스트로 만든다. 최소한 다음을 포함한다.

1. `solve_dense`: 손으로 푼 3×3 연립방정식. 대각 성분이 0이어서 행 교환이 필요한 연립방정식. 특이 행렬의 오류. 크기 불일치의 오류. 입력이 바뀌지 않음. 5×5 고정 행렬에서 `LinearAlgebra`의 `A \ b`와의 차이 `< 1e-12` (테스트에서만 `LinearAlgebra`를 쓴다).
2. 부품 생성자의 오류 조건 각각.
3. "구현할 것 3"과 "구현할 것 4"의 `ArgumentError` 조건 각각. 떠 있는 절점의 메시지는 절점 이름을 포함한다.
4. 절점 분류와 포트 수: 벤치마크 2의 회로에서 `n_states == 2`, `n_inputs == 0`, `n_outputs == 5`, `initial_state == [400.0, 300.0]`.
5. 정상 분압: `FixedTemperature(400)` – `R = 1` – `mid` – `R = 3` – `FixedTemperature(300)`. `mid`의 온도는 375 K, 두 열저항의 열유량은 25 W (오차 `< 1e-12`).
6. `has_direct_feedthrough`의 세 경우 (입력 없음 / 입력 있고 출력이 상태 절점 온도뿐 / 입력 있고 출력에 대수 절점 온도 또는 열유량이 있음).
7. 대수 루프 검출: 벤치마크 4의 회로에서 출력을 열저항의 열유량으로 바꾸고 같은 피드백을 연결하면 `simulate`가 "algebraic loop" `ArgumentError`를 던진다.
8. `ControlledTemperature`에 `Constant(300)`을 연결한 RC 회로의 궤적이 `FixedTemperature(300)`을 쓴 궤적과 같다 (최대 차이 `< 1e-12` K).
9. 같은 블록을 두 번 시뮬레이션한 결과가 `==`로 같다. 블록 생성 후에 `network`에 부품을 추가해도 블록의 `n_states`가 변하지 않는다.
10. 케이스 파일: 예제 2개를 `run_case`로 실행한 최종 온도가 Julia API로 만든 같은 회로의 결과와 `==`로 같다. 케이스 파일의 오류 조건 각각.
11. 루트 `test/runtests.jl`: CLI로 `examples/system/thermal_rc.toml`을 실행하면 종료 코드가 0이고 출력이 `room:1 = `을 포함한다.

## 허용 의존성

표준 라이브러리만. 새 패키지를 만들지 않는다.

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`는 하나도 삭제하거나 바꾸지 않는다.
2. `benchmarks/run.jl`이 통과한다. 기존 벤치마크의 출력 줄은 이 작업 전과 문자 단위로 같다.
3. 벤치마크 1~4의 합격 조건을 모두 만족한다.
4. 위 단위 테스트 1~11이 있다.
5. CLI로 예제 2개가 실행된다.
6. 새 파일은 `AGENTS.md`의 코드 규칙을 모두 따른다. 특히: 부정을 감싼 조건(`if !(...)`)이 없다, docstring에 빈 항목이 없다, docstring 첫 줄의 서명은 공백 4칸으로 들여 쓴다.
7. 이 작업에서 수정하는 기존 파일(`case_solver.jl` 등)도 같은 규칙에 맞게 고친다. 동작은 바꾸지 않는다. 수정하지 않는 파일은 그대로 둔다.
8. `docs/reports/006-thermal-network.md`가 있다. 보고서는 벤치마크 1~4의 오차와 관측 차수 숫자를 포함한다.

## 범위 밖

- 비선형 부품(복사, 온도에 따라 변하는 열저항)과 Newton 반복법: 작업 008.
- 장 블록과 연동 해석: 작업 007.
- 포트별 직접 전달 판정, 희소 행렬, 행렬 분해의 재사용 같은 성능 최적화.
- 열 이외의 물리 분야(유체, 전기, 기계). 다만 코드 주석에 "온도는 across 변수, 열유량은 through 변수"라고 적는다.
