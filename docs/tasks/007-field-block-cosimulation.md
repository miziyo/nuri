# 007 — 장(field) 블록과 연동 해석 (co-simulation)

먼저 `AGENTS.md`와 `ROADMAP.md`의 "시스템 구조" 절을 읽는다.

## 목표

1. 블록 시스템에 **연동 해석 블록**을 추가한다. 이 블록은 자기 솔버로 스스로 전진하고, 정해진 시각에만 포트 값을 교환한다.
2. 003의 막대 열전도 솔버를 연동 해석 블록으로 감싼다 (**장 블록**).
3. 막대 장 블록을 006의 열회로망 블록(집중 열용량)과 연결하고, 같은 문제를 하나의 모델로 푼 **일체형 기준해**와 비교한다.

## 배경: 두 연결 방식

| 방식 | 상태를 전진시키는 주체 | 이 저장소의 예 |
|---|---|---|
| 모델 교환 | 중앙 적분기 (Euler, Heun, RK4). 블록은 `dx/dt`만 제공한다 | 004 신호 블록, 006 열회로망 블록 |
| 연동 해석 | 블록 자신. 중앙 적분기는 그 상태를 모른다 | 이 작업의 막대 장 블록 |

연동 해석은 2D·3D 솔버를 시스템에 연결하는 방법이다. 큰 솔버는 자기 시간 적분기와 연립방정식 솔버를 가지므로 `dx/dt`만 내놓기 어렵다.

## 연동 알고리즘 (이 작업에서는 이것 하나만 구현한다)

시뮬레이션 시간 단계 `H = t_end / n_steps`를 **매크로 단계**라고 부른다. 통신 시각은 `t_n = n H`이다.

**명시적 Jacobi 연동, 영차 유지(zero-order hold):** 매크로 단계 `[t_n, t_n + H]`마다 다음 순서로 계산한다.

1. 시각 `t_n`의 모든 블록 출력을 계산하고 기록한다. 연동 해석 블록의 출력은 그 블록의 내부 상태에서 읽는다.
2. 연동 해석 블록의 입력을 `t_n`의 값으로 복사해 둔다.
3. 모델 교환 상태를 중앙 적분기로 `t_n`에서 `t_n + H`로 전진시킨다. 이 동안 연동 해석 블록의 출력은 `t_n`의 값으로 **고정**된다 (RK의 모든 중간 단계에서도 같다).
4. 각 연동 해석 블록을 2에서 복사한 입력(고정)으로 `t_n`에서 `t_n + H`로 전진시킨다.

뜻: 모든 블록이 `t_n`의 정보만 보고 동시에 전진한다. 그래서 상대 블록의 변화가 한 매크로 단계 늦게 전달된다. 이 지연 때문에 연동 오차는 `H`에 대해 **1차**다. 또한 `H`가 너무 크면 결과가 발산한다 (명시적 방법의 안정 한계).

## 구현할 것

### 1. `NuriSystem`: 연동 해석 블록 인터페이스 (`cosimulation.jl`)

```julia
abstract type CoSimulationBlock <: Block end

initial_cosimulation_state(block) -> state       # 새 내부 상태 객체를 만든다
cosimulation_step!(state, block, u, t, H)        # 입력 u를 고정하고 t에서 t+H로 전진한다
cosimulation_outputs!(y, block, state)           # 현재 내부 상태에서 출력을 쓴다
```

- `n_states(::CoSimulationBlock)`는 0이다. 중앙 적분기는 이 블록의 상태를 모른다.
- `has_direct_feedthrough(::CoSimulationBlock)`는 `false`다. 출력은 내부 상태로만 정해진다. 따라서 연동 해석 블록은 대수 루프를 끊는다.
- 내부 상태 객체는 `simulate`가 호출될 때마다 새로 만들고 `simulate` 안에서만 쓴다. 블록 객체 자체는 바뀌지 않는다. 같은 시스템을 두 번 시뮬레이션하면 결과가 `==`로 같다.
- 세 함수를 export한다. docstring에 위 알고리즘의 1~4단계와 각 함수의 역할을 쓴다.

### 2. `NuriSystem`: `simulate`의 변경 (`simulate.jl`)

- 위 "연동 알고리즘"을 구현한다.
- **연동 해석 블록이 없는 시스템의 결과는 이 작업 전과 비트 단위로 같다.** 부동소수점 연산의 순서를 바꾸지 않는다.
- 기록 시각과 기록 형식은 바뀌지 않는다. 종료 시각에는 출력만 기록하고 전진하지 않는다.

### 3. `NuriHeat`: 한 단계 전진 함수 (`transient.jl`)

```julia
advance_heat(steady::SteadyHeat1D, rho_c, temperature_K, dt_s, integrator) -> Vector{Float64}
```

- θ 기법 한 단계로 새 셀 온도 [K]를 계산한다. 경계 온도는 `steady.T_left`, `steady.T_right`다.
- 입력 벡터 `temperature_K`를 바꾸지 않는다.
- 전진 Euler의 안정 한계 검사를 이 함수로 옮긴다. 오류 메시지 문장은 바꾸지 않는다.
- 기존 `solve(problem::TransientHeat1D, integrator)`는 이 함수를 `n_steps`번 호출하도록 고친다. **기존 벤치마크의 출력 숫자는 비트 단위로 같아야 한다.**
- export한다.

### 4. `NuriHeat`: 막대 장 블록 (`rod_block.jl`)

`NuriHeat`가 `NuriSystem`에 의존하게 한다 (`packages/NuriHeat/Project.toml`의 `[deps]`와 `[sources]`). 이것이 ROADMAP의 원칙이다: 장 솔버 패키지는 블록 인터페이스를 구현해서 시스템에 연결된다.

```julia
HeatRodBlock(grid::UniformGrid1D, k, rho_c, area_m2, q, T0, integrator::TimeIntegrator, n_substeps)
```

| 인자 | 뜻 | 단위 |
|---|---|---|
| `grid` | 막대 격자 (길이 `L`, 셀 수 `N`) | [m] |
| `k` | 열전도율 | [W/(m K)] |
| `rho_c` | 체적 열용량 | [J/(m³ K)] |
| `area_m2` | 단면적 `A` | [m²] |
| `q` | 체적 열원 함수 `q(x)` | [W/m³] |
| `T0` | 초기 온도 함수 `T0(x)` | [K] |
| `integrator` | 막대 내부의 θ 시간 적분법 (003) | |
| `n_substeps` | 매크로 단계 하나 안의 내부 시간 단계 수 | 정수 ≥ 1 |

`area_m2`가 양수가 아니거나 유한하지 않으면, `n_substeps`가 1 미만이면 `ArgumentError`를 던진다. `k`, `rho_c`, `grid`의 검사는 기존 생성자에 맡긴다.

**포트**

| 포트 | 뜻 | 단위 |
|---|---|---|
| 입력 1 | 왼쪽 끝 온도 `T_left` | [K] |
| 입력 2 | 오른쪽 끝 온도 `T_right` | [K] |
| 출력 1 | 왼쪽 끝에서 막대로 **들어온** 열유량 `Q_left`, 직전 매크로 단계의 평균 | [W] |
| 출력 2 | 오른쪽 끝에서 막대 밖으로 **나간** 열유량 `Q_right`, 직전 매크로 단계의 평균 | [W] |
| 출력 3 ~ N+2 | 셀 온도 `T_1 … T_N` | [K] |

**내부 상태:** 셀 온도 벡터와 출력 1, 2의 값. 처음 셀 온도는 셀 중심의 `T0(x)`이고, 처음 열유량 출력은 0 W다 (아직 지난 단계가 없다).

**`cosimulation_step!`:** 입력 `T_left`, `T_right`를 경계 온도로 하는 `SteadyHeat1D`를 만들고, `dt = H / n_substeps`로 `advance_heat`를 `n_substeps`번 호출한다. 내부 단계마다 경계 열유량을 θ 가중으로 계산하고 매크로 단계에 대해 평균한다.

    G_b = 2 k A / dx                                  경계 면의 컨덕턴스 [W/K]
    Q_left  = (1/H) Σ dt G_b (T_left − (θ T_1_new + (1−θ) T_1_old))
    Q_right = (1/H) Σ dt G_b ((θ T_N_new + (1−θ) T_N_old) − T_right)

이 정의가 중요한 이유를 주석에 쓴다: θ 기법에서 막대 내부 에너지의 변화는 정확히 `dt A (θ 가중 경계 열유속의 차)`다. 그래서 이 평균 열유량을 교환하면 연동 해석에서도 에너지가 정확히 보존된다 (아래 벤치마크 3).

**케이스 파일:** 블록 타입 `"heat_rod"`를 `NuriHeat`의 `__init__`에서 등록한다.

```toml
[[block]]
name = "rod"
type = "heat_rod"
L = 1.0
N = 10
k = 100.0
rho_c = 1.0e5
area = 0.01
T0 = 300.0          # 균일 초기 온도 [K]
q = 0.0             # 균일 열원 [W/m³], 생략하면 0
scheme = "crank_nicolson"
substeps = 4
```

- `scheme`은 003의 이름(`explicit_euler`, `implicit_euler`, `crank_nicolson`)을 쓴다. 이 이름의 해석은 003 케이스 코드와 한 함수를 공유한다.
- 빠진 키와 알 수 없는 `scheme`에 `ArgumentError`를 던진다. 메시지에 블록 이름을 넣는다.
- 예제 `examples/system/rod_tank.toml`: 아래 벤치마크 2의 시스템, `t_end = 1000.0`, `n_steps = 40`, `method = "rk4"`.

## 벤치마크 (`benchmarks/bench_thermal_rod_cosimulation.jl`)

이 파일 이름은 기존 벤치마크 파일보다 이름순으로 뒤에 온다. 기존 출력 줄은 바뀌지 않고 새 줄이 뒤에 붙는다.
시스템을 만드는 코드는 이름 있는 도우미 함수로 쓴다. 각 벤치마크는 단계 수, 오차, 관측 차수를 출력한다.

### 공통 시스템: 막대 + 탱크 (벤치마크 2~4)

- 막대: `L = 1 m`, `N = 10`, `k = 100 W/(m K)`, `ρc = 1e5 J/(m³ K)`, `A = 0.01 m²`, `q = 0`, `T0 = 300 K`, Crank-Nicolson, `n_substeps = 4`.
- 왼쪽 끝: `Constant(400.0)` → 막대 입력 1.
- 탱크: 006의 `ThermalNetworkBlock`. 절점 `tank`에 `ThermalCapacitor(2000.0, 300.0)`과 `ControlledHeatSource()`. 출력은 `tank`의 온도.
- 연결: 막대 출력 2 (`Q_right`) → 탱크 입력 1. 탱크 출력 1 → 막대 입력 2 (`T_right`).
- 중앙 적분기: `RK4()`.

### 벤치마크 1 — 장 블록 = 003 솔버

- 막대: `L = 1 m`, `N = 20`, `k = 1`, `ρc = 1`, `A = 1`, `q = 0`, `T0(x) = 300 + 100 sin(πx)`, Crank-Nicolson, `n_substeps = 5`. 두 입력에 `Constant(300.0)`.
- `simulate(...; t_end = 0.1, n_steps = 10)`의 마지막 셀 온도 (출력 3 ~ 22)
- 비교 대상: `solve(TransientHeat1D(SteadyHeat1D(UniformGrid1D(1.0, 20), 1.0, q, 300.0, 300.0), 1.0, T0, 0.1, 50), CrankNicolson())`.
- 합격: 최대 절댓값 차이 `< 1e-12` K.

### 벤치마크 2 — 연동 해석 vs 일체형 기준해

**일체형 기준해.** 같은 막대와 탱크를 하나의 선형 ODE로 쓴다. 상태는 `[T_1 … T_N, T_tank]`다.

- 셀 `i`의 열용량 `ρc A dx`, 이웃 셀 사이 컨덕턴스 `k A / dx`, 왼쪽 끝(400 K)과 셀 1 사이 `2kA/dx`, 셀 N과 탱크 사이 `2kA/dx`, 탱크 열용량 2000 J/K.
- 이 식은 `dX/dt = M X + b`다. 정확한 해는 `X(t) = X_ss + exp(M t)(X(0) − X_ss)`, `X_ss = −M⁻¹ b`다.
- 벤치마크 코드에서 `M`과 `b`를 반복문으로 직접 조립하고, `LinearAlgebra`의 `exp`와 `\`로 기준해를 계산한다 (기준해 계산에만 쓴다).
- 이 기준해는 공간 이산화가 연동 해석과 같다. 그래서 두 결과의 차이는 연동과 시간 적분의 오차만이다.

**일체형 모델의 확인.** 같은 회로를 006의 `ThermalNetwork` 하나로 만든다 (셀마다 열용량, 셀 사이와 경계에 열저항, 왼쪽 끝은 `FixedTemperature(400)`). RK4, `t_end = 1000 s`, `n_steps = 1000`.
합격: 모든 셀과 탱크에서 기준해와의 최대 차이 `< 1e-9` K.

**연동 해석의 수렴.** 공통 시스템을 `t_end = 1000 s`, `n_steps = [20, 40, 80, 160]`으로 시뮬레이션한다. 오차는 `t = 1000 s`의 탱크 온도와 기준해의 차이다.
합격: 모든 관측 차수가 [0.95, 1.05]. 단계 수 160의 오차 `< 0.1` K.

### 벤치마크 3 — 연동 해석의 에너지 보존

공통 시스템, `t_end = 1000 s`, `n_steps = 80`. 기록 시각 `t_j`마다 다음 값을 계산한다.

    E_j = ρc A dx Σ_i T_i(t_j) + C T_tank(t_j) + H Q_right(t_j) − H Σ_{l=1..j} Q_left(t_l)

- 첫째 항: 막대 내부 에너지. 둘째 항: 탱크 에너지.
- 셋째 항: 막대가 내보냈지만 탱크가 아직 받지 않은 에너지 (한 단계 지연).
- 넷째 항: 왼쪽 끝에서 지금까지 들어온 에너지.

합격: 모든 `j`에서 `|E_j − E_0| / E_0 < 1e-12`. 이 식의 유도를 벤치마크 주석에 쓴다.

### 벤치마크 4 — 정상 상태

공통 시스템, `t_end = 1e5 s`, `n_steps = 1000`. 정상 상태에서는 모든 온도가 400 K다.
합격: 마지막 시각에서 탱크와 모든 셀 온도의 `|T − 400| < 1e-6` K.

## 단위 테스트

1. **연동 해석 블록의 최소 예:** 테스트 파일 안에 `CoSimulationBlock`을 하나 정의한다. 내부 상태 `x`, 출력 `y = x`, 한 단계는 `x ← x + H u` (상수 입력에 대해 정확하다).
   - `Constant(2.0)` → 이 블록 (`x(0) = 1`): 모든 기록 시각에서 `y(t_n) = 1 + 2 t_n` (오차 `< 1e-12`).
   - 이 블록의 출력을 `Gain(-1.0)`을 거쳐 자기 입력에 연결: `y(t_n) = (1 − H)^n` (상대 오차 `< 1e-12`). 뜻: 명시적 Jacobi 연동은 이 경우 전진 Euler와 같다. 이 시스템은 대수 루프가 아니다.
   - 이 블록의 출력을 모델 교환 `Integrator`에 연결: RK4가 매크로 단계 안에서 고정된 입력을 적분하므로 `Integrator`의 출력은 `t_n`에서 `Σ_{l=0..n-1} H y(t_l)`과 같다 (오차 `< 1e-12`).
2. 같은 시스템을 두 번 시뮬레이션한 결과가 `==`로 같다.
3. `HeatRodBlock`: `n_inputs == 2`, `n_outputs == N + 2`, `n_states == 0`, `has_direct_feedthrough == false`. `t = 0`의 출력은 열유량 0 W와 셀 중심의 `T0`.
4. `HeatRodBlock` 생성자의 오류 조건 각각.
5. 전진 Euler와 안정 한계를 넘는 내부 단계 간격을 쓰면 `simulate`가 `ArgumentError`를 던진다.
6. `advance_heat` 한 번의 결과가 `n_steps = 1`인 `solve`의 결과와 `==`로 같다. 입력 벡터가 바뀌지 않는다.
7. **명시적 연동의 안정 한계:** 공통 시스템을 `t_end = 2e5 s`로 시뮬레이션한다. `n_steps = 400` (`H = 500 s`)이면 모든 기록 시각의 탱크 온도가 [300 − 1e-9, 400 + 1e-9] K 안에 있다. `n_steps = 50` (`H = 4000 s`)이면 어떤 기록 시각의 탱크 온도가 이 범위 밖에 있다. 뜻: 물리적으로 탱크 온도는 300 K와 400 K 사이에 있어야 한다. 범위를 벗어난 결과는 수치 불안정이다.
8. 케이스 파일: `rod_tank.toml`을 `run_case`로 실행한 결과의 탱크 궤적이 같은 시스템을 Julia API로 만든 결과와 `==`로 같다. 케이스 파일 오류 조건 각각.
9. 루트 `test/runtests.jl`: CLI로 `examples/system/rod_tank.toml`을 실행하면 종료 코드 0이고 출력에 `tank:1 = `이 있다.

## 허용 의존성

표준 라이브러리만. `LinearAlgebra`는 벤치마크와 테스트의 기준해 계산에만 쓴다.

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄을 뺀 기존 줄이 이 작업 전과 문자 단위로 같고, 새 줄은 그 뒤에 온다.
3. `examples/`의 기존 케이스 파일 5개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크 1~4와 단위 테스트 1~9를 만족한다.
5. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 부품·블록 타입의 구분은 `isa` 사슬이 아니라 다중 디스패치로 한다.
6. `docs/reports/007-field-block-cosimulation.md`가 있다. 보고서는 벤치마크 1~4의 숫자와 관측 차수를 포함한다.

## 범위 밖

- Gauss-Seidel 연동, 반복 연동, 입력 외삽 같은 고차 연동 알고리즘. 매크로 단계의 크기 조절.
- 막대의 다른 경계 조건 (열유속, 대류).
- 연동 해석 블록의 상태 저장과 되돌리기 (FMI의 get/set state).
- 성능 최적화.
