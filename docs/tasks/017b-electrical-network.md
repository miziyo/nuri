# 017b — 회로망 핵심, 기초 전기 부품, 다이오드

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`, `docs/timing-method.md`, `docs/tasks/015-state-events.md`, `docs/tasks/017a-dense-output.md`, `docs/problems/017-electrical-diode.md`(특히 1.16~1.27, 1.33~1.36)를 읽는다.

참고 시제품은 `prototypes/017-electrical-diode/`의 `network_core.jl`, `network_components.jl`, `network_components_017b.jl`, `network_block.jl`, `network_block_check.jl`, `component_check.jl`, `electrical_work_precision_proto.jl`이다. 시제품은 코드 규칙과 성능 요구를 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 004~017a의 규칙은 그대로 둔다.

## 목표

1. 새 패키지 `NuriNetwork`에 **분야와 상관없는 흐름량·위치량 회로망 핵심**을 만든다. 부품 하나는 "포트 + 식" 정의 하나로 더한다. 조립 코드는 부품 종류를 모른다.
2. 그 위에 **Simscape Foundation 전기 블록과 같은 식**의 기초 전기 부품과 다이오드 4가지를 만든다.
3. 회로망 전체는 `NuriSystem`에서 **블록 하나**(`NetworkBlock`)로 동작한다. 제어 원천은 블록 입력, 센서는 블록 출력이다.
4. 모든 기능은 Julia API와 CLI(케이스 파일) 두 경로로 실행한다.

작업 번호: 017은 세 작업이다 (문제 기록 1.23). 017a(밀집 출력)는 끝났다. 017c(고정 간격 이벤트)는 이 작업의 다이오드 회로를 쓴다.

## 배경

### 회로망의 미지수와 식 (시제품 `network_core.jl` 머리 주석)

분야마다 위치량(across)과 흐름량(through)이 있다. 전기는 전위 [V]와 전류 [A]다.

- 상태 x: 부품의 미분 변수 (커패시터 v_c, 인덕터 i_L). 부품 추가 순서로 쌓는다.
- 입력 u: 블록 입력 (제어 원천의 신호). 부품 추가 순서로 쌓는다.
- 대수 미지수 z = [절점 위치량 (기준 절점 제외); 부품 내부 미지수].
- 식 F(z; x, u, t) = 0:
  - 절점 행: 그 절점에서 부품 쪽으로 나가는 흐름량의 합 = 0 (전기의 KCL).
  - 부품 행: 부품 내부 미지수 하나마다 식 하나.
- Newton 법으로 F = 0을 푼다: J Δz = F, z ← z − s Δz (s는 걸음 비율, 아래 지수 다이오드). (처음 판의 `J Δz = −F`는 부호 오류였다. 구현 에이전트 질문 1, 2026-11-27.) 그다음 부품이 dx/dt와 출력 y를 계산한다.

### 시제품 확인 (2026-11-27, 검수 에이전트)

| 확인 | 결과 | 문제 기록 |
|---|---|---|
| NuriSystem 블록으로 감싼 결과 (`network_block_check.jl`) | NuriODE 층 시제품과 오차가 같다 (예: C21 이상 DOPRI5 1e-10에서 9.18e-11) | 1.33 |
| 시작 모드 (t = 0에서 감시 함수 = 0, 올라감) | 시작 탐침이 없으면 다이오드가 끝까지 꺼져 있다. Euler 탐침 2~3걸음이면 세 방법 모두 맞다 | 1.33 |
| 부품 식 대 Simscape (E1~E7) | Simscape 대 해석해 상대 3.5e-9 이하. 시제품 DOPRI5 1e-10 대 해석해 4.2e-10 이하 | 1.34 |
| 동시 전환 (같은 다이오드 2개 직렬 = 2배 다이오드 1개) | 상대 차이 1.0e-14 (DOPRI5), 9.0e-12 (BDF), 1.3e-10 (NDF). 사건 수 14와 7 | 1.33 |
| 직접 전달 (센서 → 적분기/이득 → 제어 원천) | 오차 1.2e-11 (DOPRI5), 5.3e-10 (BDF/NDF) | — |
| 속도 한 회차 (시제품, 최적화 없음) | 정류기 모든 쌍 0.07~0.44. C21 BDF/NDF↔ode15s 중앙 1.08~1.19. C21 DOPRI5↔ode45 2.5~4 | 1.36 |
| 시제품 우변 한 번 | 2.59 µs, 2304 byte 할당 (부품 벡터의 동적 호출). 같은 크기 LU 풀이 0.25 µs | 1.36 |

## 구현할 것

### 1. 패키지 `packages/NuriNetwork`

뼈대(`Project.toml`, 빈 모듈)와 루트 등록, `Pkg.resolve()`는 검수 에이전트가 해 두었다. 의존성은 `NuriCore`, `NuriSystem`뿐이다. 새 의존성을 더하지 않는다.

파일 (한 파일 한 주제, 주 파일은 `include`와 `export`만):

| 파일 | 내용 |
|---|---|
| `domains.jl` | `Domain`, `Electrical` |
| `component_interface.jl` | `Component`와 부품 함수의 기본값 (2절) |
| `local_view.jl` | `LocalView`, `NetworkPoint`, 값 읽기와 잔차·야코비안 더하기 도우미 |
| `physical_network.jl` | `PhysicalNetwork`, `add_component!`, 번호 매기기와 검사 |
| `algebraic_solve.jl` | 작업 공간, 조립, LU, Newton, 특이 오류 |
| `mode_settling.jl` | 모드 맞추기 (시작, 사건 뒤) |
| `network_block.jl` | `NetworkBlock` (NuriSystem 블록 함수) |
| `electrical_passive.jl` | `Resistor`, `Capacitor`, `Inductor` |
| `electrical_sources.jl` | 직류·교류·제어 전압원과 전류원 |
| `electrical_sensors.jl` | `VoltageSensor`, `CurrentSensor` |
| `diodes.jl` | `PiecewiseLinearDiode`, `ideal_diode`, `ExponentialDiode` |
| `network_case.jl` | CLI 블록 종류 `electrical_network` |

이름 충돌을 피한다: 부품의 개수 함수는 `component_states`, `component_internals`, `component_inputs`, `component_outputs`, `component_guards`로 쓴다 (`NuriSystem.n_states` 등과 다른 이름). `add_component!`는 새 함수가 아니라 `NuriSystem.add_component!`의 메서드로 더한다.

### 2. 부품 인터페이스 (`component_interface.jl`)

부품 하나 = 구체 타입 하나 + 아래 함수. 괄호 안은 기본값이다. `p`는 `NetworkPoint(z, x, u, t)`, `view`는 `LocalView`다.

| 함수 | 뜻 |
|---|---|
| `port_domains(c)` | 포트마다 분야 타입의 튜플 (필수) |
| `component_states(c)` (0), `component_internals(c)` (0), `component_inputs(c)` (0), `component_outputs(c)` (0), `component_guards(c)` (0) | 개수 |
| `is_linear(c)` (true) | 식이 z에 대해 선형인지 |
| `initial_states(c)` (빈 벡터) | 상태의 처음 값 |
| `evaluate!(F, J, c, view, p, mode)` | 잔차 F와 야코비안 ∂F/∂z에 자기 몫을 더한다 (필수) |
| `state_derivatives!(dx, c, view, p, mode)` (없음) | dx/dt |
| `component_outputs!(y, c, view, p, mode)` (없음) | 출력 |
| `guards!(g, c, view, p, mode)` (없음), `guard_directions(c)` (빈 튜플), `initial_mode(c)` (0) | 감시 함수 |
| `next_mode(c, mode, guard)` (mode) | 감시 함수 `guard`가 교차한 뒤의 모드 |
| `settled_mode(c, view, p, mode)` (mode) | 양쪽 방향(0) 감시 함수의 모드를 지금 값에서 정한다 |
| `newton_step_scale(c, view, p, step)` (1.0) | Newton 걸음 비율 s ∈ (0, 1] |

흐름량 부호: 흐름량 q는 포트 1에서 부품 안으로 들어가 포트 2로 나온다. q는 포트 1 절점 행에 +q, 포트 2 절점 행에 −q로 들어간다. 포트가 기준 절점이면 그 행은 없다.

공통 도우미 (시제품과 같은 뜻): `across(p, view, port)`, `internal(p, view, k)`, `state(p, view, k)`, `input(p, view, k)`, `add_flow!`, `add_equation!`, `add_jacobian!`(행이나 열이 0이면 건너뜀), `stamp_conductance!`, `stamp_internal_flow!`, `stamp_across_difference!`. 공통 모양 5가지(소산형, 위치량 저장형, 흐름량 저장형, 위치량 원천, 흐름량 원천)는 시제품 `network_components.jl`의 앞부분과 같다.

### 3. 회로망 조립 (`physical_network.jl`)

```julia
network = PhysicalNetwork()
add_component!(network, "R1", Resistor(1e3), "a", "b")   # NuriSystem.add_component!의 메서드
block = NetworkBlock(network)
```

- 절점은 이름(String)으로 쓴다. 처음 나온 이름이 새 절점이 된다. 이름 `"ground"`는 기준 절점(위치량 0)이며 만들지 않는다.
- 절점의 분야는 처음 연결된 포트의 분야다. 다른 분야의 포트를 같은 절점에 이으면 `ArgumentError` (메시지에 부품 이름, 포트 번호, 두 분야).
- 오류 (`ArgumentError`): 같은 부품 이름, 포트 수와 절점 수가 다름, 부품이 없는 회로망. 메시지는 시제품과 같은 뜻.
- 내부 미지수, 상태, 입력, 출력, 감시 함수의 번호는 부품 추가 순서로 매긴다 (시제품 `finalize!`). 블록 입력·출력의 순서도 부품 추가 순서다.

### 4. 대수 풀이 (`algebraic_solve.jl`)

- 야코비안은 밀집 행렬로 조립하고 `NuriCore`의 부분 피벗 LU로 분해한다 (LAPACK을 쓰지 않는다, `AGENTS.md`). 미리 할당한 `NuriCore.LUFactorization`에 덮어써 분해한다 (`NuriCore.factorize_lu!`).
- **특이:** 0 피벗(`ArgumentError`)이나 유한하지 않은 야코비안이면 `ArgumentError`를 던진다. 메시지: `"singular network equations at t = $t. Likely dependent states (loop of capacitors/voltage sources/ideal diodes that are on, or a node joined only by inductors/current sources). Modes: [...]"` (모드 목록은 감시 함수가 있는 부품의 `이름=모드`). 피벗 크기의 비로 판정하지 않는다 (문제 기록 1.21, 1.25).
- **Newton:** 시작값은 앞 풀이의 z다. 반복 상한 200. 선형 회로망(모든 부품이 `is_linear`)은 한 번 풀고 끝낸다. 비선형이면 s = min(부품의 `newton_step_scale`)로 z ← z − s Δz를 하고, s = 1이고 ‖Δz‖∞ ≤ 1e-12 max(1, ‖z‖∞)이면 수렴이다. 수렴하지 않으면 `NuriCore.ConvergenceError("network Newton iteration did not converge at t = $t")`. NaN으로 바꾸어 돌려주지 않는다 (시제품 `network_core.jl`의 `NEWTON_FAILURES` 경로는 만들지 않는다).
- **같은 값 재사용:** 같은 (t, x, u, 모드)의 풀이를 다시 하지 않는다 (우변, 출력, 감시 함수가 같은 점에서 차례로 부른다).
- **분해 재사용:** 선형 회로망의 야코비안은 모드로만 정해진다. 모드가 마지막 분해 때와 같으면 분해를 다시 하지 않는다.

### 5. 모드 맞추기 (`mode_settling.jl`)

감시 함수의 방향이 +1이면 "g ≤ 0이 지금 모드와 맞는 쪽"이다. 방향 0은 부품의 `settled_mode`가 정한다. 규칙 (시제품 `network_block.jl`의 `refresh_mode!`, `start_mode!`):

반복 (상한 2 × 부품 수 + 2번, 넘으면 `ArgumentError("network modes did not settle at t = $t")`):
1. 지금 모드로 대수 풀이를 하고 감시 함수를 계산한다.
2. 부품 추가 순서로, 고정된 부품(아래)이 아닌 부품의 감시 함수를 본다:
   - 방향 0: `settled_mode`가 지금 모드와 다르면 바꾼다. g = 0이고 시작 탐침 점이 있으면 (6절) 그 점에서 지금 모드로 대수 풀이를 한 값으로 `settled_mode`를 부른다.
   - 방향 +1: g > 0이면 `next_mode`로 바꾼다. g = 0이고 시작 탐침 점이 있으면 그 점에서 지금 모드로 계산한 g의 부호가 양이면 바꾼다.
   - 탐침 점의 풀이는 그 반복에서 처음 필요할 때 한 번 하고, 지금 점의 풀이로 돌아온다.
   - 한 부품을 바꾸면 2.를 멈추고 1.로 돌아간다.
3. 바뀐 부품이 없으면 끝낸다.

- **사건 뒤:** `apply_event!`가 바꾼 부품은 이 반복에서 **고정**한다 (전환 직후 감시 함수가 0 근처라 반올림으로 부호가 틀릴 수 있다. 고치면 모드가 앞뒤로 흔들린다). 고정 목록은 블록 내부 상태에 두고, 맞추기가 끝나면 비운다.
- 시작 탐침 점은 시작(6절)에서만 쓴다.

### 6. `NuriSystem` 변경: 시작 탐침 (문제 기록 1.33)

015의 사건 적분기는 재시작 직후 첫 걸음의 왼쪽 값을 t₀ + δ에서 읽는다. 그래서 시작 모드가 틀리면 사건을 놓친다. 시작 모드를 정할 때 미래의 부호가 필요하다.

- 새 블록 함수 (내보냄): `start_mode!(mode, block, x, u, t, x_probe, u_probe, t_probe)`. 기본 메서드는 `refresh_mode!(mode, block, x, u, t)`를 부른다. 그래서 기존 블록의 동작은 바뀌지 않는다.
- `simulate_events`의 시작 (지금 `refresh_event_modes!(rhs, ranges, x, first(times))`) 을 바꾼다:
  1. 지금과 같은 `refresh_event_modes!`를 먼저 한다 (위쪽 `Switch` 같은 블록의 처음 모드를 맞춘 뒤 탐침 입력을 계산해야 한다).
  2. δ = 1e-9 × (t_end − t₀).
  3. 지금 모드 그대로 Euler 걸음 3번: x₀ ← x, x_{j+1} = x_j + δ f(x_j, t₀ + j δ) (j = 0, 1, 2). f는 시스템 우변 `rhs`다. x_p = x₃, t_p = t₀ + 3δ.
  4. 모든 블록 출력을 (x_p, t_p)에서 계산하고 블록마다 입력 u_p를 복사한다.
  5. 모든 출력을 (x, t₀)에서 다시 계산하고, 사건 블록마다 `start_mode!(내부 상태, 블록, x 구간, u, t₀, x_p 구간, u_p, t_p)`를 부른다.
- 검수 에이전트가 이 순서를 시제품으로 흉내 내어 `benchmarks/run.jl`을 돌렸다: 사건 시뮬레이션 41개가 탐침을 지났고, 출력이 main과 문자 단위로 같았다 (문제 기록 1.39).
- 사건 뒤의 `refresh_event_modes!`는 바꾸지 않는다.
- 이유 (주석에 쓴다): 걸음 1번은 1차 도함수가 0인 시작(인덕터 뒤 다이오드 전압 ∝ t²)을 0으로 본다. 2번, 3번은 시제품에서 같은 결과였다. 3번은 3차까지 본다.
- 이 탐침은 적분기 통계(우변 호출 수)에 들어가지 않는다. 기존 사건 블록의 결과는 비트 단위로 같아야 한다.

### 7. `NetworkBlock` (`network_block.jl`)

`NetworkBlock(network)`은 회로망을 복사하고 부품을 **구체 타입별 묶음**(같은 구체 타입의 벡터들의 튜플)으로 바꾼다. 조립, 우변, 출력, 감시 함수는 이 튜플을 돌며 타입이 정해진 호출만 한다 (NuriSystem 016의 커널 묶음과 같은 생각). 부품마다의 `LocalView`도 같은 묶음 순서로 둔다.

| NuriSystem 함수 | 값 |
|---|---|
| `n_inputs`, `n_outputs`, `n_states`, `initial_state` | 부품 합계, 추가 순서 |
| `has_direct_feedthrough` | 입력이 있으면 `true` (출력이 입력에 대수적으로 닿을 수 있다. 대수 루프는 NuriSystem이 푼다) |
| `n_events`, `event_directions`, `event_terminal` | 감시 함수 합계, 방향, 모두 `true` |
| `simulation_internal_state` | 모드, z, F, J, LU, 고정 목록, 재사용 값을 담은 가변 구조체 (시뮬레이션마다 새로) |
| `simulation_derivatives!`, `simulation_output!` | 대수 풀이 뒤 dx/dt, 출력 |
| `event_values!`, `apply_event!`, `refresh_mode!`, `start_mode!` | 5절 |
| `derivatives!`, `outputs!` (작업 공간 없는 5인자) | 새 내부 상태를 만들고 `refresh_mode!`로 모드를 맞춘 뒤 계산 |

**성능 요구 (시제품 1.36):** 예비 실행 뒤 `simulation_derivatives!`, `simulation_output!`, `event_values!`의 할당은 0 byte다. 부품 추상 타입의 벡터(`Vector{Component}`)를 우변에서 돌지 않는다.

### 8. 전기 부품

포트 1 = +(p), 포트 2 = −(n). 식과 기본값은 Simscape R2026a Foundation 원본(`.ssc`)과 같다 (문제 기록 1.34). 생성자는 키워드 인자이고 이름에 단위를 쓴다. 매개변수 검사는 `ArgumentError` (Simscape의 `assert`와 같은 조건).

| 타입 | 키워드 (기본값) | 식 |
|---|---|---|
| `Resistor` | `resistance_Ohm` (1) | i = v / R, R > 0 |
| `Capacitor` | `capacitance_F` (1e-6), `series_resistance_Ohm` (1e-6), `parallel_conductance_S` (0), `initial_voltage_V` (0) | v = r i + v_c, i = c dv_c/dt + g v_c. 상태 v_c, 내부 미지수 i. c > 0, r ≥ 0, g ≥ 0 |
| `Inductor` | `inductance_H` (1e-6), `series_resistance_Ohm` (0), `parallel_conductance_S` (1e-9), `initial_current_A` (0) | v = r i_L + l di_L/dt, i = g v + i_L. 상태 i_L. l > 0, r ≥ 0, g ≥ 0 |
| `DCVoltageSource` | `voltage_V` (1) | v = v0. 내부 미지수 i |
| `ACVoltageSource` | `amplitude_V` (1), `shift_deg` (0), `frequency_Hz` (60) | v = amp sin(2π f t + shift). f > 0 |
| `DCCurrentSource` | `current_A` (1) | q = −i0 (+ 포트 밖으로 i0를 내보낸다) |
| `ACCurrentSource` | `amplitude_A` (1), `shift_deg` (0), `frequency_Hz` (60) | q = −amp sin(2π f t + shift) |
| `ControlledVoltageSource` | 없음 | v = u₁. 입력 1 |
| `ControlledCurrentSource` | 없음 | q = −u₁ (+ 포트 밖으로). 입력 1 |
| `VoltageSensor` | 없음 | 출력 = v_p − v_n. 전류 0 |
| `CurrentSensor` | 없음 | v_p = v_n, 출력 = p에서 n으로 지나는 전류. 내부 미지수 i |

v = v_p − v_n, q는 2절의 흐름량이다. 위 표의 "i"는 + 포트로 들어가는 전류다. 위상 `shift_deg`는 도 [deg]이며 식에서 라디안으로 바꾼다.

### 9. 다이오드 (`diodes.jl`)

**`PiecewiseLinearDiode(; forward_voltage_V=0.6, on_resistance_Ohm=0.3, off_conductance_S=1e-8)`** (Simscape Diode 구간 선형 모델의 식, 기본값도 같다)
- 켜짐 (v > V_f): i = (v − V_f) / R_on + G_off V_f. 꺼짐: i = G_off v.
- R_on = 0, G_off = 0도 받도록 매개변수 s 하나로 쓴다 (Modelica DIsc1): 꺼짐 v = V_f + s, i = G_off (V_f + s). 켜짐 v = V_f + R_on s, i = s + G_off V_f. 내부 미지수 s, 부품 식 (v_p − v_n) − v(s) = 0.
- 감시 함수 1개, 방향 +1: 꺼짐 g = s, 켜짐 g = −s. 모드 0 꺼짐, 1 켜짐. `next_mode`는 1 − mode.
- 매개변수: V_f ≥ 0, R_on ≥ 0, G_off ≥ 0 (Simscape와 달리 0을 받는다. 문제 기록 1.13).
- `ideal_diode()` = `PiecewiseLinearDiode(; forward_voltage_V=0, on_resistance_Ohm=0, off_conductance_S=0)`.

**`ExponentialDiode(; saturation_current_A=1e-12, emission_coefficient=1.0, temperature_K=298.15, reverse_cutoff=false)`** (Simscape Diode 지수 모델, 매개변수화 "IS와 N", 직렬 저항 0, 접합 용량 0)
- U_T = k T / q (k = 1.380649e-23 J/K, q = 1.602176634e-19 C). i = I_S (exp(v / (N U_T)) − 1).
- v / (N U_T) > 80이면 지수를 접선으로 잇는다 (값과 기울기 연속, 시제품 `EXPONENT_LIMIT`).
- `reverse_cutoff = true` (C21 차단형): v ≤ 0에서 i = 0. 감시 함수 g = v, 방향 0. 모드 0은 v ≤ 0 쪽, 1은 v > 0 쪽. `settled_mode`: v > 0이면 1, v < 0이면 0, v = 0이면 그대로.
- `is_linear`는 `false`.
- **Newton 걸음 제한 (SPICE `pnjlim` 원식, 문제 기록 1.24):** V_crit = N U_T ln(N U_T / (√2 I_S)). 지금 전압 v_old, Newton이 제안한 전압 v_new = v_old + Δv (z ← z − Δz이므로 Δv = −(Δz_p − Δz_n)).
  - v_new ≤ V_crit 이거나 |Δv| ≤ 2 N U_T 이면 s = 1.
  - v_old / (N U_T) > 80 (접선 구간)이면 s = 1.
  - v_old > 0이면 a = 1 + Δv / (N U_T). a > 0이면 v_lim = v_old + N U_T ln(a), 아니면 v_lim = V_crit.
  - v_old ≤ 0이면: v_new ≤ 0이면 s = 1. 아니면 v_lim = N U_T ln(v_new / (N U_T)).
  - s = (v_lim − v_old) / Δv. 이 s가 0 < s ≤ 1 밖이면 s = 1로 둔다 (제한하지 않는다).
  - 이유: SPICE 원식은 전압이 내려가는 걸음(예: v_old = 0.8 V, Δv = −0.1 V, a < 0 → v_lim = V_crit)에서 s ≈ 4.25를 만든다. 내려가는 걸음은 지수가 작아지므로 제한할 필요가 없다. I_S가 아주 커서 V_crit < 0이면 v_new ≤ 0에서 로그 인수가 0 이하가 된다 (구현 에이전트 질문 2, 2026-11-27).

### 10. CLI (`network_case.jl`)

`__init__`에서 `NuriSystem.register_block_type!("electrical_network", …)`로 등록한다 (NuriHeat의 `heat_rod`와 같은 방식). `bin/nuri.jl`에 `using NuriNetwork`를 더한다.

```toml
[[block]]
name = "circuit"
type = "electrical_network"

[[block.component]]
name = "u0"
type = "ac_voltage_source"
nodes = ["source", "ground"]
amp = 1.0
shift = 180.0
frequency = 150e3
```

| `type` | 매개변수 (Simscape 이름, 없으면 8·9절 기본값) |
|---|---|
| `resistor` | `R` |
| `capacitor` | `c`, `r`, `g`, `vc` |
| `inductor` | `l`, `r`, `g`, `i_L` |
| `dc_voltage_source` | `v0` |
| `ac_voltage_source` | `amp`, `shift` [deg], `frequency` [Hz] |
| `dc_current_source` | `i0` |
| `ac_current_source` | `amp`, `shift`, `frequency` |
| `controlled_voltage_source`, `controlled_current_source` | 없음 |
| `voltage_sensor`, `current_sensor` | 없음 |
| `diode` | `model` = `"piecewise_linear"` (`Vf`, `Ron`, `Goff`), `"ideal"`, `"exponential"` (`IS`, `N`, `T` [K], `cutoff` = false) |

- 모르는 `type`, `model`, 매개변수 이름은 `ArgumentError` (가능한 이름을 메시지에 적는다).
- 블록의 입력 포트는 제어 원천의 추가 순서, 출력 포트는 센서의 추가 순서다.
- 예제 3개를 더한다 (`examples/system/`): `c21_diode.toml` (이상 다이오드, `dopri5`, rtol 1e-8, atol 1e-11, 500 µs, 기록 100), `rectifier.toml` (정류기, `bdf`, 1e-8, 1e-11, 40 ms, 기록 80), `rc_ramp.toml` (`constant` → `integrator` → 제어 전압원, E6 회로, `ndf`). CLI 출력과 같은 회로의 API 결과가 같아야 한다 (테스트 11).

## 단위 테스트 (`packages/NuriNetwork/test/`)

기준값은 아래 "벤치마크 회로" 절의 해석해다. 상대 오차 = 출력 성분마다 (최대 절대 오차 / 기준의 최대 크기)의 최댓값. 허용 오차를 적지 않은 실행은 atol = 1e-3 rtol이고 `simulate`는 기록 101개(`n_steps = 100`)다.

1. **조립 오류:** 같은 부품 이름, 포트 수 불일치, 빈 회로망, 다른 분야의 포트(테스트 안에서 분야 하나와 그 분야의 저항을 정의한다)를 같은 절점에 이음 → `ArgumentError`.
2. **매개변수 검사:** R ≤ 0, c ≤ 0, l ≤ 0, r < 0, g < 0, f ≤ 0, V_f < 0, I_S ≤ 0, N ≤ 0, T ≤ 0 → `ArgumentError`.
3. **부품 식 E1~E7:** DOPRI5, BDF, NDF 각각 rtol 1e-10에서 해석해와 상대 오차: DOPRI5 ≤ 2e-9, BDF·NDF ≤ 1e-8 (시제품 최대 4.2e-10, 2.8e-9).
4. **종속 상태 (특이 오류):** 아래 다섯 회로를 `simulate`하면 메시지에 `"singular network equations"`가 있는 `ArgumentError`. 모든 커패시터 r = 0, 인덕터 g = 0으로 둔다.
   (가) 1 V 직류 - 1 Ω - 절점 a, a에 커패시터 2개 병렬. (나) 1 V 직류 전압원과 커패시터 병렬. (다) 1 V 직류 - 인덕터 - 절점 m - 인덕터 - 1 Ω (m에 다른 부품 없음). (라) 1 mA 직류 전류원 - 인덕터 직렬 (사이 절점에 다른 부품 없음). (마) 1 V 직류 - 1 Ω - 절점 a, a에 이상 다이오드와 커패시터 병렬 (다이오드가 순방향이라 켜짐).
5. **직렬 저항은 종속을 없앤다:** 4 (가)의 두 커패시터(1 µF, 2 µF)에 r = 0.01 Ω을 주면 BDF·NDF 1e-8로 오류 없이 풀리고, 끝 시각(10 ms) 절점 전압이 1 V와 1e-6 이하로 맞는다. (Simscape 기본값 r = 1e-6 Ω은 빠른 모드가 약 1.3e-12 s라 지금 BDF가 t = 0에서 멈춘다. 문제 기록 1.37, 범위 밖.)
6. **처음부터 순방향:** 5 V 직류 - 1 kΩ - 전류 센서 - 다이오드 - 접지. 이상: 출력이 5e-3 A와 1e-12 이하. 지수(I_S 1e-12, N 1.8): 출력 전류와 다이오드 식 I_S(exp(v_D/(N U_T)) − 1)의 차가 1e-12 A 이하 (v_D는 전압 센서로 읽는다).
7. **시작 탐침 (문제 기록 1.33):**
   (가) `constant(1000)` → `integrator(0)` → 제어 전압원 - 1 kΩ - 전류 센서 - 이상 다이오드. DOPRI5, BDF, NDF 1e-8, t_end 1 ms: 전류와 t [A]의 차 ≤ 1e-12.
   (나) 교류 1 V, 0°, 1 kHz - 100 Ω - 인덕터 1 mH (r = 0, g = 0) - 전류 센서 - 절점 d, d에 1 MΩ과 이상 다이오드 병렬. 세 방법 1e-8, t_end 1 ms: 사건 1개, 그 시각이 5.10e-4 s와 1e-5 s 이하 (처음부터 켜졌다가 한 번 꺼짐), 최대 전류 > 9e-3 A.
   (다) (나)의 다이오드를 차단형 지수 다이오드(I_S 1e-8 A, N U_T = 26 mV)로 바꾼다. 세 방법 1e-8: 사건 1개 (5.0e-4 s와 1e-5 s 이하), 최대 전류 > 6e-3 A, 같은 회로를 전체 곡선 지수 다이오드로 푼 BDF 결과와 전류 차이 ≤ 1e-7 A (검수 에이전트 측정: 6.50e-3 A, 차이 1.0e-8 A. 방향 0 감시 함수의 시작 탐침이 없으면 BDF·NDF는 최대 1e-6 A로 틀린다, 1.38).
8. **동시 전환:** 5 sin(2π 1 kHz t) V - 100 Ω - 절점 1 - 다이오드들 - 접지, 절점 1에 인덕터 10 mH (r = 0, g = 0)와 전압 센서. 같은 구간 선형 다이오드(0.3 V, 1 Ω, 1 µS) 2개 직렬과 (0.6 V, 2 Ω, 0.5 µS) 1개를 세 방법 1e-10, t_end 3 ms, 기록 301로 푼다. 출력 상대 차이 ≤ 1e-8, 사건 수 14와 7.
9. **직접 전달:** 제어 전압원 - 전류 센서 - 1 kΩ - 커패시터 1 µF (v_c(0) = 1 V, r = 0, g = 0), 커패시터에 전압 센서.
   (가) 전압 센서 → `integrator(0)` → 제어 전압원: x = [v_C, w], dv_C/dt = (w − v_C)/τ, dw/dt = v_C, τ = 1 ms. 해석해 exp(A t)[1, 0].
   (나) 전류 센서 → `gain(−500)` → 제어 전압원 (대수 루프): v_C = exp(−t / (1.5 kΩ × 1 µF)).
   세 방법 1e-10, t_end 5 ms: v_C 오차 ≤ 1e-8 V.
10. **Newton 제한:** `newton_step_scale`을 직접 부른다 (I_S 1e-8, N U_T = 26 mV): (가) v_old = 0.5, Δv = 2 → s = (26e-3 ln(1 + 2/26e-3)) / 2와 1e-14 이하. (나) v_old = −7.3e7, Δv = 7.3e7 + 0.7 → v_lim = 26e-3 ln(0.7/26e-3). (다) Δv = 0.04 (≤ 2 N U_T) → s = 1. (라) v_new ≤ V_crit → s = 1. (마) v_old = 0.8, Δv = −0.1 → s = 1 (원식은 4.25). (바) I_S = 0.026 A (V_crit < 0), v_old = −1, Δv = 0.995 (v_new = −0.005) → s = 1.
11. **CLI:** 예제 3개가 실행되고, 같은 회로를 API로 만든 결과와 기록이 `==`이다.
12. **할당과 분해 재사용:** C21 구간 선형 블록에서 예비 실행 뒤 `simulation_derivatives!`, `simulation_output!`, `event_values!`의 `@allocated`가 0. E1 회로를 BDF 1e-8로 풀 때 LU 분해 횟수가 1 (블록 내부 상태에 분해 횟수 셈을 둔다). C21 이상 다이오드를 DOPRI5 1e-8로 풀 때 분해 횟수 ≤ 2 × 사건 수 + 4.

`test/cleanup.jl`의 패키지 목록에 `NuriNetwork`를 더한다. `packages/NuriSystem/test/`에는 `start_mode!` 기본 메서드가 `refresh_mode!`와 같은 결과를 내는 테스트를 더한다.

## 벤치마크 회로

### 부품 회로 E1~E7 (시제품 `component_check.jl`, Simscape `benchmarks/matlab/simscape_components.m`)

전류 센서와 전압 센서가 모든 회로에 있다. 출력 1 = 전류 [A], 출력 2 = 전압 [V]. 적지 않은 커패시터·인덕터의 r, g와 처음 값은 0이다.

| 회로 | 구성 (모두 접지로 닫힘) | 끝 시각 | 해석해 |
|---|---|---|---|
| E1 | 직류 2.5 V - 1 kΩ - 전류 센서 - 커패시터 (2.2 µF, r 47 Ω, g 1e-4 S, v_c 0.3 V). 전압 센서는 커패시터 단자 | 10 ms | a = (1/(R+r) + g)/c, b = V0/((R+r)c), v_c = b/a + (v_c0 − b/a)e^{−at}, i = (V0 − v_c)/(R+r), v = v_c + r i |
| E2 | 직류 1.5 V - 10 Ω - 전류 센서 - 인덕터 (4.7 mH, r 3.3 Ω, g 1e-3 S, i_L 0.02 A). 전압 센서는 인덕터 단자 | 5 ms | a = (R/(1+Rg) + r)/l, b = V0/((1+Rg) l), i_L = b/a + (i_L0 − b/a)e^{−at}, v = (V0 − R i_L)/(1+Rg), i = (V0 − v)/R |
| E3 | 교류 (3 V, 30°, 1 kHz) - 50 Ω - 인덕터 10 mH - 전류 센서 - 커패시터 1 µF. 전압 센서는 커패시터 | 5 ms | x = [i_L, v_C], x' = A x + b sin(ωt + φ), A = [−R/l −1/l; 1/c 0], b = [1/l, 0]. 특수해 x_p(t) = Im((jωI − A)⁻¹ b amp e^{j(ωt+φ)}), x = e^{At}(x0 − x_p(0)) + x_p(t) |
| E4 | 직류 전류원 3 mA (+ 포트가 절점 1). 절점 1 - 커패시터 2 µF, 절점 1 - 전류 센서 - 500 Ω. 전압 센서는 절점 1 | 5 ms | v = i0 R (1 − e^{−t/RC}), i = v/R |
| E5 | 교류 전류원 (2 mA, −45°, 500 Hz), 커패시터 1 µF, 전류 센서 - 1 kΩ (E4와 같은 배치) | 10 ms | 1차 선형계 (A = −1/(RC), b = 1/c), E3과 같은 방법, i = v/R |
| E6 | `constant(1000)` → `integrator(0)` → 제어 전압원 - 1 kΩ - 전류 센서 - 커패시터 1 µF | 5 ms | τ = RC, v = k(t − τ + τ e^{−t/τ}), i = k c (1 − e^{−t/τ}) |
| E7 | `constant(2)` → `integrator(0)` → 제어 전류원 (E4와 같은 배치, 2 µF, 500 Ω) | 5 ms | v = k R (t − τ + τ e^{−t/τ}), i = v/R |

Simscape 쪽은 Ramp 블록(기울기 1000, 2) → Simulink-PS 변환기 → 제어 원천이다. Simscape 결과(ode15s, rtol 1e-10, atol 1e-13, 기록 101개): `benchmarks/data/simscape_components_E1.csv` … `E7.csv` (열 t, 전류, 전압). Simscape 대 해석해 상대 차이 (검수 에이전트 측정): E1 1.8e-10, E2 2.4e-10, E3 3.5e-9, E4 2.5e-10, E5 1.6e-9, E6 1.4e-10, E7 9.9e-12.

### 다이오드 회로

| 회로 | 구성 | 자체 기준해 (`benchmarks/data/`) | Simscape (`benchmarks/data/`) |
|---|---|---|---|
| C21 이상 | ARGESIM C21 (문제 기록 머리): u0 = −sin(2π 150 kHz t) (교류 1 V, 180°) - R1 1 kΩ - L 25.3 µH - 전류 센서 - 절점 A. A - R2 20 Ω - C 100 nF (전압 센서) - 접지. A - 다이오드(양극) - 접지. L, C의 r = g = 0. 500 µs | `electrical_c21_ideal_reference.csv` (BigFloat 닫힌 해, 5001행, 열 t, i, uC), 사건 150개 `electrical_c21_ideal_events.csv` | 대응 없음 (Simscape에 이상 다이오드가 없다, 1.7, 1.13) |
| C21 구간 선형 | 같은 회로, 다이오드 (V_f 10 mV, R_on 5 Ω, G_off 1 µS) | `electrical_c21_pwl_reference.csv` (DOP853 두 허용 오차), 전환 150개 `electrical_c21_pwl_switches.csv` | `simscape_electrical_c21_pwl.csv` (ode45 1e-10, 기준해와 1.2e-12) |
| C21 Shockley 전체 | 지수 다이오드 I_S 1e-8 A, N = 26 mV / U_T(298.15 K) | `electrical_c21_shockley_full_reference.csv` (DOP853 대 Radau) | `simscape_electrical_c21_shockley.csv` (기준해와 2.1e-10) |
| C21 Shockley 차단형 | 같은 지수 다이오드, `reverse_cutoff = true` | `electrical_c21_shockley_cutoff_reference.csv`, 꺾임 149개 `electrical_c21_shockley_cutoff_kinks.csv` | 대응 없음 |
| 반파 정류기 | 교류 5 V, 0°, 50 Hz - 지수 다이오드 (I_S 1e-12 A, N 1.8, 298.15 K) - 절점 out. out - 1 kΩ - 접지, out - 10 µF (r = g = 0, 전압 센서) - 접지. 40 ms | `electrical_rectifier_reference.csv` (DOP853 대 Radau 1.3e-12 V, 4001행, 열 t, uC) | `simscape_electrical_rectifier.csv` (기준해와 3.0e-7. Simscape 다이오드 안의 차이, 1.35) |

## 벤치마크 (`benchmarks/bench_electrical_network.jl`)

출력 줄은 모두 `ELECTRICAL`로 시작하고 회로, 방법, 허용 오차, 상대 오차(또는 차이), 사건 수를 쓴다. 기존 벤치마크 줄은 문자 단위로 같아야 한다 (`Test Summary` 줄부터 끝까지는 비교하지 않는다).

**B1. 다이오드 회로 대 자체 기준해** (기준해와 같은 기록 수: C21 `n_steps = 5000`, 정류기 4000; atol = 1e-3 rtol). 한계는 검수 에이전트가 시제품 어댑터로 잰 값(아래 괄호)의 약 3배다.

| 회로 | 방법 | rtol 1e-6 | 1e-8 | 1e-10 |
|---|---|---|---|---|
| C21 이상 | DOPRI5 | 3e-6 (9.5e-7) | 4e-8 (1.1e-8) | 3e-10 (9.2e-11) |
| C21 이상 | BDF, NDF | 2e-5 (5.7e-6) | 4e-7 (1.3e-7) | 9e-9 (2.7e-9) |
| C21 구간 선형 | DOPRI5 | 3e-6 (9.8e-7) | 2e-8 (6.5e-9) | 2e-10 (5.5e-11) |
| C21 구간 선형 | BDF, NDF | 3e-5 (9.4e-6) | 8e-7 (2.5e-7) | 2e-8 (5.3e-9) |
| C21 Shockley 전체 | DOPRI5 | 3e-6 (9.4e-7) | 2e-8 (6.5e-9) | 2e-10 (5.6e-11) |
| C21 Shockley 전체 | BDF, NDF | 8e-5 (2.5e-5) | 2e-6 (6.3e-7) | 5e-8 (1.4e-8) |
| C21 차단형 | DOPRI5 | 4e-6 (1.3e-6) | 4e-8 (1.1e-8) | 3e-10 (9.2e-11) |
| C21 차단형 | BDF, NDF | 1e-4 (3.4e-5) | 2e-6 (6.5e-7) | 5e-8 (1.4e-8) |
| 정류기 | DOPRI5 | 6e-6 (1.7e-6) | 2e-7 (6.5e-8) | 2e-9 (5.9e-10) |
| 정류기 | BDF, NDF | 3e-5 (7.3e-6) | 4e-7 (1.2e-7) | 4e-9 (1.3e-9) |

사건 수: C21 이상과 구간 선형은 모든 실행에서 150, 차단형은 149, Shockley 전체와 정류기는 0. 1e-10에서 사건(꺾임) 시각과 기준 시각의 최대 차이도 출력한다 (판정하지 않는다).

**B2. 다이오드 회로 대 Simscape** (rtol 1e-10, 같은 기록 수): C21 구간 선형 DOPRI5 ≤ 3e-10, BDF·NDF ≤ 2e-8. Shockley 전체 DOPRI5 ≤ 5e-10, BDF·NDF ≤ 5e-8. 정류기 모든 방법 ≤ 4e-7. (한계 = B1의 1e-10 한계 + Simscape와 기준해의 차이.)

**B3. 부품 회로 E1~E7** (기록 101): 해석해 대비 rtol 1e-6에서 DOPRI5 ≤ 1e-5, BDF·NDF ≤ 3e-5 (시제품 최대 2.4e-6, 7.8e-6). rtol 1e-10에서 단위 테스트 3과 같은 한계. Simscape CSV 대비 rtol 1e-10에서 모든 방법 ≤ 1.5e-8.

## 속도 (검수 에이전트가 같은 컴퓨터에서 판정)

### 새 측정

- `benchmarks/compare/electrical_work_precision.jl`을 만든다. `benchmarks/matlab/simscape_electrical.m`(검수 에이전트가 만들었다)과 같은 문제(C21 구간 선형, C21 Shockley 전체, 정류기), 같은 매개변수, 기록 101개, 같은 허용 오차 격자(rtol = 10^−(3 + m/4), m = 4, 6, …, 32, atol = 1e-3 rtol), 같은 scd(출력 성분마다 최대 절대 오차 / 기준해 최대 크기의 최댓값의 −log10, 기준해 행은 101개 기록 시각의 행), 방법 `dopri5`, `bdf`, `ndf`. 시간은 `docs/timing-method.md` 3절 1 (7번, 처음 2번 버림, 0.1 s보다 짧으면 묶음). CSV 형식은 015와 같다. 시제품 `electrical_work_precision_proto.jl`의 구조를 따른다.
- `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"electrical"`을 더한다: `matlab_function = "simscape_electrical"`, 쌍 (dopri5, ode45), (bdf, ode15s), (ndf, ode15s), `report_only = [("c21_pwl", "dopri5", "ode45"), ("c21_shockley", "dopri5", "ode45")]` (2026-11-27 사용자 결정, 문제 기록 1.36).

### 합격 기준

1. `alternating_timing.jl electrical 10`: 판정 쌍마다 맞춘 점 5개 이상, 모든 점의 10회차 중앙값 ≤ 1.0. 보고만 하는 쌍의 비는 보고서에 적는다.
2. 기존 속도 유지:
   - `alternating_timing.jl events_system 10`이 계속 합격한다 (016 기준).
   - `block_speed.jl measure`를 main과 이 작업 브랜치에서 번갈아 3회차 잰다 (각 `measure … 3`). 모델마다 (이 작업 ÷ main) 실행 시간 비 3개의 중앙값 ≤ 1.05. (저장된 `block_speed_main.csv`와의 판정은 컴퓨터 속도 변화에 약해서 쓰지 않는다. 문제 기록 1.32)

구현 에이전트는 MATLAB을 실행하지 못한다. `electrical_work_precision.jl`이 실행되고 CSV를 쓰는지만 확인하고, 보고서에 한 번 실행한 Nuri 쪽 표를 적는다.

## 허용 의존성

새 외부 의존성 없음. `NuriNetwork`의 코드는 `NuriCore`, `NuriSystem`만 쓴다. 테스트는 방법 타입(`DormandPrince`, `BDF`, `NDF`)을 위해 `NuriODE`를 쓸 수 있다 (검수 에이전트가 `[extras]`와 `test` 대상에 넣어 두었다). `Project.toml`과 `Manifest.toml`은 고치지 않는다.

## 합격 기준

1. 패키지마다 단독 `Pkg.test()`와 루트 `Pkg.test()`가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 새 줄은 `ELECTRICAL`로 시작하는 줄뿐이고, 기존 줄은 문자 단위로 같다.
3. 기존 예제의 CLI 출력은 문자 단위로 같다. 새 예제 3개가 실행된다.
4. 단위 테스트 1~12와 벤치마크 B1~B3를 만족한다.
5. 속도 합격 기준 1, 2 (검수 에이전트).
6. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 공개 함수의 docstring은 식을 포함한다.
7. `docs/reports/017b-electrical-network.md`가 있다. 보고서는 B1~B3의 표, 테스트 12의 할당·분해 횟수, `electrical_work_precision.jl` 한 번의 Nuri 쪽 표, 시제품과 다른 점을 포함한다.

## 판정 기준의 이유

| 규칙 | 막는 문제 | 겪은 예 |
|---|---|---|
| 자체 기준해와 Simscape 둘 다와 비교 | Simscape만 보면 Simscape의 오차를 정답으로 삼는다. 자체 기준해만 보면 모델 식을 잘못 옮긴 것을 못 잡는다 | 정류기 Simscape는 기준해와 3e-7 다르다 (1.35). E1~E7은 Simscape 원본 식을 확인하고서야 전류원 부호를 정했다 (1.34) |
| 한계 = 시제품 측정의 약 3배 | 구현이 계산 순서를 바꾸면 오차가 조금 달라진다. 너무 넓으면 회귀를 못 잡는다 | 017a에서 밀집 출력으로 BDF 1e-10 오차가 1.1e-9 → 2.6e-9로 바뀌었다 (1.27) |
| 시작 탐침 Euler 3걸음, 방향 +1과 0 모두 | 시작 모드가 틀리면 015 사건 적분기는 사건을 놓친다 | 램프 입력 다이오드가 끝까지 꺼짐, t²로 오르는 다이오드 전압 (1.33), 차단형 지수 다이오드 (1.38) |
| 할당 0, 구체 타입 묶음, 분해 재사용 | 속도 판정 실패 | 시제품 우변 2.59 µs, 2304 byte. C21 BDF↔ode15s 중앙 1.08~1.19 (1.36) |
| C21 DOPRI5↔ode45는 보고만 | 강성 회로에서 양함수 방법의 걸음 조절 차이를 구현의 질로 읽는다 | 같은 걸음 수에서 Simscape ode45 오차가 100배 작고, scipy RK45는 Nuri와 같다 (1.36, 사용자 결정) |
| 기존 속도는 main과 번갈아 잰 비 | 저장된 기준값은 컴퓨터 속도 변화에 약하다 | 017a 검수에서 main 자체가 기준 CSV보다 1.48~1.76배 느렸다 (1.32) |

## 범위 밖

- 종속 상태 줄이기 (병렬 커패시터, 같은 절점의 두 질량 등): 묶음 2. 이 작업은 분명한 오류로 멈춘다.
- 기계·자기·열 부품, 006/008 열회로망을 핵심으로 옮기기: 묶음 2.
- 고정 간격 풀이기(Euler, Heun, RK4)의 사건 처리: 017c. 이 작업의 `NetworkBlock`은 감시 함수가 있으면 015처럼 가변 간격 방법만 받는다 (지금 오류 메시지 그대로).
- 다이오드 확장 (표, 직렬 저항, 접합 용량, 항복, 역회복, 온도 의존): 문제 기록 1.15.
- 희소 행렬 LU, 출력별 직접 전달 구조 (`output_dependencies`는 기본값). 큰 회로망의 속도는 나중 작업이다.
- 강성 구간의 DOPRI5 걸음 조절 조사 (1.36).
- 시간 상수가 1e-12 s 근처인 극단 강성 (예: Simscape 기본값 r = 1e-6 Ω 커패시터의 병렬 연결). 지금 BDF는 t = 0에서 "step size too small"로 멈춘다 (1.37).
