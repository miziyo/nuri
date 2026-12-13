# 057a — 각도 기반 (AB) 회전 블록 핵심 14개

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, "기능 우선", `packages/NuriNetwork/src/domains.jl`, `component_interface.jl`, `physical_network.jl` (`add_component!`, `network_layout`), `mechanical_rotational.jl`, `mechanical_sources_sensors.jl`, `network_case.jl` (`NETWORK_COMPONENT_TYPES`), `benchmarks/actuator_fixtures.jl` (망 fixture의 꼴), `docs/tasks/056b-scattered-lookup-tables.md` (fixture, 벤치마크, 예제의 꼴)를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/057-ab-pb/notes.md`: Simscape AB/PB 영역 조사, 초기화 실험, 작업 나누기.
- `prototypes/057-ab-pb/ab_prototype.jl`: 시험 모델 A1~A3을 기존 속도 기반 블록 (`RotationalSpring`, `Inertia`, `TorqueSensor` 등)으로 만들고 시작 상태를 손으로 넣은 시제품과 측정. AB 블록은 만들지 않았다.
- `benchmarks/matlab/ab_rotational_models.m` (시험 모델), `ab_rotational_reference.m` (기준해), `simscape_ab_rotational.m` (Simscape 모델).
- `benchmarks/data/ab_rotational_reference_A*.csv` (기준해), `simscape_ab_rotational_A*.csv` (Simscape 결과).

이 명세에 쓰지 않은 026~056b의 규칙은 그대로 둔다.

## 목표

Simscape Foundation의 각도 기반 회전 (Rotational, AB) 블록 가운데 선형 핵심 14개를 만든다 (2026-12-13 사용자 결정: 남은 Foundation 블록 ③ 각도·위치 기반 기계. 마찰·정지 블록, 각도 구동기, 기구, PB 블록은 057b~057e).

| Simscape 블록 | Nuri 부품 | 포트 | CLI `type` |
|---|---|---|---|
| Inertia (AB) | `InertiaAB` | B, F | `inertia_ab` |
| Rotational Spring (AB) | `RotationalSpringAB` | B, F | `rotational_spring_ab` |
| Rotational Damper (AB) | `RotationalDamperAB` | B, F | `rotational_damper_ab` |
| Rotational Inerter (AB) | `RotationalInerterAB` | B, F | `rotational_inerter_ab` |
| Rotational Spacer (AB) | `RotationalSpacerAB` | B, F | `rotational_spacer_ab` |
| Initial Relative Angle (AB) | `InitialRelativeAngleAB` | B, F | `initial_relative_angle_ab` |
| Torque Actuator (AB) | `TorqueActuatorAB` | B, F, 입력 S | `torque_actuator_ab` |
| External Torque Source (AB) | `ExternalTorqueSourceAB` | R, 입력 S | `external_torque_source_ab` |
| Angular Velocity Actuator (AB) | `AngularVelocityActuatorAB` | B, F, 입력 S | `angular_velocity_actuator_ab` |
| External Angular Velocity Source (AB) | `ExternalAngularVelocitySourceAB` | R, 입력 S | `external_angular_velocity_source_ab` |
| Rotational Motion Sensor (AB) | `RotationalMotionSensorAB` | B, F (`:absolute`이면 F만) | `rotational_motion_sensor_ab` |
| Torque Sensor (AB) | `TorqueSensorAB` | B, F | `torque_sensor_ab` |
| Interface (AB-Rotational) | `RotationalInterfaceAB` | 아래 14번 | `rotational_interface_ab` |
| Rotational World (AB) | 절점 `ground` (새 부품 없음) | — | — |

2026-12-14 사용자 결정 ("일단 작동이 되도록하는 완성 방향")에 따라 속도 측정이 없다.

## 배경: 영역과 시작 각도 (Simscape R2026a, 검수 에이전트가 확인, `notes.md`)

- AB 절점은 각도 θ [rad], 각속도 ω [rad/s]를 가지고 dθ/dt = ω다. 흐름량은 토크 τ [N·m]다.
- AB 절점의 ω와 τ는 기존 회전 영역 (`MechanicalRotational`)의 위치량·흐름량과 같다. 그래서 망 방정식은 기존과 같고, 각도는 각도가 필요한 부품이 자체 상태로 적분한다 (기존 `RotationalSpring`, `RotationalMotionSensor`와 같은 방식). 망 수준의 절점 상태는 만들지 않는다.
- 부호: 두 포트 부품의 토크 τ는 B에서 F로 흐른다. F 절점이 τ를 받고 B 절점이 τ를 잃는다. 상대량은 θ_rel = θ_F − θ_B, ω_rel = ω_F − ω_B다. 기존 블록의 R, C와 부호가 블록마다 다르므로 아래 식을 그대로 따른다 (시제품의 대응표 참고).
- **시작 각도:** Simscape는 변수 목표 (High, Low, None)와 구조 분석으로 시작 각도를 정하고, 목표가 모자라면 규칙이 하나로 정리되지 않는다 (`notes.md` 표). Nuri는 다음 규칙을 쓴다 (2026-12-14 검수 에이전트 결정. Simscape의 우선순위 풀이는 ROADMAP 옵션 목록).
  1. 절점마다 시작 변위 s (AB는 각도 θ(0) [rad])를 정한다. `ground`는 0이다.
  2. 부품은 "변위 연결" (포트 a, 포트 b, 값 d)을 낼 수 있다: s_b − s_a = d. 아래 블록 표에 적은 부품만 낸다.
  3. 연결로 이어진 절점 묶음마다: `ground`가 있으면 `ground`에서, 없으면 묶음에서 절점 번호 (망에 처음 나온 순서)가 가장 작은 절점을 0으로 두고 너비 우선으로 퍼뜨린다. 연결이 없는 절점은 0이다.
  4. 이미 값이 있는 절점에 닿으면 |s_b − s_a − d| ≤ 1e-12 · max(1, |s_a|, |s_b|)인지 검사한다. 아니면 `ArgumentError` (부품 이름을 넣는다).
  5. 각도를 상태로 가진 부품의 시작 상태는 포트 절점의 s로 계산한다 (예: 스프링의 θ_rel(0) = s_F − s_B).
  - 이 규칙은 Simscape에서 모든 각도를 World에서 닿는 High 목표로 고정한 모델과 같은 결과를 낸다 (시험 모델 A1~A3). 블록 순서를 거꾸로 하거나 스프링·감쇠기의 B/F를 뒤집어도 Simscape 결과가 비트 단위로 같았다.
  - 확인한 Simscape 예: World–스프링 (목표 없음)–n1–관성 (B = n1, F = n2)–간격 블록 (n2 → n3, 0.3, High)–관성 (B = n3, F = n4)에서 n1 = n2 = 0, n3 = n4 = 0.3 (블록 순서를 바꿔도 같다). 위 규칙도 같다 (묶음 {n1, n2, n3, n4}에 `ground`가 없고 n1이 가장 작은 번호).
  - `ground`가 없는 묶음에서 이 규칙이 Simscape와 늘 같지는 않다. 같은 사슬에서 n3도 다른 스프링으로 World에 묶으면 Simscape는 n1 = −0.3, n3 = 0을 골랐다 (`notes.md`). 그런 모델은 Simscape 비교에 쓰지 않는다.

## 구현할 것

1. `domains.jl`에 `MechanicalRotationalAB <: Domain` (위치량 ω [rad/s], 흐름량 τ [N·m], `nominal_across` 0). 영역 타입이 다르므로 AB 포트를 기존 회전 절점에 바로 이으면 `add_component!`가 오류를 낸다 (기존 검사). 영역마다 시작 변위를 가지는지 알려 주는 함수 `has_displacement(::Type{<:Domain})` (기본 false, `MechanicalRotationalAB`는 true).
2. `component_interface.jl`에 두 함수를 더한다 (docstring에 위 규칙):
   - `initial_displacement_links(component)`: (포트 a, 포트 b, d) 튜플의 모음. 기본은 빈 튜플.
   - `initial_states(component, port_displacements)`: 포트 순서의 시작 변위 벡터를 받아 시작 상태를 반환한다. 기본은 `initial_states(component)`다. 변위가 없는 영역의 포트와 `ground`의 값은 0이다.
3. `physical_network.jl`의 `network_layout`에서 부품 순서대로 시작 상태를 모으기 전에 위 규칙으로 절점 시작 변위를 계산하고, `initial_states(component, port_displacements)`를 부른다. 변위 연결의 포트가 변위를 가지는 영역이 아니면 `ArgumentError`. 새 파일 `packages/NuriNetwork/src/initial_displacements.jl`에 계산을 둔다.
4. 새 파일 `packages/NuriNetwork/src/mechanical_rotational_ab.jl` (1~6번 부품)과 `mechanical_rotational_ab_sources_sensors.jl` (7~13번)과 `rotational_interface_ab.jl` (14번). 주 파일에 `include`와 `export`를 더한다. 공개 이름을 더하기 전에 모든 패키지의 `export`와 CLI 등록 이름을 검색해 겹치지 않음을 확인한다.
5. 부품 (매개변수 기본값은 Simscape 기본값. 모든 수는 유한해야 한다. 기호 매개변수 외의 검사 실패는 `ArgumentError`):

   | 번호 | 부품 | 식 | 상태 (시작값) | 변위 연결 |
   |---|---|---|---|---|
   | 1 | `InertiaAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=0)`, J > 0 | ω_B = ω_F, 두 포트에 걸린 토크의 합 = J dω/dt | ω (`initial_velocity_rad_s`) | (B, F, 0) |
   | 2 | `RotationalSpringAB(; stiffness_N_m_rad=10, unloaded_relative_angle_rad=0, initial_relative_angle_rad=nothing)`, k > 0 | τ = −k (θ_rel − θ_u) | θ_rel (s_F − s_B) | `initial_relative_angle_rad`가 수이면 (B, F, 그 값) |
   | 3 | `RotationalDamperAB(; damping_N_m_s_rad=0.1, initial_relative_angle_rad=nothing)`, b ≥ 0 | τ = −b ω_rel | 없음 | 2번과 같다 |
   | 4 | `RotationalInerterAB(; inertance_kg_m2=1, initial_relative_velocity_rad_s=0)`, B > 0 | τ = −B dω_rel/dt | ω_rel (`initial_relative_velocity_rad_s`) | 없음 |
   | 5 | `RotationalSpacerAB(; relative_angle_rad=0)` | ω_rel = 0 (τ는 망에서 구함) | 없음 | (B, F, `relative_angle_rad`) |
   | 6 | `InitialRelativeAngleAB(; relative_angle_rad=0)` | τ = 0 | 없음 | (B, F, `relative_angle_rad`) |
   | 7 | `TorqueActuatorAB()` | τ = S | 없음 | 없음 |
   | 8 | `ExternalTorqueSourceAB()` | 포트 R이 토크 S를 받는다 | 없음 | 없음 |
   | 9 | `AngularVelocityActuatorAB()` | ω_rel = S (τ는 망에서 구함) | 없음 | 없음 |
   | 10 | `ExternalAngularVelocitySourceAB()` | ω_R = S | 없음 | 없음 |
   | 11 | `RotationalMotionSensorAB(; reference=:difference, velocity=true, angle=true, wrap_angle=false, wrap_lower_rad=0)` | τ = 0. `:absolute`이면 포트는 F 하나이고 B는 `ground` (ω_B = 0, s_B = 0) | θ_rel (s_F − s_B) | 없음 |
   | 12 | `TorqueSensorAB()` | ω_rel = 0, 출력 τ (B에서 F로 흐르는 토크) | 없음 | (B, F, 0) |

   - 1번 관성은 기존 `Inertia`처럼 B 절점에서 관성 토크를 빼고, B와 F를 ω가 같은 강체 연결로 묶는다 (내부 미지수: 관성 토크, 연결 토크). F를 아무것에도 잇지 않은 절점에 두어도 된다 (그 절점의 토크 합은 0).
   - 11번 출력 순서: `velocity`가 true이면 ω_rel, 다음에 `angle`이 true이면 θ. θ는 `wrap_angle`이 false이면 θ_rel, true이면 mod(θ_rel − X, 2π) + X (X = `wrap_lower_rad`, 값 범위 [X, X + 2π)). 감싸기는 출력만 끊기고 사건이 없다 (Simscape도 영교차 검출이 없다). `reference` ∈ (`:difference`, `:absolute`), 아니면 `ArgumentError`. 출력이 0개여도 된다.
   - Simscape Motion Sensor의 가속도 출력 (α = dω/dt)은 범위 밖이다 (ROADMAP 옵션 목록).
   - 2번과 3번의 `initial_relative_angle_rad`는 Simscape의 "Relative angle" High 목표와 같다. 2번의 `unloaded_relative_angle_rad`는 Simscape의 "Unloaded relative angle" High 목표와 같다 (Simscape 변수는 미분이 0이므로 상수다).
6. 14번 `RotationalInterfaceAB(; angle_based_port=:B)`: `:B`이면 포트 (Bab: AB, F: 기존 회전), `:F`이면 포트 (B: 기존 회전, Fab: AB). 두 포트의 ω가 같고 토크 τ가 첫 포트에서 둘째 포트로 그대로 지난다 (내부 미지수 τ). 변위 연결 없음. 다른 값은 `ArgumentError`.
7. docstring마다 위 식, 부호 규칙 (τ는 B에서 F로, θ_rel = θ_F − θ_B), 단위, 시작 상태 규칙을 쓴다.
8. CLI (`NETWORK_COMPONENT_TYPES`, 절점 이름 목록은 위 포트 순서):

   | type | 키 → 인수 |
   |---|---|
   | `inertia_ab` | `inertia` → J, `w` → 시작 ω |
   | `rotational_spring_ab` | `stiffness`, `theta_rel_unloaded` → θ_u, `theta_rel` → 시작 상대 각 (없으면 nothing) |
   | `rotational_damper_ab` | `damping`, `theta_rel` (없으면 nothing) |
   | `rotational_inerter_ab` | `inertance`, `w_rel` |
   | `rotational_spacer_ab`, `initial_relative_angle_ab` | `theta_rel` → `relative_angle_rad` |
   | `torque_actuator_ab`, `external_torque_source_ab`, `angular_velocity_actuator_ab`, `external_angular_velocity_source_ab`, `torque_sensor_ab` | 없음 |
   | `rotational_motion_sensor_ab` | `reference` ("difference" 또는 "absolute"), `velocity_port`, `angle_port`, `wrap_angle` (참·거짓), `wrap_value` → X |
   | `rotational_interface_ab` | `angle_based_port` ("Bab" → `:B`, "Fab" → `:F`) |

   문자열 키는 기존 `HARD_STOP_MODELS`처럼 `network_case.jl`에 이름 표를 두고 `case_entry`로 바꾼다: `MOTION_SENSOR_REFERENCES = (difference=:difference, absolute=:absolute)`, `ROTATIONAL_INTERFACE_PORTS = (Bab=:B, Fab=:F)`. 모르는 문자열은 `case_entry`의 `ArgumentError`다. `velocity_port`, `angle_port`, `wrap_angle`은 기존 `model_inertia`처럼 Bool이 아니면 `ArgumentError`다. `theta_rel`이 없으면 키워드를 넘기지 않는다 (기본값 nothing).
9. 예제 `examples/system/ab_rotational.toml`: 시험 모델 A1. 블록 "u1", "u2" (`sine_wave`, 아래 입력), "net" (`physical_network`, A1의 부품을 아래 순서로). method "bdf", rtol 1e-8, atol 1e-11, t_end 5, n_steps 200.
10. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 이름 목록에 "ab_rotational"을 더한다 (056b의 "scattered_lookup_2d"와 같은 곳). 더하지 않으면 망 예제가 공유하는 난수열 순서가 바뀌어 기존 출력이 바뀐다.
11. fixture `benchmarks/ab_rotational_fixtures.jl` (모듈 `ABRotationalFixtures`): 모델 A1~A3의 시스템, CSV 읽기, 상대 오차, 한계 표. 망 출력을 CSV 열 순서로 바꾸는 함수를 둔다.
12. 벤치마크 `benchmarks/bench_ab_rotational.jl`.

## 시험 모델 (2026-12-14, `ab_rotational_models.m`, 시제품 `ab_prototype.jl`)

입력 S_k(t) = A sin(2πνt + φ) + b는 `SineWave(; amplitude=A, bias=b, frequency_Hz=ν, phase_rad=φ)`다. t_end = 5 s, 기록 시각 201개 (n_steps = 200). 절점 이름은 n1, n2, … 와 `ground`다. 부품 순서는 표의 순서다 (출력 순서가 이 순서를 따른다).

**A1** (입력 1: (0.5, 0, 0.5, 0), 입력 2: (0.2, 0.05, 0.3, 0.5)):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `RotationalSpringAB` | ground, n1 | k = 50, θ_u = 0.1, 시작 θ_rel = 0.25 |
| `InertiaAB` | n1, n2 | J = 0.2, ω(0) = 0 |
| `RotationalSpacerAB` | n2, n3 | 0.3 |
| `TorqueSensorAB` | n3, n4 | 출력 3 |
| `RotationalDamperAB` | n4, ground | b = 0.4, 시작 θ_rel = −0.55 |
| `ExternalTorqueSourceAB` | n3 | 입력 1 |
| `RotationalSpringAB` | n4, n5 | k = 20, θ_u = −0.05, 시작 θ_rel = 0.1 |
| `InertiaAB` | n5, n6 | J = 0.1, ω(0) = 1 |
| `RotationalDamperAB` | n5, ground | b = 0.3 |
| `TorqueActuatorAB` | n1, n5 | 입력 2 |
| `RotationalMotionSensorAB` (`:absolute`) | n5 | 출력 1 (ω), 2 (θ) |
| `RotationalMotionSensorAB` (`velocity=false`) | n1, n5 | 출력 4 (θ) |

CSV 열: w5, theta5, torque34, theta15. 시작 각도: n1 = n2 = 0.25, n3 = n4 = 0.55, n5 = 0.65 (감쇠기의 시작 θ_rel −0.55는 같은 값을 한 번 더 준다. 일관되므로 오류가 아니다). 시작 출력: ω5 = 1, θ5 = 0.65, 토크 −3 (= −20 × (0.65 − 0.55 + 0.05)), θ15 = 0.4.

**A2** (입력 1: (2, 0, 0.25, 0), 입력 2: (0.5, 0, 0.4, π/2)):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `AngularVelocityActuatorAB` | ground, n1 | 입력 1 |
| `RotationalDamperAB` | ground, n1 | b = 0.1, 시작 θ_rel = 0 |
| `RotationalSpringAB` | n1, n2 | k = 30, θ_u = 0 |
| `InitialRelativeAngleAB` | n1, n2 | 0.2 |
| `RotationalInerterAB` | n2, ground | B = 0.05, ω_rel(0) = 0 |
| `RotationalInterfaceAB` (`:B`) | n2, m1 | |
| `Inertia` (기존) | m1 | J = 0.1, ω(0) = 0 |
| `RotationalDamper` (기존) | m1, ground | D = 0.2 |
| `RotationalSpringAB` | n2, n3 | k = 15, θ_u = 0, 시작 θ_rel = 0.1 |
| `TorqueSensorAB` | n3, n4 | 출력 3 |
| `RotationalDamperAB` | ground, n4 | b = 0.05, 시작 θ_rel = 0.3 |
| `ExternalAngularVelocitySourceAB` | n4 | 입력 2 |
| `RotationalMotionSensorAB` | n1, n4 | 출력 1 (ω), 2 (θ) |
| `RotationalMotionSensorAB` (`:absolute`, `velocity=false`) | n2 | 출력 4 (θ) |

CSV 열: w41, theta41, torque34, theta2. 절점 n2에서 관성기와 기존 관성이 같은 ω를 저장한다 (종속 상태, 기존 기능).

**A3** (입력 1: (0.3, 0.4, 0.2, 0)):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `InertiaAB` | n1, n2 | J = 0.5, ω(0) = 3 |
| `TorqueActuatorAB` | ground, n1 | 입력 1 |
| `RotationalDamperAB` | n1, ground | b = 0.05, 시작 θ_rel = 0 |
| `RotationalMotionSensorAB` (`:absolute`, `wrap_angle=true`, X = −π) | n1 | 출력 1 (ω), 2 (감싼 θ) |

CSV 열: w1, theta1_wrapped. 감싸기 4번. 기록 시각에서 θ는 감싸기 지점과 0.0088 rad 이상 떨어져 있다.

**기준해 (`ab_rotational_reference.m`, Nuri와 Simscape와 독립):** 손으로 유도한 선형 상미분 방정식에 사인 입력을 진동자 상태로 붙인 자율 선형계를 행렬 지수 `expm`으로 기록 시각마다 정확히 푼다.

**Simscape:** 같은 모델, ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 모든 시작값을 High 목표로 고정했다. 기준해와 차이 (열마다 상대): A1 ≤ 7.9e-9, A2 ≤ 1.8e-9, A3 ≤ 1.3e-10.

## 단위 테스트 (`packages/NuriNetwork/test/ab_rotational.jl`, `runtests.jl`에 더한다)

1. 검사 오류: J ≤ 0, k ≤ 0, b < 0, B ≤ 0, 매개변수에 NaN, `reference=:relative`, `angle_based_port=:C`. AB 포트를 기존 회전 절점에 바로 이음 (예: `InertiaAB`의 B를 기존 `Inertia`가 있는 절점에). 오류가 아닌 것: 시험 모델 A1~A3.
2. 시작 변위:
   - A1의 절점 시작 각도가 위 값이고, 시작 출력이 위 값과 1e-12 안이다.
   - 묶음에 `ground`가 없는 경우: `RotationalSpringAB` (ground, n1, 시작 각 없음), `InertiaAB` (n1, n2), `RotationalSpacerAB` (n2, n3, 0.3), `InertiaAB` (n3, n4)에서 n1 = n2 = 0, n3 = n4 = 0.3 (Simscape 확인 사례). n3–n4 쪽의 절대 각도 센서 출력 θ = 0.3.
   - 모순: n1과 n2 사이에 `RotationalSpacerAB` 0.3과 0.2를 나란히 두면 `ArgumentError`. `ground`–n1에 `RotationalSpacerAB` 0.1과 `InitialRelativeAngleAB` 0.2를 나란히 두어도 `ArgumentError`.
   - 변위 연결의 포트가 변위가 없는 영역이면 `ArgumentError` (시험용 부품으로 확인한다).
3. 블록 순서: A1의 부품을 거꾸로 더한 망의 시작 출력이 원래와 1e-12 안이다 (Simscape에서 순서를 바꿔도 같음을 확인했다).
4. 기준해: A1~A3 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계.
5. Interface 방향: A2에서 Interface를 `:F` (포트 m1, n2)로 바꾼 결과가 `:B`의 결과와 상대 1e-12 안이다 (DOPRI5, BDF, NDF, rtol 1e-10). 시제품에서 강체 연결 대역 (`TorqueSensor`)의 방향을 바꾼 차이는 세 방법 모두 0이었다.
6. Motion Sensor 출력: `velocity`, `angle`의 네 조합 (참참, 참거짓, 거짓참, 거짓거짓)에서 출력 개수가 2, 1, 1, 0이다. A3 망에 `wrap_angle=false`인 절대 센서를 하나 더 두고 BDF rtol 1e-10으로 풀면, 그 θ 출력 θ_u를 mod(θ_u + π, 2π) − π로 감싼 값이 감싼 센서의 출력과 기록 시각마다 1e-12 안이다. θ_u의 마지막 값은 2π보다 크다 (감싸지 않음).
7. CLI: `examples/system/ab_rotational.toml`이 fixture A1 (BDF rtol 1e-8, atol 1e-11)과 `==`. A2, A3을 사례 글로 만들어 API와 같은 결과 (BDF rtol 1e-8, `==`). 오류: `reference = "relative"`, `angle_based_port = "C"`.

## 기존 테스트 변경

없음. 새 예제 "ab_rotational"은 예제 디렉터리를 도는 기존 테스트 세 곳에 들어간다: `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `packages/NuriNetwork/test/sparse_network.jl`의 예제 경로 비교 (회로망 블록이 있는 예제), `benchmarks/bench_system_speed.jl`의 예제 구조 (위 10번). 모두 통과해야 한다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다.

## 벤치마크 (`benchmarks/bench_ab_rotational.jl`)

줄 `AB_ROTATIONAL <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. simscape 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`. 상대 오차는 CSV 출력 열마다 max |차이| / max |기준|의 최대다 (056b와 같다).

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_ab_rotational_<모델>.csv`의 상대 차이 ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림, 1e-10보다 작으면 1e-10. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| A1 | 3e-6, 3e-8, 3e-10 | 2e-5, 6e-7, 2e-8 | 2e-5, 6e-7, 2e-8 |
| A2 | 2e-6, 2e-8, 2e-10 | 2e-5, 3e-7, 6e-9 | 1e-5, 3e-7, 6e-9 |
| A3 | 3e-6, 2e-8, 1e-10 | 6e-5, 2e-6, 3e-8 | 7e-5, 2e-6, 3e-8 |

B2 한계 (시제품 세 방법의 최댓값의 3배를 올림): A1 3e-8, A2 6e-9, A3 3e-8.

시제품 측정 (`ab_prototype.jl`, 칸마다 rtol 1e-6, 1e-8, 1e-10, 그리고 rtol 1e-10의 Simscape 차이). 시제품은 명세처럼 절점을 따로 두고 강체 연결 (관성의 B–F, 간격 블록, Interface)을 기존 `TorqueSensor`로 대신 두었다. 아무것에도 잇지 않은 F 절점 (A1의 n6, A3의 n2)도 남겼다:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| A1 | 9.4e-7, 8.5e-9, 8.3e-11; 7.9e-9 | 6.5e-6, 1.7e-7, 3.8e-9; 6.0e-9 | 6.3e-6, 1.7e-7, 3.8e-9; 6.0e-9 |
| A2 | 3.6e-7, 3.8e-9, 4.0e-11; 1.8e-9 | 3.4e-6, 7.6e-8, 1.8e-9; 5.1e-10 | 3.2e-6, 7.6e-8, 1.8e-9; 5.1e-10 |
| A3 | 9.2e-7, 4.8e-9, 3.1e-11; 1.6e-10 | 1.8e-5, 4.1e-7, 8.3e-9; 8.4e-9 | 2.2e-5, 3.7e-7, 8.4e-9; 8.5e-9 |

## 범위 밖

- Simscape 변수 목표의 우선순위 풀이 (High, Low, None)와 목표가 모자랄 때 Simscape가 고르는 시작값 (ROADMAP 옵션 목록).
- Motion Sensor의 가속도 출력 (ROADMAP 옵션 목록).
- Rotational Friction, Inertia With Friction, Rotational Hard Stop (AB) (057c), Relative Angle Actuator (AB) (057d), PB 블록 (057b), 기구 (057e).
- 값이 상수가 아닌 변위 연결. 057a의 연결은 (a, b, d)의 상수 d만 쓴다. 057d (각도 구동기: d = S(0), 입력에 따름)와 057e (Cam and Follower: x_F − x_B = L(θ_캠(0)), 다른 포트의 변위에 따름)에서 연결의 꼴을 넓힌다. 057a에서 미리 만들지 않는다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 위 단위 테스트 1~7이 통과한다.
2. B1, B2가 통과한다.
3. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 값 제외)과 기존 CLI 예제 출력이 바뀌지 않는다. 바뀐 출력은 새 줄 `AB_ROTATIONAL`과 새 예제의 구조 줄뿐이다.
4. 보고서 `docs/reports/057a-ab-rotational-core.md`.
