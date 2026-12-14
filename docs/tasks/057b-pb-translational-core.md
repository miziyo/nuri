# 057b — 위치 기반 (PB) 병진 블록 핵심 15개

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, "기능 우선", `docs/tasks/057a-ab-rotational-core.md` (각도 기반 회전 블록, 시작 변위 규칙), `docs/reports/057a-ab-rotational-core.md`, `packages/NuriNetwork/src/domains.jl`, `component_interface.jl`, `initial_displacements.jl`, `physical_network.jl`, `network_block.jl` (`NetworkBlock(network)`), `mechanical_rotational_ab.jl`, `mechanical_rotational_ab_sources_sensors.jl`, `rotational_interface_ab.jl`, `mechanical_translational.jl`, `network_case.jl`, `benchmarks/ab_rotational_fixtures.jl`, `benchmarks/bench_ab_rotational.jl`를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/057-ab-pb/notes.md`: Simscape AB/PB 영역 조사, 초기화 실험, 작업 나누기.
- `prototypes/057-ab-pb/pb_prototype.jl`: 시험 모델 P1~P3을 기존 속도 기반 병진 블록 (`TranslationalSpring`, `Mass`, `ForceSensor` 등)으로 만들고 시작 상태와 중력 항을 손으로 넣은 시제품과 측정. PB 블록과 g, β 전파는 만들지 않았다.
- `benchmarks/matlab/pb_translational_models.m` (시험 모델), `pb_translational_reference.m` (기준해), `simscape_pb_translational.m` (Simscape 모델).
- `benchmarks/data/pb_translational_reference_P*.csv` (기준해), `simscape_pb_translational_P*.csv` (Simscape 결과).

이 명세에 쓰지 않은 026~057a의 규칙은 그대로 둔다. 특히 057a의 시작 변위 규칙 (변위 연결, `ground` 또는 가장 작은 절점에서 너비 우선, 모순 검사)을 그대로 쓴다.

## 목표

Simscape Foundation의 위치 기반 병진 (Translational, PB) 블록 가운데 선형 핵심 15개를 만든다 (2026-12-13 사용자 결정: 남은 Foundation 블록 ③ 각도·위치 기반 기계).

| Simscape 블록 | Nuri 부품 | 포트 | CLI `type` |
|---|---|---|---|
| Mass (PB) | `MassPB` | R | `mass_pb` |
| Mass With Length (PB) | `MassWithLengthPB` | B, F | `mass_with_length_pb` |
| Translational Spring (PB) | `TranslationalSpringPB` | B, F | `translational_spring_pb` |
| Translational Damper (PB) | `TranslationalDamperPB` | B, F | `translational_damper_pb` |
| Translational Spacer (PB) | `TranslationalSpacerPB` | B, F | `translational_spacer_pb` |
| Initial Length (PB) | `InitialLengthPB` | B, F | `initial_length_pb` |
| Force Actuator (PB) | `ForceActuatorPB` | B, F, 입력 S | `force_actuator_pb` |
| External Force Source (PB) | `ExternalForceSourcePB` | R, 입력 S | `external_force_source_pb` |
| Translational Velocity Actuator (PB) | `TranslationalVelocityActuatorPB` | B, F, 입력 S | `translational_velocity_actuator_pb` |
| External Translational Velocity Source (PB) | `ExternalTranslationalVelocitySourcePB` | R, 입력 S | `external_translational_velocity_source_pb` |
| Translational Motion Sensor (PB) | `TranslationalMotionSensorPB` | B, F (`:absolute`이면 F만) | `translational_motion_sensor_pb` |
| Force Sensor (PB) | `ForceSensorPB` | B, F | `force_sensor_pb` |
| Interface (PB-Translational) | `TranslationalInterfacePB` | 아래 6번 | `translational_interface_pb` |
| Mechanical Translational Properties (PB) | `MechanicalTranslationalPropertiesPB` | R | `mechanical_translational_properties_pb` |
| Translational World (PB) | 절점 `ground` (새 부품 없음) | — | — |

2026-12-14 사용자 결정 ("일단 작동이 되도록하는 완성 방향")에 따라 속도 측정이 없다.

## 배경 (Simscape R2026a, 검수 에이전트가 확인, `notes.md`)

- PB 절점은 위치 x [m], 속도 v [m/s]를 가지고 dx/dt = v다. 흐름량은 힘 F [N]이다. v와 F는 기존 병진 영역 (`MechanicalTranslational`)과 같다. 위치는 057a의 각도처럼 위치가 필요한 부품이 자체 상태로 적분한다.
- 부호: 두 포트 부품의 힘 f는 B에서 F로 흐른다. F 절점이 f를 받고 B 절점이 f를 잃는다. 상대량은 L = x_F − x_B (길이), v_rel = v_F − v_B다.
- 시작 위치는 057a의 시작 변위 규칙을 그대로 쓴다 (PB는 s = x(0) [m]).
- **질량의 중력 항:** Mass (PB)의 포트 힘은 f = m dv/dt + m g sin β다 (f는 절점에서 질량으로 흐른다). 기본 g = 9.81 m/s², β = 0이므로 기본 모델에서는 중력 항이 0이다.
- **g와 β의 전파 (영역 매개변수):** Mechanical Translational Properties (PB) 블록이 자기가 이어진 절점 묶음의 g, β를 정한다. 검수 에이전트의 Simscape 실험 (2026-12-14):

  | 실험 | 결과 |
  |---|---|
  | Properties를 질량 절점에 | 질량의 중력 항 m g sin β |
  | Properties를 감쇠기 너머 절점에 | 같은 값 (PB 두 포트 부품을 지나 퍼진다) |
  | Properties를 World로만 이어진 다른 가지에 | 같은 값 (World를 지나 퍼진다) |
  | Properties 없음 | 0 |
  | 한 묶음에 Properties 둘 (값이 같아도) | 컴파일 오류 ("각 노드에는 최대 1개의 전파 소스") |
  | Properties를 Interface (PB-Translational) 너머에 | 0 (Interface는 퍼뜨리지 않는다) |

## 구현할 것

1. `domains.jl`에 `MechanicalTranslationalPB <: Domain` (위치량 v [m/s], 흐름량 F [N], `nominal_across` 0). `has_displacement(::Type{MechanicalTranslationalPB}) = true` (s = x(0) [m]).
2. **영역 매개변수 전파.** 새 파일 `packages/NuriNetwork/src/domain_parameters.jl`. `component_interface.jl`에 함수를 더한다 (docstring에 아래 규칙):
   - `has_domain_parameters(::Type{<:Domain})`: 기본 false, `MechanicalTranslationalPB`는 true.
   - `default_domain_parameters(::Type{MechanicalTranslationalPB})`: `(gravity_m_s2=9.81, incline_rad=0.0)`.
   - `domain_parameter_source(component)`: 기본 `nothing`. `MechanicalTranslationalPropertiesPB`는 포트 1에 줄 값 `(gravity_m_s2=g, incline_rad=β)`를 반환한다.
   - `with_domain_parameters(component, port_parameters)`: 포트 순서의 영역 매개변수 (매개변수가 없는 영역의 포트는 `nothing`)를 받아 부품을 반환한다. 기본은 부품 그대로다. `MassPB`, `MassWithLengthPB`는 중력 항을 담은 새 부품을 반환한다.
   - 전파 규칙: 영역 매개변수를 가지는 영역의 포트만 본다. 한 부품의 그런 포트들은 같은 묶음이다 (예: PB 스프링의 B와 F). 같은 절점은 같은 묶음이다. `ground` (절점 0)도 PB 포트가 이어지면 하나의 절점으로 묶음에 들어간다. 다른 영역 포트 (예: Interface의 기존 병진 포트)는 묶지 않는다. 출처 (`domain_parameter_source`가 `nothing`이 아닌 부품)가 한 묶음에 둘 이상이면 `ArgumentError` (두 부품 이름을 넣는다). 출처가 없는 묶음은 기본값이다.
   - 새 함수 `resolve_domain_parameters(network::PhysicalNetwork)`: 위 규칙으로 포트의 영역 매개변수를 정하고, 부품마다 `with_domain_parameters`를 부른 새 부품 목록 (`Vector{Component}`, 부품 순서)을 반환한다. 망을 바꾸지 않는다. 공개하지 않는다 (테스트는 `NuriNetwork.resolve_domain_parameters`로 부른다). docstring은 쓴다.
   - `NetworkBlock(network)`에서 `deepcopy` 뒤, `network_layout` 앞에 복사본의 부품을 `resolve_domain_parameters`의 결과로 바꾼다. 원래 `PhysicalNetwork`는 바꾸지 않는다. 영역 매개변수를 가지는 포트가 없는 망은 부품이 그대로이므로 기존 망의 결과가 비트 단위로 같아야 한다.
   - 참고: Simscape에서 World 블록이 서로 이어지지 않으면 다른 물리망이다. Nuri의 `ground`는 하나이므로 `ground`에 이어진 PB 묶음은 모두 하나가 된다. 시험 모델은 이 차이가 드러나지 않는다.
3. 새 파일 `packages/NuriNetwork/src/mechanical_translational_pb.jl` (부품 1~6), `mechanical_translational_pb_sources_sensors.jl` (7~12), `translational_interface_pb.jl` (13, 14). 주 파일에 `include`와 `export`를 더한다. 공개 이름을 더하기 전에 모든 패키지의 `export`와 CLI 등록 이름을 검색해 겹치지 않음을 확인한다. 057a의 AB 부품과 같은 꼴의 보조 함수는 다시 써도 된다.
4. 부품 (매개변수 기본값은 Simscape 기본값. 모든 수는 유한해야 한다. 기호 매개변수 외의 검사 실패는 `ArgumentError`):

   | 번호 | 부품 | 식 | 상태 (시작값) | 변위 연결 |
   |---|---|---|---|---|
   | 1 | `MassPB(; mass_kg=1, initial_velocity_m_s=0)`, m > 0 | m dv/dt = (절점이 질량에 주는 힘) − m g sin β | v (`initial_velocity_m_s`) | 없음 |
   | 2 | `MassWithLengthPB(; mass_kg=1, length_m=0, initial_velocity_m_s=0)`, m > 0, L ≥ 0 | 1번 질량이 B에 있고, B와 F는 v가 같은 강체 연결 (힘은 망에서 구함) | v | (B, F, `length_m`) |
   | 3 | `TranslationalSpringPB(; stiffness_N_m=1000, rest_length_m=0.1, initial_length_m=nothing)`, k > 0 | f = −k (L − L_rest) | L (s_F − s_B) | `initial_length_m`가 수이면 (B, F, 그 값) |
   | 4 | `TranslationalDamperPB(; damping_N_s_m=10, initial_length_m=nothing)`, b ≥ 0 | f = −b v_rel | 없음 | 3번과 같다 |
   | 5 | `TranslationalSpacerPB(; length_m=0)` | v_rel = 0 (f는 망에서 구함) | 없음 | (B, F, `length_m`) |
   | 6 | `InitialLengthPB(; length_m=0)` | f = 0 | 없음 | (B, F, `length_m`) |
   | 7 | `ForceActuatorPB()` | f = S | 없음 | 없음 |
   | 8 | `ExternalForceSourcePB()` | 포트 R이 힘 S를 받는다 | 없음 | 없음 |
   | 9 | `TranslationalVelocityActuatorPB()` | v_rel = S (f는 망에서 구함) | 없음 | 없음 |
   | 10 | `ExternalTranslationalVelocitySourcePB()` | v_R = S | 없음 | 없음 |
   | 11 | `TranslationalMotionSensorPB(; reference=:difference, velocity=true, position=true)` | f = 0. `:absolute`이면 포트는 F 하나이고 B는 `ground` (v_B = 0, s_B = 0) | 위치 x_rel = x_F − x_B (s_F − s_B) | 없음 |
   | 12 | `ForceSensorPB()` | v_rel = 0, 출력 f (B에서 F로 흐르는 힘) | 없음 | (B, F, 0) |

   - **1번 중력 항:** m g sin β는 절점 힘 보존식에 상수 흐름으로 넣는다 (상태 미분 식에 넣지 않는다). 절점에서 질량으로 흐르는 힘은 f = f_acc + m g sin β이고 (f_acc = 관성 힘, 내부 미지수), 상태 미분은 dv/dt = f_acc / m이다. Simscape 식과 같다. 이렇게 해야 질량 둘이 강체로 묶인 경우 (종속 상태 축소, 기존 기능)도 맞다 (아래 단위 테스트 3).
   - 1번의 필드는 `mass_kg`, `initial_velocity_m_s`, `gravity_force_N` (= m g sin β [N])다. 공개 키워드 생성자 `MassPB(; mass_kg=1, initial_velocity_m_s=0)`는 `gravity_force_N = 0` (기본 β = 0)으로 만든다. `with_domain_parameters`는 내부 위치 인수 생성자 `MassPB(mass_kg, initial_velocity_m_s, gravity_force_N)`로 포트 R의 g, β를 넣은 새 부품을 만든다. 키워드와 CLI에는 `gravity_force_N`이 없다.
   - 2번은 Simscape에서 Mass와 Spacer를 합친 블록이다. Nuri에서는 `InertiaAB`처럼 평평한 구조체 하나로 만든다 (`CompositeComponent`로 만들지 않는다). 필드는 `mass_kg`, `length_m`, `initial_velocity_m_s`, `gravity_force_N`이고, 생성자 규칙은 1번과 같다 (내부 위치 인수 생성자는 네 필드 순서). 내부 미지수는 관성 힘과 연결 힘이다. 중력 항은 B 포트의 g, β로 정하고 B 절점에 넣는다. 질량 중심 비율 (`fractional_length`)은 에너지 기록에만 쓰이므로 범위 밖이다.
   - 11번 출력 순서: `velocity`가 true이면 v_rel, 다음에 `position`이 true이면 x_rel. 출력이 0개여도 된다. Simscape의 가속도 출력은 범위 밖이다 (ROADMAP 옵션 목록 ⑧).
   - 3번과 4번의 `initial_length_m`는 Simscape의 "Length" High 목표와 같다. 3번의 `rest_length_m`는 Simscape의 "Rest length" (미분이 0인 변수)를 High 목표로 둔 것과 같다. Simscape 기본 모델 (목표 없음)은 절점 위치 0에서 시작하므로 기본 스프링의 시작 힘이 −1000 × (0 − 0.1) = 100 N이다. Nuri 기본값도 같다 (L(0) = 0).
   - 057a의 AB 부품처럼 구동기 (7, 9번)와 센서의 길이 목표는 연결을 만들지 않는다 (12번의 (B, F, 0)은 Simscape 힘 센서의 시작 식 L = 0이다).
5. 13번 `TranslationalInterfacePB(; position_based_port=:B)`: `:B`이면 포트 (Bpb: PB, F: 기존 병진), `:F`이면 포트 (B: 기존 병진, Fpb: PB). 두 포트의 v가 같고 힘 f가 첫 포트에서 둘째 포트로 그대로 지난다 (내부 미지수 f). 변위 연결과 영역 매개변수 전파 없음. 다른 값은 `ArgumentError`.
6. 14번 `MechanicalTranslationalPropertiesPB(; gravity_m_s2=9.81, incline_rad=0)`: 포트 R (PB) 하나. 방정식이 없다 (흐름 0). g ≥ 0, 아니면 `ArgumentError`. 영역 매개변수 출처다.
7. docstring마다 위 식, 부호 규칙 (f는 B에서 F로, L = x_F − x_B), 단위, 시작 상태 규칙, 중력 항과 전파 규칙을 쓴다.
8. CLI (`NETWORK_COMPONENT_TYPES`, 절점 이름 목록은 위 포트 순서):

   | type | 키 → 인수 |
   |---|---|
   | `mass_pb` | `mass` → m, `v` → 시작 v |
   | `mass_with_length_pb` | `mass`, `length` → `length_m`, `v` |
   | `translational_spring_pb` | `stiffness`, `rest_length`, `length` → 시작 길이 (없으면 nothing) |
   | `translational_damper_pb` | `damping`, `length` (없으면 nothing) |
   | `translational_spacer_pb`, `initial_length_pb` | `length` → `length_m` |
   | `force_actuator_pb`, `external_force_source_pb`, `translational_velocity_actuator_pb`, `external_translational_velocity_source_pb`, `force_sensor_pb` | 없음 |
   | `translational_motion_sensor_pb` | `reference` ("difference" 또는 "absolute"), `velocity_port`, `position_port` (참·거짓) |
   | `translational_interface_pb` | `position_based_port` ("Bpb" → `:B`, "Fpb" → `:F`) |
   | `mechanical_translational_properties_pb` | `gravity` → g [m/s²], `beta` → β [rad] (Simscape 대화 상자는 deg다. Nuri CLI는 SI로 rad를 쓴다) |

   문자열 키는 057a처럼 이름 표와 `case_entry`를 쓴다: `reference`는 057a의 `MOTION_SENSOR_REFERENCES`를 함께 쓴다 (기존 분기 `constructor === RotationalMotionSensorAB && key === :reference`의 조건을 `constructor in (RotationalMotionSensorAB, TranslationalMotionSensorPB)`로 넓힌다). 새 표 `TRANSLATIONAL_INTERFACE_PORTS = (Bpb=:B, Fpb=:F)`. `position_port`는 기존 Bool 키 목록에 더한다. `length`가 없으면 키워드를 넘기지 않는다 (기본값 nothing 또는 Simscape 기본값).
9. 예제 `examples/system/pb_translational.toml`: 시험 모델 P1. 블록 "u1", "u2" (`sine_wave`, 아래 입력), "net" (`physical_network`, P1의 부품을 아래 순서로). method "bdf", rtol 1e-8, atol 1e-11, t_end 5, n_steps 200.
10. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 이름 목록에 "pb_translational"을 더한다 (057a의 "ab_rotational"과 같은 곳).
11. fixture `benchmarks/pb_translational_fixtures.jl` (모듈 `PBTranslationalFixtures`): 모델 P1~P3의 시스템, CSV 읽기, 상대 오차, 한계 표, 망 출력을 CSV 열 순서로 바꾸는 함수.
12. 벤치마크 `benchmarks/bench_pb_translational.jl`.

## 시험 모델 (2026-12-14, `pb_translational_models.m`, 시제품 `pb_prototype.jl`)

입력 S_k(t) = A sin(2πνt + φ) + b는 `SineWave(; amplitude=A, bias=b, frequency_Hz=ν, phase_rad=φ)`다. t_end = 5 s, 기록 시각 201개 (n_steps = 200). 절점 이름은 n1, n2, …, m1, m2 (기존 병진 영역)와 `ground`다. 부품 순서는 표의 순서다 (출력 순서가 이 순서를 따른다).

**P1** (입력 1: (2, 0, 0.5, 0), 입력 2: (1, 0.5, 0.3, 0.5)):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `TranslationalSpringPB` | ground, n1 | k = 200, L_rest = 0.05, 시작 L = 0.12 |
| `MassWithLengthPB` | n1, n2 | m = 0.5, L = 0.2, v(0) = 0 |
| `ForceSensorPB` | n2, n3 | 출력 3 |
| `TranslationalDamperPB` | n3, ground | b = 2, 시작 L = −0.32 |
| `ExternalForceSourcePB` | n2 | 입력 1 |
| `TranslationalSpringPB` | n3, n4 | k = 100, L_rest = 0.1, 시작 L = 0.08 |
| `MassPB` | n4 | m = 0.3, v(0) = 0.5 |
| `TranslationalDamperPB` | n4, ground | b = 1.5 |
| `ForceActuatorPB` | n1, n4 | 입력 2 |
| `MechanicalTranslationalPropertiesPB` | n4 | g = 9.81, β = 30° (`incline_rad = 0.5235987755982988`) |
| `TranslationalMotionSensorPB` (`:absolute`) | n4 | 출력 1 (v), 2 (x) |
| `TranslationalMotionSensorPB` (`velocity=false`) | n1, n4 | 출력 4 (x) |

CSV 열: v4, x4, force23, x14. 시작 위치: n1 = 0.12, n2 = n3 = 0.32, n4 = 0.40. 두 질량 모두 중력 항을 가진다 (Properties가 n4에 있고 스프링과 감쇠기로 퍼진다). 시작 출력: v4 = 0.5, x4 = 0.40, 힘 2 (= 2 × 0 − 100 × (0.40 − 0.32 − 0.1)), x14 = 0.28.

**P2** (입력 1: (0.4, 0, 0.25, 0), 입력 2: (0.1, 0, 0.4, π/2)):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `TranslationalVelocityActuatorPB` | ground, n1 | 입력 1 |
| `TranslationalDamperPB` | ground, n1 | b = 0.1, 시작 L = 0 |
| `TranslationalSpringPB` | n1, n2 | k = 300, L_rest = 0 |
| `InitialLengthPB` | n1, n2 | 0.15 |
| `MassPB` | n2 | m = 0.2, v(0) = 0 |
| `TranslationalInterfacePB` (`:B`) | n2, m1 | |
| `Mass` (기존) | m1 | m = 0.1, v(0) = 0 |
| `TranslationalDamper` (기존) | m1, ground | D = 2 |
| `TranslationalSpringPB` | n2, n3 | k = 150, L_rest = 0.05, 시작 L = 0.1 |
| `ForceSensorPB` | n3, n4 | 출력 3 |
| `TranslationalDamperPB` | ground, n4 | b = 0.5, 시작 L = 0.25 |
| `ExternalTranslationalVelocitySourcePB` | n4 | 입력 2 |
| `TranslationalMotionSensorPB` | n1, n4 | 출력 1 (v), 2 (x) |
| `TranslationalMotionSensorPB` (`:absolute`, `velocity=false`) | n2 | 출력 4 (x) |

CSV 열: v41, x41, force34, x2. Properties가 없으므로 중력 항은 0이다. 절점 n2에서 PB 질량과 기존 질량이 같은 v를 저장한다 (종속 상태, 기존 기능).

**P3** (입력 1: (0.5, 0, 0.5, 0)):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `TranslationalSpringPB` | ground, n1 | k = 100, L_rest = 0, 시작 L = 0.1 |
| `MassPB` | n1 | m = 1, v(0) = 0 |
| `MechanicalTranslationalPropertiesPB` | n1 | g = 3.7, β = 20° (`incline_rad = 0.3490658503988659`) |
| `TranslationalSpringPB` | ground, n3 | k = 50, L_rest = 0, 시작 L = 0.2 |
| `MassPB` | n3 | m = 0.5, v(0) = 0 |
| `MassPB` | n2 | m = 0.4, v(0) = 0 |
| `TranslationalInterfacePB` (`:B`) | n1, m1 | |
| `TranslationalSpring` (기존) | m1, m2 | k = 80, 시작 변형 0 |
| `TranslationalDamper` (기존) | m1, m2 | D = 0.5 |
| `TranslationalInterfacePB` (`:B`) | n2, m2 | |
| `ExternalForceSourcePB` | n2 | 입력 1 |
| `TranslationalMotionSensorPB` (`:absolute`, `velocity=false`) | n1 | 출력 1 (x) |
| `TranslationalMotionSensorPB` (`:absolute`, `velocity=false`) | n3 | 출력 2 (x) |
| `TranslationalMotionSensorPB` (`:absolute`, `position=false`) | n2 | 출력 3 (v) |

CSV 열: x1, x3, v2. 전파 시험: n1의 질량은 Properties의 g, β를 받는다. n3의 질량은 `ground`를 지나 같은 값을 받는다. n2의 질량은 Interface 너머라 중력 항이 0이다 (n2 묶음은 출처가 없어 기본 β = 0).

**기준해 (`pb_translational_reference.m`, Nuri와 Simscape와 독립):** 손으로 유도한 선형 상미분 방정식에 사인 입력을 진동자 상태로 붙인 자율 선형계를 행렬 지수 `expm`으로 기록 시각마다 정확히 푼다. 중력 항은 상수 상태로 들어간다.

**Simscape:** 같은 모델, ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 모든 시작값을 High 목표로 고정했다. 블록 순서를 거꾸로 하거나 PB 스프링·감쇠기의 B/F를 뒤집어도 결과 차이가 0이었다. 기준해와 차이 (열마다 상대): P1 ≤ 1.3e-8, P2 ≤ 5.5e-9, P3 ≤ 2.5e-8.

## 단위 테스트 (`packages/NuriNetwork/test/pb_translational.jl`, `runtests.jl`에 더한다)

1. 검사 오류: m ≤ 0, k ≤ 0, b < 0, `MassWithLengthPB`의 L < 0, g < 0, 매개변수에 NaN, `reference=:relative`, `position_based_port=:C`. PB 포트를 기존 병진 절점에 바로 이음. 오류가 아닌 것: 시험 모델 P1~P3.
2. 시작 변위: P1의 절점 시작 위치가 위 값이고, 시작 출력이 위 값과 1e-12 안이다. 블록을 거꾸로 더한 P1의 시작 출력도 1e-12 안이다.
3. 영역 매개변수:
   - P3 망에서 `NuriNetwork.resolve_domain_parameters`가 반환한 세 `MassPB`의 `gravity_force_N`이 1 × 3.7 × sin(π/9), 0.5 × 3.7 × sin(π/9), 0이다 (1e-15 안). P1의 두 질량은 0.5 × 9.81 × 0.5, 0.3 × 9.81 × 0.5다.
   - 한 묶음에 Properties 둘 (값이 같아도) → `ArgumentError` (예: P1에 n1의 Properties를 하나 더). Interface로 나뉜 두 묶음에 하나씩 두면 오류가 아니다.
   - 강체로 묶인 질량의 자유 낙하: `MassPB` (n1, m = 0.3), `TranslationalSpacerPB` (n1, n2, 0.1), `MassWithLengthPB` (n2, n3, m = 0.2, L = 0.05), Properties (n3, g = 9.81, β = 0.4 rad), 절대 Motion Sensor (n1). 다른 힘이 없으므로 x1(t) = −½ g sin β t², v1(t) = −g sin β t (n1이 묶음의 가장 작은 절점이라 x1(0) = 0). DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13, t_end 2, n_steps 20)의 출력 v1, x1이 기록 시각마다 절대 1e-10 안이다. 이 망에는 `ground`로 가는 흐름 경로가 없다 (P1~P3에는 모두 있다). 시제품 (기존 `Mass` 둘을 `ForceSensor`로 묶고 상수 힘 입력)의 측정: 세 방법 모두 3.8e-13 이하.
   - `PhysicalNetwork` 원본의 부품은 `NetworkBlock`을 만든 뒤에도 바뀌지 않는다 (P1의 `MassPB`의 `gravity_force_N`이 0).
4. 기준해: P1~P3 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계.
5. Interface 방향: P2에서 Interface를 `:F` (포트 m1, n2)로 바꾼 결과가 `:B`의 결과와 상대 1e-12 안이다 (DOPRI5, BDF, NDF, rtol 1e-10). 시제품에서 강체 연결 대역 (`ForceSensor`)의 방향을 바꾼 차이는 세 방법 모두 0이었다.
6. Motion Sensor 출력: `velocity`, `position`의 네 조합에서 출력 개수가 2, 1, 1, 0이다.
7. CLI: `examples/system/pb_translational.toml`이 fixture P1 (BDF rtol 1e-8, atol 1e-11)과 `==`. P2, P3을 사례 글로 만들어 API와 같은 결과 (BDF rtol 1e-8, `==`). 오류: `reference = "relative"`, `position_based_port = "C"`, `gravity = -1`.

## 기존 테스트 변경

없음. 새 예제 "pb_translational"은 예제 디렉터리를 도는 기존 테스트 세 곳에 들어간다 (057a와 같다). 모두 통과해야 한다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다.

## 벤치마크 (`benchmarks/bench_pb_translational.jl`)

줄 `PB_TRANSLATIONAL <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. simscape 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`. 상대 오차는 CSV 출력 열마다 max |차이| / max |기준|의 최대다 (057a와 같다).

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_pb_translational_<모델>.csv`의 상대 차이 ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림, 1e-10보다 작으면 1e-10. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P1 | 2e-6, 2e-8, 2e-10 | 2e-5, 4e-7, 9e-9 | 2e-5, 4e-7, 9e-9 |
| P2 | 2e-6, 2e-8, 2e-10 | 2e-5, 3e-7, 6e-9 | 2e-5, 3e-7, 6e-9 |
| P3 | 2e-5, 1e-7, 1e-9 | 2e-4, 3e-6, 6e-8 | 2e-4, 3e-6, 6e-8 |

B2 한계 (시제품 세 방법의 최댓값의 3배를 올림): P1 4e-8, P2 2e-8, P3 8e-8.

시제품 측정 (`pb_prototype.jl`, 칸마다 rtol 1e-6, 1e-8, 1e-10, 그리고 rtol 1e-10의 Simscape 차이). 시제품은 절점을 따로 두고 강체 연결 (Mass With Length의 B–F, 힘 센서, Interface)을 기존 `ForceSensor`로, 중력 항을 상수 입력 `ControlledForceSource`로 대신 두었다:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P1 | 5.7e-7, 5.1e-9, 5.1e-11; 1.3e-8 | 5.4e-6, 1.2e-7, 2.7e-9; 1.1e-8 | 5.5e-6, 1.2e-7, 2.7e-9; 1.1e-8 |
| P2 | 3.5e-7, 3.5e-9, 3.5e-11; 5.5e-9 | 3.8e-6, 8.6e-8, 1.9e-9; 4.2e-9 | 3.8e-6, 8.6e-8, 1.9e-9; 4.2e-9 |
| P3 | 3.6e-6, 3.1e-8, 3.0e-10; 2.5e-8 | 3.6e-5, 7.8e-7, 1.9e-8; 7.7e-9 | 3.6e-5, 7.8e-7, 1.9e-8; 7.6e-9 |

## 범위 밖

- Simscape 변수 목표의 우선순위 풀이 (ROADMAP 옵션 ⑦)와 Motion Sensor의 가속도 출력 (옵션 ⑧).
- Mass With Length의 질량 중심 비율 (에너지 기록용).
- 서로 이어지지 않은 World 블록을 다른 물리망으로 나누는 것 (Nuri `ground`는 하나).
- 마찰·정지 블록 (057c), Length Actuator (057d), 기구 (057e).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 위 단위 테스트 1~7이 통과한다.
2. B1, B2가 통과한다.
3. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 값 제외)과 기존 CLI 예제 출력이 바뀌지 않는다. 바뀐 출력은 새 줄 `PB_TRANSLATIONAL`과 새 예제의 구조 줄뿐이다. 기존 물리망 (057a의 AB 망 포함)의 초기 상태가 비트 단위로 같다.
4. 보고서 `docs/reports/057b-pb-translational-core.md`.
