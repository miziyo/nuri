# 020 — 기계 직선·회전 부품

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/surveys/bundle2-mechanical-magnetic-thermal.md`, `docs/tasks/017b-electrical-network.md`(회로망 핵심, 부품 인터페이스), `docs/tasks/019-dependent-states.md`(종속 상태)를 읽는다. 참고: `benchmarks/matlab/simscape_mechanical.m`(Simscape 모델), `prototypes/020-mechanical/analytic_check.jl`(닫힌 해), `prototypes/020-mechanical/mechanical_prototype.jl`(부품 인터페이스로 짧게 만든 기계 부품과 B1 측정. 짧게 쓰려고 분야를 타입 매개변수로 두었다. 패키지는 아래 표처럼 분야마다 따로 정의한다). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~019의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation의 기계 직선(translational)·회전(rotational) 기본 부품을 회로망 부품으로 더한다: 질량·관성, 스프링, 감쇠기, 관성기(inerter), 제어 힘·속도 원천, 운동 센서, 힘·토크 센서.
2. 식과 기본값은 Simscape 소스(`.ssc`, MATLAB R2026a)와 같다. 회로망 핵심(017b)과 종속 상태 줄이기(019)를 그대로 쓴다.
3. 같은 블록, 같은 매개변수의 Simscape 모델과 닫힌 해 두 가지로 검증한다.

## 배경

### 식 (Simscape 소스 `+foundation/+mechanical`, 위치량 e, 흐름량 q)

| 분야 | 위치량 e | 흐름량 q |
|---|---|---|
| `MechanicalTranslational` | 속도 v [m/s] | 힘 f [N] |
| `MechanicalRotational` | 각속도 ω [rad/s] | 토크 τ [N·m] |

모든 분야에서 절점 "ground"가 기준(e = 0)이다. 두 단자 부품의 흐름량은 017b와 같이 + 포트(Simscape R)에서 − 포트(Simscape C)로 흐르는 값이다 (Simscape `f : R.f -> C.f`).

| 부품 (직선 / 회전) | 포트 | 상태 | 식 | Simscape 기본값 |
|---|---|---|---|---|
| `Mass` / `Inertia` | 1 (기준은 ground) | v / ω | q = m dv/dt (`f == mass*der(v)`, `v == M.v`) | m = 1 kg / J = 0.01 kg·m² |
| `TranslationalSpring` / `RotationalSpring` | R, C | 변형 x / φ | q = k x, dx/dt = e_R − e_C | k = 1000 N/m / 10 N·m/rad |
| `TranslationalDamper` / `RotationalDamper` | R, C | — | q = D (e_R − e_C) | D = 100 N·s/m / 0.001 N·m·s/rad |
| `TranslationalInerter` / `RotationalInerter` | R, C | 상대 속도 w | q = B dw/dt, w = e_R − e_C | B = 1 kg / 1 kg·m² |
| `ControlledForceSource` / `ControlledTorqueSource` | R, C, 입력 1 | — | q = −u (`f == -S`: u가 R 쪽 절점을 민다) | — |
| `ControlledVelocitySource` / `ControlledAngularVelocitySource` | R, C, 입력 1 | — | e_R − e_C = u | — |
| `TranslationalMotionSensor` / `RotationalMotionSensor` | R, C | 위치 p / 각 θ | q = 0, dp/dt = e_R − e_C, p(0) = offset. 출력 [속도, 위치] | offset = 0 |
| `ForceSensor` / `TorqueSensor` | R, C | — | e_R = e_C. 출력 [흐름량] | — |

- 질량·관성은 017b `Capacitor`의 r = 0, g = 0과 같은 식(위치량 저장형, 상태 = 위치량)이다. 스프링은 상태가 변형이라는 점만 `Inductor`와 다르다 (q = k x). 관성기는 두 포트 사이의 위치량 저장형이다. 힘 원천은 `ControlledCurrentSource`, 속도 원천은 `ControlledVoltageSource`, 운동 센서의 속도 출력은 `VoltageSensor`, 힘 센서는 `CurrentSensor`와 같은 식이다. 기존 도우미(`evaluate_across_store!` 등)를 쓴다.
- 생성자 키워드와 CLI 키 (CLI 키 → 키워드, 기본값은 위 표. 처음 값은 모두 기본 0). 원천과 힘·토크 센서는 키워드가 없다.

| 부품 | 키워드 | CLI 종류 | CLI 키 |
|---|---|---|---|
| `Mass` | `mass_kg`, `initial_velocity_m_s` | `mass` | `mass`, `v` |
| `Inertia` | `inertia_kg_m2`, `initial_velocity_rad_s` | `inertia` | `inertia`, `w` |
| `TranslationalSpring` | `stiffness_N_m`, `initial_deformation_m` | `translational_spring` | `spr_rate`, `x` |
| `RotationalSpring` | `stiffness_N_m_rad`, `initial_deformation_rad` | `rotational_spring` | `spr_rate`, `phi` |
| `TranslationalDamper` | `damping_N_s_m` | `translational_damper` | `D` |
| `RotationalDamper` | `damping_N_m_s_rad` | `rotational_damper` | `D` |
| `TranslationalInerter` | `inertance_kg`, `initial_velocity_m_s` | `translational_inerter` | `B`, `v` |
| `RotationalInerter` | `inertance_kg_m2`, `initial_velocity_rad_s` | `rotational_inerter` | `B`, `w` |
| `TranslationalMotionSensor` | `initial_position_m` | `translational_motion_sensor` | `offset` |
| `RotationalMotionSensor` | `initial_angle_rad` | `rotational_motion_sensor` | `offset` |
| `ControlledForceSource`, `ControlledTorqueSource`, `ControlledVelocitySource`, `ControlledAngularVelocitySource`, `ForceSensor`, `TorqueSensor` | 없음 | `controlled_force_source`, `controlled_torque_source`, `controlled_velocity_source`, `controlled_angular_velocity_source`, `force_sensor`, `torque_sensor` | 없음 |
- 운동 센서는 Simscape 기본 설정과 같다: 측정 기준 difference (C 포트 있음), 속도·위치 출력 켬, 가속도 출력 끔, 각 감싸기(wrap_angle) 끔.
- 검사 (`ArgumentError`): m, J, k, B > 0 (Simscape `assert`), D ≥ 0, 모든 값 유한.

### Simscape 모델과 닫힌 해 (`simscape_mechanical.m`, `analytic_check.jl`, 2026-11-27)

| 모델 | 구성 (모두 0에서 시작, 원천 값은 t = 0부터 일정) | 시간 | Simscape 대 닫힌 해 (상대) |
|---|---|---|---|
| M1 | 힘 1 N → 질량 1 kg (MSL SignConvention: v(1) = 1, x(1) = 0.5) | 1 s | 4e-13 |
| M2 | 힘 10 N → 질량 2 kg, 스프링 800 N/m (힘 센서와 직렬), 감쇠기 8 N·s/m | 1 s | 6e-9 |
| M3 | 질량 1 kg, 스프링 1e4 N/m (처음 변형 0.01 m), 감쇠기 10 N·s/m, 힘 없음 | 0.2 s | 1e-8 |
| M4 | 질량 1 kg과 3 kg이 같은 절점 (종속 상태 1개), 스프링 400 N/m, 감쇠기 4 N·s/m, 힘 2 N | 1 s | 2e-9 |
| M5 | ground − 힘 센서 − 스프링 300 N/m − 절점 n (질량 없음) − 스프링 600 N/m − 질량 1 kg, 감쇠기 2 N·s/m, 힘 1 N (종속 상태 1개) | 1 s | 5e-9 |
| M6 | 질량 1 kg, 관성기 0.5 kg (질량-ground), 스프링 100 N/m, 힘 1 N (종속 상태 1개: 질량과 관성기의 속도) | 1 s | 3e-9 |
| M7 | 속도 원천 0.5 m/s (절점 a) − (스프링 200 N/m ‖ 감쇠기 5 N·s/m) − 질량 1 kg. 힘 센서는 a와 스프링 사이 | 1 s | 2e-9 |
| R1 | 토크 0.1 N·m → 관성 0.02 kg·m², 회전 스프링 5 N·m/rad (토크 센서와 직렬), 회전 감쇠기 0.01 | 2 s | 3e-8 |
| R2 | 토크 0.05 N·m → 관성 J1 0.01, J1 − (회전 스프링 2 ‖ 감쇠기 0.005) − J2 0.03. 센서는 J2, 토크 센서는 스프링과 직렬 | 2 s | 3e-8 |
| R3 | 각속도 원천 2 rad/s (절점 a) − 회전 스프링 1 N·m/rad − 관성 0.01 kg·m². 관성-ground에 회전 관성기 0.02 kg·m²와 회전 감쇠기 0.01. 토크 센서는 a와 스프링 사이 (종속 상태 1개) | 2 s | 5e-9 |

운동 센서는 질량(관성)과 ground 사이에 있다. CSV 열: t, 속도, 위치, 센서 흐름량 (없으면 0). 기록 101개. 파일 `benchmarks/data/simscape_mechanical_<이름>.csv`.

## 구현할 것

1. `domains.jl`: `MechanicalTranslational`, `MechanicalRotational` (docstring에 위치량, 흐름량, 단위). 내보낸다.
2. 새 파일 `mechanical_translational.jl`, `mechanical_rotational.jl`, `mechanical_sources_sensors.jl`: 위 표의 부품 16개. 키워드 생성자, docstring에 식·단위·기본값.
3. CLI (`network_case.jl`): 부품 표에 위 표의 기계 부품 16개를 더한다 (종류 이름과 키는 위 표). 블록 종류 `physical_network`를 더한다 (`electrical_network`와 같은 해석기). `electrical_network`는 그대로 둔다 (같은 부품 표를 쓴다).
4. 예제 `examples/system/mass_spring_damper.toml`: 모델 M2 (상수 블록 10 → `controlled_force_source`), `physical_network`, method = "dopri5", rtol 1e-10, atol 1e-13, t_end = 1, n_steps = 100.

## 단위 테스트 (`packages/NuriNetwork/test/mechanical.jl`)

1. 부품마다 `port_domains`, 상태 수, 입력·출력 수, 처음 값.
2. 검사 오류: 질량 0, 스프링 −1, 감쇠기 −0.1, 관성기 0, 관성 NaN.
3. M1을 DOPRI5 1e-10으로: t = 1에서 v = 1, x = 0.5 (1e-9 안).
4. 분야가 다른 포트 연결 (질량 포트를 전기 저항과 같은 절점에) → 기존 분야 오류.
5. CLI 예제가 API로 만든 같은 시스템과 `==`로 같다.
6. 속도 원천이 질량을 직접 모는 경우 (입력이 만드는 종속 상태) → 019의 "driven by inputs" 오류 (시제품에서 확인했다).

## 벤치마크 (`benchmarks/bench_mechanical.jl`, 줄 `MECHANICAL <모델> <방법> rtol=<값> analytic=<상대 오차> simscape=<상대 차이>`)

| 검사 | 판정 |
|---|---|
| B1 닫힌 해 | M1~M7, R1~R3 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 속도·위치·센서 출력의 상대 오차 (기록 101개의 최대 절대 오차 / 기준 최대 크기) ≤ 아래 표 |
| B2 Simscape | rtol 1e-10의 결과와 Simscape CSV의 상대 차이 ≤ 1e-7 (Simscape 자체 오차 3e-8 이하 + 여유) |
| B3 종속 수 | M4, M5, M6, R3에서 회로망 작업 공간의 종속 수 1. 나머지 0 (시제품 측정과 같다) |

B1 한계 (`mechanical_prototype.jl` 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| M1 | 1e-12, 1e-12, 1e-12 | 3e-8, 3e-10, 3e-12 | 2e-8, 2e-10, 2e-12 |
| M2 | 3e-6, 3e-8, 3e-10 | 4e-5, 8e-7, 2e-8 | 4e-5, 8e-7, 2e-8 |
| M3 | 4e-6, 3e-8, 3e-10 | 7e-5, 2e-6, 3e-8 | 7e-5, 2e-6, 3e-8 |
| M4 | 4e-6, 4e-8, 4e-10 | 5e-5, 1e-6, 3e-8 | 6e-5, 1e-6, 3e-8 |
| M5 | 5e-6, 5e-8, 5e-10 | 7e-5, 2e-6, 3e-8 | 7e-5, 2e-6, 3e-8 |
| M6 | 4e-6, 4e-8, 4e-10 | 6e-5, 2e-6, 3e-8 | 5e-5, 2e-6, 3e-8 |
| M7 | 3e-6, 2e-8, 2e-10 | 2e-5, 5e-7, 2e-8 | 2e-5, 5e-7, 2e-8 |
| R1 | 2e-5, 2e-7, 1e-9 | 3e-4, 5e-6, 8e-8 | 3e-4, 5e-6, 9e-8 |
| R2 | 3e-5, 2e-7, 2e-9 | 2e-4, 5e-6, 1e-7 | 2e-4, 5e-6, 1e-7 |
| R3 | 5e-6, 5e-8, 5e-10 | 8e-5, 2e-6, 3e-8 | 7e-5, 2e-6, 3e-8 |

- M1의 DOPRI5는 해가 2차 다항식이라서 반올림 오차만 남는다 (측정 6.7e-16). 3배 대신 1e-12로 둔다.
- 센서 출력은 힘·토크 센서가 있는 모델(M2, M5, M7, R1, R2, R3)만 비교한다.
- 벤치마크 모델은 시제품의 `build()`와 같은 순서로 부품을 더한다 (운동 센서, 그다음 시제품 순서, 마지막에 원천). 순서가 같아야 BDF·NDF의 걸음이 측정과 같다.
- 시제품의 rtol 1e-10 결과와 Simscape의 상대 차이는 최대 3.1e-8 (R1 DOPRI5)이다. B2 한계 1e-7 안이다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~6, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외).
3. 루트 `Pkg.test()` 통과.
4. 속도: 기존 코드 경로를 바꾸지 않으므로 기존 판정은 다시 하지 않는다. 기계 모델의 Simscape 시간 비교는 다음 작업(기구·기어)과 함께 한다.

## 기존 테스트 변경

없음. 부품 표가 커지면 CLI 오류 문장의 "available:" 목록이 길어진다. 기존 테스트(`interface.jl` 73행 부근)는 부분 문자열만 확인하므로 바꾸지 않는다.

## 범위 밖

- 마찰, 멈춤 벽 (묶음 3). 기구(기어 상자, 지렛대, 바퀴-축), Driveline 기어 (다음 작업).
- 입력 미분을 주는 원천 (Simscape의 "Provide signal derivatives").
- 운동 센서의 가속도 출력, ground 기준 측정, 각 감싸기.
