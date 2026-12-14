# 057c — 각도·위치 기반 (AB/PB) 마찰과 Hard Stop 7개

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, "기능 우선", `docs/tasks/057a-ab-rotational-core.md`, `docs/tasks/057b-pb-translational-core.md` (시작 변위 규칙, 영역 매개변수 전파), `docs/reports/057b-pb-translational-core.md`, `packages/NuriNetwork/src/friction.jl`, `hard_stops.jl`, `mechanical_rotational_ab.jl`, `mechanical_translational_pb.jl`, `domain_parameters.jl`, `component_interface.jl`, `network_case.jl`, `benchmarks/friction_stop_fixtures.jl`, `benchmarks/bench_friction_stop.jl`, `benchmarks/impact_fixtures.jl`, `benchmarks/bench_impact.jl`를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/057-ab-pb/notes.md`: 057c 절 (Simscape 식 조사와 실험).
- `prototypes/057-ab-pb/friction_stop_prototype.jl`: 한쪽 정지면을 기존 Hard Stop (아래 경계 0, 위 경계 1e3)으로 흉내 낸 H1, H2, H3, I1과 측정. 마찰 모델 F1, F2는 030의 기존 블록 모델과 같은 물리라 그 측정을 쓴다. 새 부품은 만들지 않았다.
- `prototypes/057-ab-pb/stop_equilibrium_check.jl`: 단위 테스트 4의 평형 위치를 같은 흉내로 측정.
- `benchmarks/matlab/ab_pb_friction_stop_models.m` (시험 모델), `simscape_ab_pb_friction_stop.m` (Simscape 모델).
- `benchmarks/data/simscape_ab_pb_friction_stop_*.csv` (Simscape 결과). 기준해는 030과 031의 기존 파일 `friction_stop_reference_*.csv`, `impact_reference_I1.csv`를 그대로 쓴다 (새 파일 없음).

이 명세에 쓰지 않은 026~057b의 규칙은 그대로 둔다.

## 목표

Simscape Foundation의 AB/PB 마찰과 Hard Stop 블록 7개를 기본 형태로 만든다 (057 묶음의 셋째 작업).

| Simscape 블록 | Nuri 부품 | 포트 | CLI `type` |
|---|---|---|---|
| Rotational Friction (AB) | `RotationalFrictionAB` | B, F | `rotational_friction_ab` |
| Inertia With Friction (AB) | `InertiaWithFrictionAB` | B, F | `inertia_with_friction_ab` |
| Rotational Hard Stop (AB) | `RotationalHardStopAB` | B, F | `rotational_hard_stop_ab` |
| Translational Friction (PB) | `TranslationalFrictionPB` | B, F | `translational_friction_pb` |
| Mass With Friction (PB) | `MassWithFrictionPB` | R | `mass_with_friction_pb` |
| Mass With Length & Friction (PB) | `MassWithLengthFrictionPB` | B, F | `mass_with_length_friction_pb` |
| Translational Hard Stop (PB) | `TranslationalHardStopPB` | B, F | `translational_hard_stop_pb` |

기본 형태만 만든다 (2026-12-13, 2026-12-14 사용자 결정). 아래 "범위 밖"의 선택 사항은 ROADMAP 옵션 목록으로 간다.

## 배경 (Simscape R2026a, 검수 에이전트가 확인)

- **마찰 법칙:** 기존 `TranslationalFriction`, `RotationalFriction`과 같은 매끄러운 Stribeck 식이다. 상대 속도 v_rel = v_F − v_B에 대해 B에서 F로 흐르는 힘 (토크)은 f = −[c_v v_rel + s r exp(−r²) + F_C tanh(v_rel / v_C)]이다. r = v_rel / v_s, v_s = √2 v_brk, v_C = v_brk / 10, s = √(2e) (F_brk − F_C).
  - 병진 (PB): F_brk = μ_brk N, F_C = μ_C N. 회전 (AB): F_brk = r_eff μ_brk N, F_C = r_eff μ_C N (r_eff = 유효 반경 [m]).
  - 검사: N ≥ 0, r_eff > 0, μ_brk ≥ 0, 0 ≤ μ_C ≤ μ_brk, v_brk > 0, c_v ≥ 0. 기존 마찰과 달리 마찰력 0 (N = 0 또는 μ = 0)을 허용한다.
- **Inertia With Friction (AB):** Inertia (AB)에 마찰을 더한 블록이다. 마찰의 B는 World, F는 관성의 절점이다. 관성의 B와 F는 강체 연결이다 (057a `InertiaAB`와 같다).
- **Mass With Friction (PB):** Mass (PB)에 마찰을 더한 블록이다. 마찰의 B는 World, F는 질량 절점 R이다. **법선력은 N = N_ext + m g |cos β|다** (g, β는 057b의 영역 매개변수). 중력 항 m g sin β는 Mass (PB)와 같다. 검수 에이전트의 Simscape 실험 (m = 1, μ_C = 0.25, N_ext = 0, v(0) = 1, 처음 0.001 s의 감속도):

  | 실험 | Simscape dv/dt [m/s²] | 식 |
  |---|---|---|
  | Properties 없음 | −2.452500 | −μ_C × 1 × 9.81 (기본 g가 법선력에 들어간다) |
  | Properties g = 3.7, β = 0 | −0.925000 | −μ_C × 3.7 |
  | Properties g = 9.81, β = 60° | −9.721959 | −μ_C × 9.81 cos 60° − 9.81 sin 60° |

- **Mass With Length & Friction (PB):** Mass With Friction이 B에 있고 B에서 F로 길이 L의 강체 연결 (057b `MassWithLengthPB`와 같다). 질량 중심 비율은 에너지 기록에만 쓰인다.
- **Hard Stop (AB, PB):** 정지면이 **한쪽**이다. 상태는 간격 g = x_F − x_B (AB는 θ_F − θ_B)이고 dg/dt = v_rel이다. g > 0이면 힘 0, g ≤ 0이면 접촉한다. 접촉 힘 (B에서 F로)은 f = −k g − b v_rel이다 (밀어내는 힘). 모델 네 개의 법칙은 기존 `TranslationalHardStop`의 **아래쪽 경계 (경계 0)** 와 같다:
  - `:smooth`: 전이 폭 δ 안에서 3d² − 2d³ (d = −g/δ) 가중치, 밀어내는 힘만.
  - `:full_undamped`: 들어갈 때만 감쇠. `:full_damped`: 접촉 동안 감쇠.
  - `:impact` (Simscape "mode chart"): 충돌에서 v_rel⁺ = −e v_rel⁻, 들어가는 속도가 허용 속도 이하면 접촉 (v_rel = 0), 당기는 힘이 허용 힘을 넘으면 떨어진다.
  - 간격의 시작값은 Simscape의 간격 변수 High 목표 (기본값 0)다. Nuri는 변위 연결 (B, F, 시작 간격)로 만든다.
  - 양쪽 경계 ±d는 한쪽 Hard Stop 두 개와 Spacer 두 개로 만든다 (아래 시험 모델). Simscape에서 이렇게 만든 모델이 030/031의 양쪽 Hard Stop 결과와 맞았다 (아래 표).
- 기본값 (Simscape 대화 상자, 단위 확인): 마찰 N = 10 N (Mass With Friction의 N_ext = 0 N), r_eff = 0.1 m, μ_brk = 0.5, μ_C = 0.25, v_brk = 0.1 m/s (AB 0.1 rad/s), c_v = 0. Hard Stop: k = 1e6 (N/m, N·m/rad), b = 150 (N·s/m, N·m·s/rad), 전이 폭 PB 0.1 mm = 1e-4 m, AB 1e-3 rad, e = 0.7, 허용 속도 PB 1e-3 m/s, AB 0.1 rad/s, 허용 힘 1e-3 N (AB 1e-3 N·m).

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/friction_ab_pb.jl` (부품 1, 2, 4, 5, 6)과 `hard_stops_ab_pb.jl` (부품 3, 7). 주 파일에 `include`와 `export`를 더한다. 공개 이름을 더하기 전에 모든 패키지의 `export`와 CLI 등록 이름을 검색해 겹치지 않음을 확인한다.
2. 마찰 식은 기존 `friction.jl`의 식과 같은 계산 순서를 쓴다. 기존 `evaluate!`에서 식을 보조 함수로 빼내 함께 써도 된다. 이 경우 기존 결과가 비트 단위로 같아야 한다 (기존 벤치마크 출력으로 확인한다). 검사 함수는 새로 쓴다 (기존 검사는 0을 거부한다).
3. 부품 (매개변수 기본값은 Simscape 기본값. 모든 수는 유한해야 한다. 검사 실패는 `ArgumentError`):

   | 번호 | 부품 | 식 | 상태 (시작값) | 변위 연결 |
   |---|---|---|---|---|
   | 1 | `RotationalFrictionAB(; normal_force_N=10, radius_m=0.1, breakaway_coefficient=0.5, breakaway_velocity_rad_s=0.1, coulomb_coefficient=0.25, viscous_coefficient_N_m_s_rad=0)` | 위 마찰 법칙 (회전) | 없음 | 없음 |
   | 2 | `InertiaWithFrictionAB(; inertia_kg_m2=0.01, initial_velocity_rad_s=0, normal_force_N=10, radius_m=0.1, breakaway_coefficient=0.5, breakaway_velocity_rad_s=0.1, coulomb_coefficient=0.25, viscous_coefficient_N_m_s_rad=0)`, J > 0 | `InertiaAB` + 1번 마찰 (B = `ground`, F = 관성 절점 B) | ω | (B, F, 0) (`InertiaAB`와 같다) |
   | 3 | `RotationalHardStopAB(; model=:smooth, stiffness_N_m_rad=1e6, damping_N_m_s_rad=150, transition_rad=1e-3, initial_angle_rad=0, restitution=0.7, velocity_tolerance_rad_s=0.1, torque_tolerance_N_m=0.001)` | 한쪽 Hard Stop (회전) | 간격 g (s_F − s_B) | `initial_angle_rad`가 수이면 (B, F, 그 값) |
   | 4 | `TranslationalFrictionPB(; normal_force_N=10, breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1, coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0)` | 위 마찰 법칙 (병진) | 없음 | 없음 |
   | 5 | `MassWithFrictionPB(; mass_kg=1, initial_velocity_m_s=0, external_normal_force_N=0, breakaway_coefficient=0.5, breakaway_velocity_m_s=0.1, coulomb_coefficient=0.25, viscous_coefficient_N_s_m=0)`, m > 0, N_ext ≥ 0 | `MassPB` + 4번 마찰 (B = `ground`, F = R), 법선력 N_ext + m g \|cos β\| | v | 없음 |
   | 6 | `MassWithLengthFrictionPB(; mass_kg=1, length_m=0, initial_velocity_m_s=0, external_normal_force_N=0, ...)`, L ≥ 0 | 5번이 B에 있고 B–F 강체 연결 | v | (B, F, `length_m`) |
   | 7 | `TranslationalHardStopPB(; model=:smooth, stiffness_N_m=1e6, damping_N_s_m=150, transition_m=1e-4, initial_length_m=0, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001)` | 한쪽 Hard Stop (병진) | 간격 g (s_F − s_B) | `initial_length_m`가 수이면 (B, F, 그 값) |

   - 6번의 나머지 키워드는 5번과 같다.
   - **2, 5, 6번은 평평한 구조체 하나**로 만든다 (`CompositeComponent`로 만들지 않는다). 마찰 힘은 관성 (질량) 절점의 속도 v (ω)의 함수 f = −law(v)이고, 그 절점에 흐름으로 넣는다 (마찰의 B가 `ground`이므로 `ground` 쪽 흐름은 넣지 않는다). 각각 "`InertiaAB` (`MassPB`, `MassWithLengthPB`) + 1번 (4번) 마찰 부품을 따로 둔 망"과 같은 결과를 내야 한다 (단위 테스트 3).
   - **5, 6번의 영역 매개변수:** 057b `MassPB`처럼 필드에 계산 결과를 담는다. 필드는 키워드 인수 전부와 `gravity_force_N` (= m g sin β), `normal_force_N` (= N_ext + m g |cos β|)다. 공개 키워드 생성자는 기본 영역 매개변수 (g = 9.81, β = 0)로 두 값을 채운다 (`gravity_force_N = 0`, `normal_force_N = N_ext + 9.81 m`). `with_domain_parameters`는 포트 R (6번은 B)의 g, β로 두 값을 다시 계산한 새 부품을 내부 위치 인수 생성자로 만든다. 키워드와 CLI에는 두 값이 없다.
   - **3, 7번 Hard Stop:** 모드, 감시 함수, 속도 재설정은 기존 `hard_stops.jl`의 아래쪽 경계 (경계 0, 상태 = 간격 g)와 같은 규칙이다. 위쪽 경계는 없다 (위쪽 감시 함수와 모드를 두지 않는다). 기존 보조 함수 (`hard_stop_blend` 등)는 다시 써도 된다. 기존 `TranslationalHardStop`, `RotationalHardStop`의 동작과 결과는 바뀌면 안 된다.
   - 3, 7번 검사: k ≥ 0, b ≥ 0, `:smooth`이면 δ > 0, 0 ≤ e ≤ 1, 허용 속도·힘 ≥ 0, `model`은 `:smooth`, `:full_undamped`, `:full_damped`, `:impact` 가운데 하나.
   - 3, 7번 `:impact`는 시작 간격이 0보다 커야 한다 (기존 Hard Stop처럼 감시 함수가 0에서 시작하면 첫 충돌을 잡지 못한다, 문제 기록 031 1.8). 시작 간격은 시작 변위로 정해지므로 `initial_states(component, port_displacements)`에서 g(0) ≤ 0이면 `ArgumentError`. Simscape는 g(0) ≥ 0을 허용한다 (차이를 docstring에 적는다).
   - 3, 7번의 시작 간격 기본값 0은 Simscape의 High 목표 (기본값 0)와 같다. `nothing`을 주면 변위 연결을 만들지 않는다. 기본값이 `nothing`인 057a/057b 스프링, 감쇠기와 다르다 (Simscape Hard Stop의 간격 목표는 기본으로 우선순위 High, 값 0이다).
   - 그래서 `model=:impact`를 시작 간격을 주지 않고 쓰면 항상 `ArgumentError`다. 의도한 동작이다. docstring에 적는다.
4. docstring마다 위 식, 부호 규칙 (f는 B에서 F로, v_rel = v_F − v_B, 간격 g = x_F − x_B), 단위, 법선력과 영역 매개변수, 시작 상태 규칙을 쓴다.
5. CLI (`NETWORK_COMPONENT_TYPES`, 절점 이름 목록은 위 포트 순서. 문자열 키 `model`은 기존 Hard Stop의 표 `HARD_STOP_MODELS`를 함께 쓴다: "smooth", "fullundamped", "fulldamped", "modechart"):

   | type | 키 → 인수 |
   |---|---|
   | `rotational_friction_ab` | `normal_force`, `radius`, `breakaway_coefficient`, `breakaway_velocity`, `coulomb_coefficient`, `viscous_coefficient` |
   | `inertia_with_friction_ab` | `inertia`, `w` → 시작 ω, 그리고 1번의 키 |
   | `rotational_hard_stop_ab` | `model`, `stiffness`, `damping`, `transition`, `theta_rel` → 시작 간격, `restitution`, `velocity_tolerance`, `torque_tolerance` |
   | `translational_friction_pb` | `normal_force`, `breakaway_coefficient`, `breakaway_velocity`, `coulomb_coefficient`, `viscous_coefficient` |
   | `mass_with_friction_pb` | `mass`, `v`, `normal_force` → N_ext, 그리고 4번의 계수 키 |
   | `mass_with_length_friction_pb` | 위와 같고 `length` → `length_m` |
   | `translational_hard_stop_pb` | `model`, `stiffness`, `damping`, `transition`, `length` → 시작 간격, `restitution`, `velocity_tolerance`, `force_tolerance` |

   사례 글에 `theta_rel` (`length`) 키가 없으면 키워드 기본값 0을 써서 변위 연결을 만든다. CLI에서는 `nothing` (연결 없음)을 줄 수 없다 (TOML에 빈 값이 없다. 옵션 목록).

   기존 Hard Stop CLI 등록이 `model` 문자열을 기호로 바꾸는 분기의 조건을 새 두 부품까지 넓힌다. 기존 사례 키와 이름이 겹치는 곳 (`model` 등)은 전역 분기가 새 부품을 잡지 않는지 확인한다.
6. 예제 `examples/system/ab_pb_friction_stop.toml`: 시험 모델 H3 (아래). method "bdf", rtol 1e-8, atol 1e-11, t_end 4, n_steps 100.
7. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 이름 목록에 "ab_pb_friction_stop"을 더한다 (057a, 057b와 같은 곳).
8. fixture `benchmarks/ab_pb_friction_stop_fixtures.jl` (모듈 `ABPBFrictionStopFixtures`): 모델 9개의 시스템, 기준해 읽기 (기존 CSV), Simscape CSV 읽기, 상대 오차 (030과 같은 식), 한계 표.
9. 벤치마크 `benchmarks/bench_ab_pb_friction_stop.jl`.

## 시험 모델 (2026-12-14, `ab_pb_friction_stop_models.m`, 시제품 `friction_stop_prototype.jl`)

물리는 030의 F1, F2, H1, H2, H3과 031의 I1과 같다. 출력은 절대 Motion Sensor (n1)의 [v, x] (AB는 [ω, θ])다. 절점 n1의 시작 위치는 0이다. 기록 시각 101개 (n_steps = 100). 입력 S(t) = A sin(2πνt + φ)는 `SineWave(; amplitude=A, frequency_Hz=ν, phase_rad=φ)`다. 부품 순서는 표의 순서다.

**F1, F1b, F1c** (PB, t_end 4, 입력 (30, 0.5, 0)): 마찰 계수 μ_brk = 0.5, μ_C = 0.4, v_brk = 0.1, c_v = 100, 법선력 합 50 N (정지 힘 25 N, 쿨롱 힘 20 N = 030 F1).

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `TranslationalMotionSensorPB` (`:absolute`) | n1 | 출력 v, x |
| F1: `MassWithFrictionPB` | n1 | m = 1, N_ext = 50 − 9.81 (Properties가 없으므로 법선력 = N_ext + 9.81) |
| F1b: `MassPB` 다음 `TranslationalFrictionPB` | n1; ground, n1 | m = 1; N = 50 |
| F1c: `MassWithLengthFrictionPB` | n1, n2 | m = 1, L = 0.05, N_ext = 50 − 9.81 |
| `TranslationalSpringPB` | ground, n1 | k = 20, L_rest = 0, 시작 L = 0 |
| `ExternalForceSourcePB` | n1 | 입력 |

**F2, F2b** (AB, t_end 4, 입력 (0.06, 0.5, 0)): N = 1, r_eff = 0.1, μ_brk = 0.5, μ_C = 0.4, v_brk = 0.1, c_v = 0.001 (정지 토크 0.05, 쿨롱 토크 0.04 = 030 F2).

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `RotationalMotionSensorAB` (`:absolute`) | n1 | 출력 ω, θ |
| F2: `InertiaWithFrictionAB` | n1, n2 | J = 0.01, 위 마찰 |
| F2b: `InertiaAB` 다음 `RotationalFrictionAB` | n1, n2; ground, n1 | J = 0.01; 위 마찰 |
| `RotationalSpringAB` | ground, n1 | k = 0.05, 무부하 각 0, 시작 각 0 |
| `ExternalTorqueSourceAB` | n1 | 입력 |

**H1, H3, I1** (PB, 경계 ±0.1 m를 한쪽 Hard Stop 둘로):

| 부품 | 포트 | 매개변수 |
|---|---|---|
| `TranslationalMotionSensorPB` (`:absolute`) | n1 | 출력 v, x |
| `MassPB` | n1 | m = 1, H1만 v(0) = 1 |
| `TranslationalSpacerPB` | ground, w_up | 0.1 |
| `TranslationalHardStopPB` | n1, w_up | 아래, 시작 간격 0.1 (간격 = 0.1 − x) |
| `TranslationalSpacerPB` | w_lo, ground | 0.1 |
| `TranslationalHardStopPB` | w_lo, n1 | 아래, 시작 간격 0.1 (간격 = x + 0.1) |
| H3: `TranslationalDamperPB` | ground, n1 | b = 1 |
| H3, I1: `ExternalForceSourcePB` | n1 | 입력 |

- H1 (t_end 1): `:smooth`, k = 1e6, b = 150, δ = 1e-4. 입력 없음.
- H3 (t_end 4): `:full_damped`, k = 1e4, b = 50. 입력 (15, 0.5, 0).
- I1 (t_end 6): `:impact`, e = 0.7, 허용 속도 1e-3, 허용 힘 1e-3. 입력 (2, 1/16, π/2).

**H2** (AB, t_end 2, 입력 (0.02, 1, 0)): `InertiaAB` (n1, i2, J = 0.01, ω(0) = 2), 경계 ±0.1 rad를 `RotationalSpacerAB`와 `RotationalHardStopAB` (`:full_undamped`, k = 100, b = 0.01) 둘로 (H1과 같은 배치, 시작 간격 0.1), `ExternalTorqueSourceAB` (n1).

**기준해:** 030의 `friction_stop_reference_<F1|F2|H1|H2|H3>.csv`와 031의 `impact_reference_I1.csv` (128비트 BigFloat RK4, 모드 전환은 이분법). F1b, F1c는 F1의, F2b는 F2의 기준해를 쓴다. I1의 기준해는 첫 두 열 (v, x)을 쓴다.

**Simscape:** AB/PB 블록으로 만든 같은 모델, ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s, 모든 시작값 High 목표. 030/031 기준해와 차이 (열마다 상대, v와 x): F1, F1b, F1c 8.2e-11, 4.2e-10. F2 1.0e-9, 4.1e-10. F2b 1.3e-9, 6.8e-10. H1 1.5e-8, 8.6e-8. H2 3.8e-6, 1.0e-6. H3 1.2e-8, 3.1e-9. I1 4.4e-8, 3.5e-9. 기존 영역 Simscape 결과와의 차이는 2.8e-7 이하였다.

## 단위 테스트 (`packages/NuriNetwork/test/ab_pb_friction_stop.jl`, `runtests.jl`에 더한다)

1. 검사 오류: N < 0, r_eff ≤ 0, μ_C > μ_brk, μ_brk < 0, v_brk ≤ 0, c_v < 0, J ≤ 0, m ≤ 0, N_ext < 0, L < 0, k < 0, b < 0, `:smooth`의 δ ≤ 0, e > 1, `model=:spring`, NaN. 오류가 아닌 것: N = 0, μ_brk = μ_C = 0.
2. 법선력과 영역 매개변수: m = 1, μ_C = 0.25, μ_brk = 0.5, N_ext = 0, v(0) = 1인 `MassWithFrictionPB` (n1), `TranslationalDamperPB` (ground, n1, b = 0), 절대 Motion Sensor (n1). Properties 없음, (g = 3.7, β = 0), (g = 9.81, β = π/3)의 세 경우:
   - `resolve_domain_parameters`의 `normal_force_N`이 9.81, 3.7, `9.81 * abs(cos(π/3))`이고 `gravity_force_N`이 0, 0, `9.81 * sin(π/3)`이다 (절대 1e-14 안. 기대값은 이 Julia 식으로 계산한다).
   - `TranslationalDamperPB` (b = 0)는 검수 에이전트의 Simscape 실험 모델과 같은 배치를 위해 둔다 (Simscape는 홀로 있는 질량 블록을 연결되지 않은 것으로 본다). Nuri의 `TranslationalDamperPB`는 b = 0을 허용한다.
   - BDF (rtol 1e-10, atol 1e-13, t_end 1e-3, n_steps 1)의 (v(1e-3) − 1)/1e-3이 위 Simscape 표의 −2.4525, −0.925, −9.721959와 절대 1e-6 안이다 (이 구간에서 tanh(v/v_C) = 1이고 Stribeck 항이 0이므로 감속도가 일정하다).
3. 등가: 아래 쌍이 DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)에서 출력이 상대 2e-8 안이다 (030 F2의 BDF 오차가 3e-9이므로 두 결과의 차이는 6e-9까지 날 수 있다).
   - F1 = F1b = F1c (위 시험 모델).
   - F2 = F2b.
   - Properties (g = 9.81, β = π/6)가 있는 `MassWithFrictionPB` (N_ext = 2) 망과 `MassPB` + `TranslationalFrictionPB` (N = 2 + m g cos(π/6)) + 같은 Properties 망 (F1의 스프링과 입력을 그대로). 이 쌍은 새 부품이 있어야 계산할 수 있어 검수 에이전트가 미리 측정하지 못했다. 두 망은 같은 식을 풀므로 차이는 반올림 수준이어야 한다. 2e-8을 넘으면 한계를 바꾸지 말고 보고서의 "질문"에 적는다.
4. Hard Stop:
   - 시작 간격: `initial_length_m = 0.1`이면 간격 상태의 시작값이 0.1이다. `initial_length_m = nothing`이고 다른 연결도 없으면 0이다.
   - `:impact`에서 시작 간격 0 → `ArgumentError`.
   - 부호와 중력 (PB): `MassPB` (n1, m = 1), `TranslationalHardStopPB` (B = ground, F = n1, `:full_damped`, k = 1e4, b = 200, 시작 간격 0.05, 따라서 x_n1(0) = 0.05), `MechanicalTranslationalPropertiesPB` (n1, g = 9.81, β = π/2), `TranslationalMotionSensorPB(; reference=:absolute)` (n1). BDF (rtol 1e-10, atol 1e-13, t_end 5, n_steps 100)에서 끝 위치 x가 −9.81e-4 (= −m g / k)와 절대 1e-9 안이고 끝 속도가 절대 1e-9 안이다.
   - AB: `InertiaAB` (n1, n2, J = 0.01), `RotationalHardStopAB` (B = ground, F = n1, `:full_damped`, k = 100, b = 2, 시작 간격 0.05), `ExternalTorqueSourceAB` (n1)에 상수 −0.5 N·m (`Constant(-0.5)`를 망의 입력 1에 연결), `RotationalMotionSensorAB(; reference=:absolute)` (n1). 같은 설정에서 끝 각도가 −0.005 rad (= −0.5 / k)와 절대 1e-9 안이고 끝 각속도가 절대 1e-9 안이다.
   - 검수 에이전트가 기존 Hard Stop (아래 경계 0, 위 경계 1e3)으로 같은 망을 흉내 내어 측정했다: BDF, DOPRI5, NDF 모두 끝 위치 오차 7.2e-16 이하, 끝 속도 6.8e-14 이하, 사건 1개.
5. 기준해: 9개 모델 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계, 사건 수 = 아래 B3.
6. 기존 Hard Stop과 기존 마찰의 결과가 바뀌지 않는다 (기존 벤치마크 `FRICTION_STOP`, `IMPACT` 줄이 같다. 테스트로 따로 만들지 않아도 된다).
7. CLI: `examples/system/ab_pb_friction_stop.toml`이 fixture H3 (BDF rtol 1e-8, atol 1e-11)과 `==`. F1c, F2와 I1을 사례 글로 만들어 API와 같은 결과 (BDF rtol 1e-8, `==`). 오류: `model = "spring"`, `coulomb_coefficient = 0.9` (μ_brk = 0.5보다 큼).

## 기존 테스트 변경

없음. 새 예제 "ab_pb_friction_stop"은 예제 디렉터리를 도는 기존 테스트 세 곳에 들어간다 (057a, 057b와 같다). 모두 통과해야 한다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다.

## 벤치마크 (`benchmarks/bench_ab_pb_friction_stop.jl`)

줄 `AB_PB_FRICTION_STOP <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`. simscape와 events 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 9개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_ab_pb_friction_stop_<모델>.csv`의 상대 차이 ≤ 아래 표 |
| B3 사건 | rtol 1e-10의 사건 수 = F 모델 0, H1 15, H2 43, H3 21, I1 22 (030, 031과 같다. 시제품도 같았다) |

B1 한계 (칸마다 rtol 1e-6, 1e-8, 1e-10). F 모델은 030의 한계를 그대로 쓴다 (같은 물리, 같은 식). H, I 모델은 030/031의 한계와 시제품 측정의 4배 가운데 큰 값을 유효 숫자 1개로 올린 것이다:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| F1, F1b, F1c | 2e-6, 2e-8, 2e-10 | 5e-6, 4e-8, 7e-10 | 7e-6, 5e-8, 2e-9 |
| F2, F2b | 5e-6, 3e-7, 2e-9 | 2e-5, 5e-7, 9e-9 | 2e-5, 6e-7, 8e-9 |
| H1 | 1e-4, 9e-7, 2e-8 | 4e-4, 9e-6, 3e-7 | 2e-4, 8e-6, 2e-7 |
| H2 | 2e-3, 2e-5, 2e-7 | 2e-2, 4e-4, 1e-5 | 2e-2, 4e-4, 9e-6 |
| H3 | 9e-6, 3e-7, 4e-9 | 6e-5, 1e-6, 2e-8 | 5e-5, 9e-7, 3e-8 |
| I1 | 7e-7, 2e-8, 6e-10 | 5e-4, 5e-6, 6e-8 | 3e-4, 6e-6, 6e-8 |

B2 한계 (시제품 세 방법의 최댓값의 4배를 올림): F1, F1b, F1c 2e-9, F2, F2b 8e-9, H1 4e-7, H2 2e-5, H3 5e-8, I1 2e-7.

시제품 측정 (칸마다 rtol 1e-6, 1e-8, 1e-10, 그리고 rtol 1e-10의 Simscape 차이. F 모델은 030의 기존 블록 모델):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| F1 | 4.8e-7, 3.8e-9, 3.4e-11; 4.2e-10 | 1.4e-6, 1.2e-8, 2.1e-10; 3.8e-10 | 2.3e-6, 1.5e-8, 2.8e-10; 4.4e-10 |
| F2 | 9.9e-7, 8.6e-9, 6.1e-11; 1.3e-9 | 4.6e-6, 1.4e-7, 3.0e-9; 1.9e-9 | 4.1e-6, 1.8e-7, 2.6e-9; 1.6e-9 |
| H1 | 2.4e-5, 3.8e-8, 7.5e-10; 8.7e-8 | 8.3e-5, 2.2e-6, 5.2e-8; 3.4e-8 | 1.8e-5, 2.0e-6, 4.6e-8; 4.1e-8 |
| H2 | 1.9e-4, 2.7e-6, 2.5e-8; 3.7e-6 | 2.8e-3, 8.6e-5, 2.3e-6; 1.4e-6 | 3.0e-3, 8.9e-5, 2.2e-6; 1.6e-6 |
| H3 | 4.9e-7, 3.9e-8, 4.4e-10; 1.2e-8 | 4.7e-6, 9.8e-8, 1.8e-9; 9.9e-9 | 6.9e-6, 1.2e-7, 1.8e-9; 9.8e-9 |
| I1 | 4.9e-9, 1.8e-9, 1.3e-10; 4.4e-8 | 9.3e-6, 6.1e-8, 1.7e-9; 4.6e-8 | 7.8e-6, 5.1e-8, 1.4e-9; 4.6e-8 |

## 범위 밖 (ROADMAP 옵션 목록)

- 마찰 블록의 가변 법선력 입력 N (Simscape "Normal force specification = Variable").
- Hard Stop의 시작 상태 "접촉" (Simscape "Initial state = In contact").
- Inertia With Friction의 포트 선택 (Simscape "Visible ports").
- 질량 중심 비율 (에너지 기록용), 열 포트 마찰 (057 이후).
- Length Actuator, Relative Angle Actuator (057d), 기구 (057e).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 위 단위 테스트 1~7이 통과한다.
2. B1, B2, B3이 통과한다.
3. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 값 제외)과 기존 CLI 예제 출력이 바뀌지 않는다. 바뀐 출력은 새 줄 `AB_PB_FRICTION_STOP`과 새 예제의 구조 줄뿐이다. 기존 물리망의 초기 상태가 비트 단위로 같다.
4. 보고서 `docs/reports/057c-ab-pb-friction-stop.md`.
