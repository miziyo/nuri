# 057d — 각도·길이 구동기 (AB/PB) 2개

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

참고:
- `prototypes/057-ab-pb/notes.md`: 057d 절 (Simscape 실험).
- `prototypes/057-ab-pb/filter_actuator_probe.jl`: 필터 상태를 가진 구동기가 관성을 직접 구동할 수 있는지 본 시험.
- `benchmarks/matlab/ab_pb_actuator_models.m` (시험 모델), `ab_pb_actuator_reference.m` (독립 기준해), `simscape_ab_pb_actuator.m` (Simscape 모델).

## 목표

| Simscape 블록 | Nuri 부품 | 포트 | CLI `type` |
|---|---|---|---|
| Relative Angle Actuator (AB) | `RelativeAngleActuatorAB` | B, F, 입력 S [rad] | `relative_angle_actuator_ab` |
| Length Actuator (PB) | `LengthActuatorPB` | B, F, 입력 S [m] | `length_actuator_pb` |

## 배경 (Simscape R2026a, 검수 에이전트가 확인)

- 두 블록의 식은 상대 변위 s_F − s_B = S 하나다. 망에 넣으려면 S의 시간 미분이 필요하다.
- Simscape는 미분을 Simulink-PS Converter에서 얻는다. 변환기의 "Filter input, derivatives calculated"를 실험으로 확인했다:
  - 1차 필터는 1/(τ s + 1)과 4.8e-12 안, 2차 필터는 1/(τ s + 1)²과 2.1e-11 안에서 같다 (계단 입력).
  - 필터는 입력의 정상 상태에서 시작한다 (y(0) = u(0), y'(0) = 0).
- Simulink 입력으로 Simscape가 풀 수 있는 구성과 없는 구성 (2차 필터, τ = 1e-3):

  | 구성 | 필요한 미분 | Simscape |
  |---|---|---|
  | 구동기 → 감쇠기 | S' | 풀림 |
  | 구동기 → 스프링 → 관성 | 없음 | 풀림 |
  | 구동기 → 관성 | S'' | 초기 조건 풀이 실패 (상수 입력, 미분 직접 입력도 실패) |
  | PS Sine Wave (Simscape 신호원) → 구동기 → 관성 | S'' (신호원이 해석 미분) | 풀림 |

## 설계

- Nuri의 입력 신호는 미분을 주지 않는다. 그래서 **구동기 안에 Simscape 변환기의 2차 필터와 같은 필터**를 둔다: τ² f'' + 2τ f' + f = S.
- 필터 출력 f와 미분 f'은 부품의 상태 두 개다. 망에는 상대 속도 제약 v_F − v_B = f'을 넣는다 (기존 속도 구동기와 같은 `evaluate_across_source!`). 상대 변위는 시작 변위 연결과 이 제약의 적분으로 f와 같게 유지된다.
- 제약이 입력이 아니라 상태로 정해지므로, 기존 종속 상태 처리로 관성 (질량)을 직접 구동할 수 있다 (Simscape보다 넓다).
- 시작: 변위 연결 (B, F, `initial_angle_rad` 또는 `initial_length_m`), 기본값 0. `nothing`이면 연결을 만들지 않는다. 필터 상태는 f(0) = 망의 시작 상대 변위, f'(0) = 0. Simscape와 같은 결과를 얻으려면 시작값을 S(0)로 준다 (Nuri는 망을 만들 때 입력값을 모른다).
- 매개변수: `filter_time_constant_s` (기본 0.001 s = Simscape 변환기 기본값, > 0, 유한).
- CLI 키: `filter_time_constant` → `filter_time_constant_s`, `theta_rel` (AB) 또는 `length` (PB) → 시작값.

## 시험 모델 (`ab_pb_actuator_models.m`, fixture `benchmarks/ab_pb_actuator_fixtures.jl`)

입력 S(t) = A sin(2πνt + φ) + b. 출력 201개 시각.

| 모델 | 영역 | 구성 | τ [s] | 입력 (A, b, ν, φ) | t_end [s] | 출력 |
|---|---|---|---|---|---|---|
| R1 | AB | Torque Sensor (World → a), 구동기 (a → n1), 스프링 k = 1 (n1 → n2), 관성 J = 0.01 (n2), 감쇠기 b = 0.02 (World → n2) | 0.01 | (0.2, 0, 1, 0) | 3 | ω2, θ2, 토크 |
| R2 | AB | 구동기 (World → n1), 감쇠기 b = 0.05 (n1 → n2), 관성 J = 0.01 (n2), 스프링 k = 0.5 (World → n2) | 0.001 | (0.1, 0.05, 2, 0.3) | 2 | ω2, θ2, θ1 |
| L1 | PB | Force Sensor (World → a), 구동기 (a → n1), 스프링 k = 100, 무부하·시작 길이 0.1 (n1 → n2), 질량 m = 0.5 (n2), 감쇠기 b = 1 (World → n2), Properties g = 9.81, β = 30° (n2) | 0.01 | (0.05, 0.2, 0.5, 0) | 3 | v2, x2, 힘 |
| L2 | PB | 구동기 (World → n1), 감쇠기 b = 2 (n1 → n2), 질량 m = 0.2 (n2), 스프링 k = 50, 무부하 0, 시작 길이 0.05 (World → n2) | 0.001 | (0.02, 0, 1.5, 0.5) | 2 | v2, x2, x1 |

- 기준해: 손으로 유도한 선형 상미분 방정식 (필터 상태, 입력 진동자 상태 포함)을 행렬 지수로 푼다.
- Simscape: 같은 블록, Simulink Sine Wave + 변환기 (2차 필터, 같은 τ), ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 블록 순서를 거꾸로 해도 차이 0.
- 기준해와 Simscape의 차이 (열마다 상대): R1 4.5e-9, R2 2.2e-9, L1 1.4e-8, L2 2.5e-9.

## 단위 테스트 (`packages/NuriNetwork/test/ab_pb_actuator.jl`)

1. 검사 오류: τ ≤ 0, τ = Inf, NaN, 실수가 아닌 시작값. `nothing`은 허용.
2. 시작 상태: 시작값 0.3이면 필터 상태 [0.3, 0]. `nothing`이면 다른 연결의 값 (스프링 0.2). 연결이 어긋나면 `ArgumentError`.
3. 관성 (질량) 직접 구동: S = 0.2 sin(2πt), τ = 0.01, DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13). 위치가 필터 해석해와 절대 1e-9 안, 속도가 1e-8 안 (측정: 위치 3.8e-11, 속도 1.9e-9 이하). PB는 Properties β = 90°의 중력이 있어도 운동이 같다.
4. 기준해: 4개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
5. CLI: 예제 `examples/system/ab_pb_actuator.toml` (R2)과 L1 사례 글이 API와 `==`. `filter_time_constant = 0`은 오류.

## 벤치마크 (`benchmarks/bench_ab_pb_actuator.jl`)

줄 `AB_PB_ACTUATOR <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| R1 | 2e-7, 9e-10, 8e-12 | 5e-5, 1e-6, 3e-8 | 5e-5, 1e-6, 3e-8 |
| R2 | 3e-8, 3e-10, 3e-12 | 8e-6, 2e-7, 5e-9 | 2e-5, 2e-7, 4e-9 |
| L1 | 1e-7, 8e-10, 9e-12 | 9e-5, 2e-6, 5e-8 | 9e-5, 2e-6, 5e-8 |
| L2 | 3e-8, 2e-10, 3e-12 | 2e-5, 3e-7, 7e-9 | 2e-5, 3e-7, 7e-9 |

B2 (rtol 1e-10, Simscape): R1 2e-8, R2 9e-9, L1 6e-8, L2 2e-8.

측정 (rtol 1e-6, 1e-8, 1e-10; Simscape):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| R1 | 2.6e-8, 2.1e-10, 1.9e-12; 4.5e-9 | 1.1e-5, 2.4e-7, 5.3e-9; 3.1e-9 | 1.1e-5, 2.4e-7, 5.3e-9; 3.1e-9 |
| R2 | 5.5e-9, 5.5e-11, 6.8e-13; 2.2e-9 | 1.8e-6, 3.1e-8, 1.1e-9; 1.9e-9 | 4.5e-6, 4.8e-8, 9.8e-10; 1.9e-9 |
| L1 | 2.4e-8, 2.0e-10, 2.1e-12; 1.4e-8 | 2.0e-5, 4.7e-7, 1.2e-8; 1.0e-8 | 2.1e-5, 4.7e-7, 1.2e-8; 1.0e-8 |
| L2 | 7.1e-9, 4.5e-11, 5.4e-13; 2.5e-9 | 3.5e-6, 5.4e-8, 1.6e-9; 2.8e-9 | 4.3e-6, 5.2e-8, 1.6e-9; 2.8e-9 |

## 범위 밖 (ROADMAP 옵션 목록)

- 미분을 입력으로 직접 받는 방식 (변환기 "Provide signals" + 미분 입력)과 1차 필터.
- Simscape의 토크 (힘), 상대 속도 시작 목표.
- 시작값을 입력 S(0)에서 자동으로 정하기 (망을 만들 때 입력값이 필요하다).

## 합격 기준

1. 단위 테스트 1~5와 B1, B2가 통과한다.
2. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 제외)이 바뀌지 않는다. 바뀐 출력은 새 줄 `AB_PB_ACTUATOR`와 새 예제의 구조 줄뿐이다.
