# 057e — Wheel and Axle (AB-PB)

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

ROADMAP의 057e는 Cam and Follower (AB-PB)와 Wheel and Axle (AB-PB)였다. 준비에서 캠에 사용자 결정이 필요한 문제 두 개를 찾았으므로 (아래 "캠을 나눈 이유") 캠은 057f로 나누고, 057e는 Wheel and Axle만 다룬다.

참고:
- `prototypes/057-ab-pb/notes.md`: 057e 절 (Simscape 실험).
- `benchmarks/matlab/wheel_axle_ab_pb_models.m` (시험 모델), `wheel_axle_ab_pb_reference.m` (독립 기준해), `simscape_wheel_axle_ab_pb.m` (Simscape 모델).

## 목표

| Simscape 블록 | Nuri 부품 | 포트 | CLI `type` |
|---|---|---|---|
| Wheel and Axle (AB-PB) | `WheelAndAxleABPB` | Br, Fr (각도 기반 회전), Rt (위치 기반 병진) | `wheel_and_axle_ab_pb` |

## 식 (Simscape R2026a 블록 소스에서 확인, Nuri 기호로 다시 씀)

- Br과 Fr은 같은 축이다: ω_Br = ω_Fr, 시작 각 차이 θ_Fr − θ_Br = 0. Br에서 Fr로 가는 토크는 망에서 구한다.
- 속도 관계: v_Rt = o R ω_Br. o = +1 (`:positive`, 기본값) 또는 −1 (`:negative`), R > 0 [m] (기본 0.05).
- 힘: Rt에서 기구로 들어가는 힘 q [N]는 Br에 토크 τ = −o R q [N·m]로 들어간다. τ ω + q v = 0 (일률 보존).
- 위치 관계와 시작 식은 없다. 기존 속도 기반 `WheelAndAxle`과 식이 같고, 두 회전 포트와 시작 각 연결만 다르다.
- CLI 키: `R` → `radius_m`, `or` → `orientation` (기존 `wheel_and_axle`과 같다).

## 시험 모델 (`wheel_axle_ab_pb_models.m`, fixture `benchmarks/wheel_axle_ab_pb_fixtures.jl`)

입력 토크 τ(t) = A sin(2πνt + φ) + b [N·m] (Simscape는 PS Sine Wave). 출력 201개 시각.

| 모델 | 구성 | 입력 (A, b, ν, φ) | t_end [s] | 출력 |
|---|---|---|---|---|
| W1 (감아올리기) | Torque Actuator (World → r1), 관성 J = 0.02 (r1), 바퀴 R = 0.05, o = +1 (Br r1, Fr r2, Rt t1), 회전 감쇠기 0.01 (r2 → World), Force Sensor (t1 → t2), 질량 m = 2 (t2), Properties g = 9.81, β = 90° (t2), 병진 감쇠기 5 (World → t2) | (0.5, 1.2, 0.5, 0) | 3 | ω1, θ1, 힘, v2 |
| W2 (음의 방향, Fr 구동) | Torque Actuator (World → r2), 관성 J = 0.005 (r2), 바퀴 R = 0.1, o = −1 (Br r1, Fr r2, Rt t1), 회전 스프링 k = 2, 시작 0.1 rad (World → r1), 질량 m = 0.5 (t1), 병진 스프링 k = 200, 무부하 0.05, 시작 0.08 m (World → t1), 병진 감쇠기 1 (World → t1) | (0.2, 0, 1.5, 0.4) | 2 | θ1, v1, x1 |

- 관성과 질량이 바퀴로 묶여 질량은 종속 상태다 (기존 처리, 비율 일정).
- 기준해: 일반 좌표 θ 하나의 선형 식 (J + m R²) θ'' = 일반화 힘을 입력 진동자 상태와 함께 행렬 지수로 푼다.
- Simscape: ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.01 s. 블록 순서를 거꾸로 해도 차이 0.
- 기준해와 Simscape의 차이 (열마다 상대): W1 4.1e-10, W2 2.1e-8.

## 단위 테스트 (`packages/NuriNetwork/test/wheel_axle_ab_pb.jl`)

1. 검사 오류: R ≤ 0, NaN, 실수가 아닌 R, 다른 방향 값.
2. 축 연결: Br의 시작 각 0.3이 Fr 쪽 스프링으로 옮겨진다. Fr에 다른 시작 각을 주면 `ArgumentError`.
3. 일률 보존: 입력과 감쇠가 없는 W2 형태 (두 방향): ½(J + m R²) ω² + ½ k_r θ² + ½ k_t (x − x_rest)²의 변화 ≤ 4e-9 상대 (측정 7.6e-10), v = o R ω와 x = x₀ + o R (θ − θ₀)가 1e-12 안 (측정 1.6e-15).
4. 기준해: 2개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
5. CLI: 예제 `examples/system/wheel_axle_ab_pb.toml` (W1)과 W2 사례 글이 API와 `==`. `R = 0`, `or = "up"`은 오류.

## 벤치마크 (`benchmarks/bench_wheel_axle_ab_pb.jl`)

줄 `WHEEL_AXLE_AB_PB <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| W1 | 1e-6, 7e-9, 5e-11 | 2e-5, 4e-7, 8e-9 | 2e-5, 4e-7, 8e-9 |
| W2 | 2e-5, 2e-7, 2e-9 | 3e-4, 5e-6, 9e-8 | 3e-4, 5e-6, 9e-8 |

B2 (rtol 1e-10, Simscape): W1 7e-9, W2 9e-8.

측정 (rtol 1e-6, 1e-8, 1e-10; Simscape):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| W1 | 2.3e-7, 1.7e-9, 1.0e-11; 4.0e-10 | 3.7e-6, 8.2e-8, 1.8e-9; 1.6e-9 | 3.4e-6, 8.1e-8, 1.8e-9; 1.7e-9 |
| W2 | 4.0e-6, 4.1e-8, 4.0e-10; 2.0e-8 | 5.2e-5, 1.1e-6, 2.1e-8; 4.5e-9 | 5.1e-5, 1.1e-6, 2.1e-8; 4.5e-9 |

## 캠을 나눈 이유 (057f, 결정 대기)

1. **Simscape 캠의 토크 부호.** 블록 식은 v_Ft − v_Bt = D(θ) ω, τ = −f D(θ)다 (D는 길이 표의 중심 차분을 smooth 보간한 값, 편심은 토크에서 소거된다). 같은 부호 규약에서 Wheel and Axle은 일률을 보존하지만 캠은 일률이 −2 f D ω다. 실험 (관성 J = 0.01, ω₀ = 10 rad/s, 종동절 스프링 k = 50): ½Jω² + ½k(x − x₀)²는 2.79 J 변하고, ½Jω² − ½k(x − x₀)²가 3.3e-9 J 안에서 일정하다. 감쇠기를 달면 관성이 빨라진다 (ω 13 → 27 rad/s). 같은 시험에서 Wheel and Axle은 ½Jω² + ½k(x − x₀)²를 1.6e-12 안에서 보존한다. Simscape를 따를지 일률 보존 부호를 쓸지는 기준 결정이다.
2. **가변 비율 종속 상태.** 관성과 종동절 질량을 캠으로 직접 묶으면 숨은 제약 v = D(θ) ω의 계수가 상태에 따라 바뀐다. Nuri는 이 경우를 "dependent states whose constraint depends on algebraic unknowns are not supported"로 거부한다 (`prototypes/057-ab-pb/cam_dependent_state_probe.jl`). 종동절을 스프링으로 띄우면 풀린다. 종속 상태 처리를 넓힐지는 범위 결정이다.
3. 캠의 시작 식 x_Ft − x_Bt = L(θ_Br(0))는 회전 절점의 시작 각에 따라 정해진다. 지금의 시작 변위 연결은 상수만 받으므로 두 번 푸는 처리가 필요하다 (구현 세부, 결정 불필요).

## 범위 밖 (ROADMAP 옵션 목록 ⑨에 이미 있음)

- 보이는 회전 포트 선택 (Br만, Fr만). Nuri에서는 쓰지 않는 포트를 빈 절점에 둔다.

## 합격 기준

1. 단위 테스트 1~5와 B1, B2가 통과한다.
2. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 제외)이 바뀌지 않는다. 바뀐 출력은 새 줄 `WHEEL_AXLE_AB_PB`와 새 예제의 구조 줄뿐이다.
