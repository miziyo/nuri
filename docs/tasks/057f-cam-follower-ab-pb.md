# 057f — Cam and Follower (AB-PB)

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

057e 준비에서 캠을 나눴다 (`docs/tasks/057e-wheel-axle-ab-pb.md`의 "캠을 나눈 이유"). 사용자 결정 (2026-12-14, "추천안대로"):
1. 토크 부호는 일률을 보존하는 τ = +f D(θ)를 쓴다. Simscape R2026a 블록은 τ = −f D(θ)다.
2. Simscape와는 캠 축 회전을 속도 원천으로 정하는 구성에서만 비교한다. 그러면 Simscape 토크 부호가 비교하는 운동과 힘에 영향을 주지 않는다. 일률 보존은 Nuri 단독 테스트로 확인한다.
3. 관성과 종동절 질량을 캠으로 직접 묶는 가변 비율 종속 상태는 개선 목록으로 미룬다. 이번에는 종동절을 스프링으로 띄운 기본 형태만 다룬다.

참고:
- `prototypes/057-ab-pb/notes.md`: 057e, 057f 절 (Simscape 실험).
- `benchmarks/matlab/cam_follower_ab_pb_models.m` (시험 모델), `cam_follower_ab_pb_reference.m` (독립 기준해), `simscape_cam_follower_ab_pb.m` (Simscape 모델).

## 목표

| Simscape 블록 | Nuri 부품 | 포트 | CLI `type` |
|---|---|---|---|
| Cam and Follower (AB-PB) | `CamAndFollowerABPB` | Br, Fr (각도 기반 회전, 캠 축), Bt, Ft (위치 기반 병진, 축과 접촉점) | `cam_and_follower_ab_pb` |

CLI 키: `theta_TLU` → `angles_rad`, `length_TLU` → `lengths_m`, `eccentricity` → `eccentricity_m`. 기본 표는 θᵢ = 0..0.98·2π의 50점, Lᵢ = 0.25 + 0.1 sin θᵢ, 편심 0이다.

## 식 (Simscape R2026a 블록 소스에서 확인, Nuri 기호로 다시 씀)

- Br과 Fr은 같은 축이다: ω_Br = ω_Fr, 시작 각 차이 0. 부품 상태는 축 각 θ = θ_Br 하나다 (dθ/dt = ω_Br).
- 감은 각 θ_w = θ mod 2π.
- 길이 L(θ_w): 표 양쪽에 2점씩 감아 붙인 표 (θ − 2π, θ + 2π)의 makima 보간.
- 속도 비 D(θ_w) [m/rad]: 표 양쪽에 3점씩 감아 붙인 표의 가중 중심 차분 Dᵢ = h₁/(h₁ + h₂) · ΔL₂/h₂ + h₂/(h₁ + h₂) · ΔL₁/h₁를 같은 각에서 makima로 보간한다. D는 L 보간의 미분이 아니다.
- 속도: v_Ft − v_Bt = D(θ_w) ω_Br. 위치 식은 없다. 그래서 종동절 위치는 L(θ)에서 조금씩 벗어난다 (기본 표, ω 7~10 rad/s, 2 s에서 2.8e-4 m). Simscape도 같다.
- 힘: f [N]는 Bt에서 들어가 Ft로 나간다. Br로 들어가는 토크는 τ = +f D(θ_w)다. τ ω + f v_Bt − f v_Ft = 0.
- 시작: x_Ft − x_Bt = L(θ_w(0)). θ(0)은 Br의 시작 각이다.
- 편심 e는 압력각에만 쓰인다. 토크 식 −f (e + L tan(atan((D − e)/L)))에서 e가 소거되므로 운동에 영향이 없다.
- 검사 (Simscape 단정과 같음): 표 점 3개 이상, 같은 길이, 0 ≤ θᵢ < 2π, 순증가, Lᵢ > 0, √(Lᵢ² − e²) > |e|.

## 시작 변위의 두 번 풀기

`initial_displacement_links`는 상수 차이만 받는다. 캠의 시작 길이는 축 시작 각에 따라 정해지므로 새 인터페이스 `derived_displacement_links(component, port_displacements)`를 둔다.
1. 모든 상수 연결을 푼다.
2. 그 결과의 포트 변위로 파생 연결을 계산한다.
3. 파생 연결이 있으면 상수 연결과 함께 다시 푼다. 어긋나면 기존과 같은 `ArgumentError`다.

기본값은 빈 튜플이다. 파생 연결이 없는 망은 결과가 바뀌지 않는다.

## 시험 모델 (`cam_follower_ab_pb_models.m`, fixture `benchmarks/cam_follower_ab_pb_fixtures.jl`)

축 각속도 ω(t) = A sin(2πνt + φ) + b [rad/s] (Angular Velocity Actuator (AB), Simscape는 PS Sine Wave). 시작 각은 Initial Relative Angle (AB)로 정한다. 출력 201개 시각.

| 모델 | 구성 | 입력 (A, b, ν, φ), θ0 | t_end [s] | 출력 |
|---|---|---|---|---|
| C1 (기본 표) | 캠 기본 표 (Br r1, Fr r9, Bt World, Ft t1), 스프링 k = 200, 무부하 0.05, 시작 0.05 (t1 → t2), 질량 0.2 (t2), 복귀 스프링 k = 100, 무부하 0.2 (World → t2), 감쇠기 0.5 (World → t2) | (2, 3, 0.5, 0), 0 | 4 | x1, v2, x2 |
| C2 (고르지 않은 표, 음의 회전) | 표 θ = [0 0.9 1.5 2.4 3.0 3.9 4.6 5.2 5.9], L = 0.1 + 0.03 cos θ + 0.01 sin 2θ, e = 0.01 (Br r9, Fr r1, Bt World, Ft t1), Force Sensor (t1 → t2), 스프링 k = 50, 무부하 0.08 (World → t2), 감쇠기 2 (World → t2) | (1.5, −2, 0.8, 0.3), 0.4 | 3 | x1, 힘, v1, θ1 |

- C2는 Fr을 구동하고, 음의 회전으로 2π 감기를 지난다.
- 기준해: θ(t)는 입력의 적분으로 정확히 구하고, 종동절 식을 MATLAB makima 표와 ode89 (RelTol 1e-13, AbsTol 1e-15)로 푼다.
- Simscape: ode15s, RelTol 1e-10, AbsTol 1e-13. 블록 순서를 거꾸로 해도 차이 0. 스프링 무부하 길이와 시작 각은 High 목표로 고정한다 (아래 "Simscape 모델의 함정").
- 기준해와 Simscape의 차이 (열마다 상대): C1 1.5e-11, 3.2e-8, 3.2e-9. C2 7.0e-10, 1.7e-9, 2.5e-9, 3.1e-10.

## Simscape 모델의 함정

1. 축 각을 정하는 블록이 없으면 Simscape가 시작 각을 임의로 고른다. Initial Relative Angle (AB)의 High 목표로 고정한다.
2. PB 스프링의 무부하 길이는 매개변수가 아니라 시작 목표를 가진 변수다. 목표가 None이면 Simscape가 값을 바꾼다. High로 둔다.
3. 표가 θ₁ > 0에서 시작하면 L과 D가 감은 각 2π에서 끊긴다. Simscape 풀이기는 최소 스텝 경고를 내고 정확도가 3e-5로 떨어진다. 그래서 C2 표는 0에서 시작하고, θ₁ > 0인 표는 단위 테스트에서 MATLAB makima 값과 직접 비교한다.

## 단위 테스트 (`packages/NuriNetwork/test/cam_follower_ab_pb.jl`)

1. 검사 오류: 점 2개, 길이 다름, 각 < 0, 각 ≥ 2π, 같은 각, 감소, L ≤ 0, NaN, 벡터가 아닌 표, 피치 반지름. 기본 `derived_displacement_links`는 빈 튜플.
2. 표 보간: θ₁ = 0.2 표의 L, D를 12개 각 (0, 1e-9, 2π − 1e-9, 음수, 2π 초과 포함)에서 MATLAB 값과 1e-15 안.
3. 시작 길이: 시작 각 0.4에서 종동절 스프링의 시작 길이가 L(0.4). 다른 시작 길이를 주면 `ArgumentError`.
4. 일률 보존: 입력 없는 관성 J = 0.01 (ω₀ = 10)과 스프링 종동절 k = 50: ½Jω² + ½k(x − x_rest)²의 변화 ≤ 9e-10 상대 (측정 2.2e-10). ω가 0.1 rad/s 넘게 바뀐다.
5. 관성과 종동절 질량의 직접 연결은 `simulate`에서 `ArgumentError`.
6. 기준해: 2개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
7. CLI: 예제 `examples/system/cam_follower_ab_pb.toml` (C2)과 C1 사례 글이 API와 `==`. 감소하는 표와 큰 편심은 오류.

## 벤치마크 (`benchmarks/bench_cam_follower_ab_pb.jl`)

줄 `CAM_FOLLOWER_AB_PB <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 2e-5, 2e-7, 5e-9 | 2e-4, 2e-6, 5e-8 | 2e-4, 2e-6, 5e-8 |
| C2 | 1e-4, 2e-6, 6e-8 | 8e-5, 2e-6, 5e-8 | 7e-5, 2e-6, 5e-8 |

B2 (rtol 1e-10, Simscape): C1 2e-7, C2 6e-8.

측정 (rtol 1e-6, 1e-8, 1e-10; Simscape):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 3.4e-6, 3.5e-8, 1.1e-9; 3.1e-8 | 2.7e-5, 4.6e-7, 1.0e-8; 2.3e-8 | 2.6e-5, 4.8e-7, 1.1e-8; 2.2e-8 |
| C2 | 2.3e-5, 4.8e-7, 1.4e-8; 1.3e-8 | 1.8e-5, 4.6e-7, 1.0e-8; 1.0e-8 | 1.7e-5, 3.2e-7, 1.1e-8; 1.0e-8 |

C2 DOPRI5의 rtol 1e-10 값 (1.4e-8)은 rtol 1e-11 값 (3.6e-10)보다 40배 크다. rtol 1e-12, 1e-13에서는 7.5e-11, 5.9e-12로 기준해에 수렴한다. 표 매듭 (보간의 2계 미분 불연속)을 지나는 스텝 때문으로 본다. 개선 단계에서 매듭을 칸 모드로 다룰 수 있다 (ROADMAP 개선 목록 ⑧).

## 범위 밖

- 관성과 종동절 질량을 캠으로 직접 묶는 가변 비율 종속 상태 (ROADMAP 개선 목록 ⑦).
- ROADMAP 옵션 목록 ⑪: 접촉력 f < 0의 경고 (`force_check`).
- Wheel and Axle (AB-PB)와 캠의 보이는 포트 선택. Nuri에서는 쓰지 않는 포트를 빈 절점에 둔다.

## 합격 기준

1. 단위 테스트 1~7과 B1, B2가 통과한다.
2. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 제외)이 바뀌지 않는다. 바뀐 출력은 새 줄 `CAM_FOLLOWER_AB_PB`와 새 예제의 구조 줄뿐이다.
