# 057 각도·위치 기반 기계 블록 (AB/PB) 준비 메모

2026-12-14, Simscape R2026a에서 확인했다. Simscape 원문은 옮기지 않고 우리 기호로 적는다.

## 영역

- AB 절점: 각도 θ [rad], 각속도 ω [rad/s], 흐름량 토크 τ [N·m]. 모든 절점에서 dθ/dt = ω.
- PB 절점: 위치 x [m], 속도 v [m/s], 흐름량 힘 F [N]. 모든 절점에서 dx/dt = v.
  - PB 영역에는 매개변수 g (기본 9.81 m/s²)와 경사각 β (기본 0)가 있다.
    Mechanical Translational Properties (PB) 블록이 연결된 망의 g, β를 바꾼다.
  - Mass (PB)의 포트 힘: F = m·dv/dt + m·g·sin β. 기본 β = 0이면 중력 항이 0이다.
- AB–기존 회전 Interface: ω가 같고 토크가 그대로 지난다. 각도는 넘기지 않는다.
- World (AB/PB): θ = 0 (x = 0), ω = 0인 기준 절점. Nuri의 `ground`와 같다.

## 블록별 법칙 (요약)

- Inertia (AB): 포트 B와 F가 강체로 묶임 (ω_B = ω_F, θ_B = θ_F). τ = J dω/dt.
- Spring (AB): τ = −k (θ_rel − θ_u). θ_rel = θ_F − θ_B. 무부하 각 θ_u는 dθ_u/dt = 0인 변수.
- Spacer (AB): ω_rel = 0. 시작 θ_rel은 목표 값.
- Initial Relative Angle (AB): τ = 0. 시작 θ_rel은 목표 값.
- Relative Angle Actuator (AB): θ_rel = S(t). 각도에 직접 걸리는 대수 제약이다. 입력의 미분이 필요하다.
- Motion Sensor (AB): ω = ω_rel, θ = θ_rel (선택: [X, X + 2π)로 감싸기), α = dω/dt (선택).
- Friction (AB): 기존 마찰 법칙과 같은 꼴. 토크 값 대신 법선력 N, 반경 r, 계수 μ_b, μ_C를 받는다 (τ_b = r μ_b N, τ_C = r μ_C N). N은 상수 또는 입력 (음수는 0).
- Hard Stop (AB): θ_rel = 0에 한쪽 정지면. θ_rel > 0이면 τ = 0. 모델 4개 (smooth, full stiffness undamped/damped rebound, mode chart).
- Spring (PB): F = −k (L − L_rest). 기본 L_rest = 0.1 m. 절점 기본 위치가 0이면 기본 모델의 시작 힘은 100 N이다 (Simscape에서 확인).
- Mass With Length (PB): 질량 (B 쪽)과 길이 L의 간격 블록 (B→F).

## 초기화 (중요)

Simscape는 변수 목표 (High, Low, None)와 구조 분석으로 시작 각도를 정한다. 규칙이 하나로 정리되지 않았다.

| 실험 (World = 0) | 결과 |
|---|---|
| World–스프링–관성 n1–간격 블록 (0.3, High)–관성 n2 | n1 = 0, n2 = 0.3 |
| 같은 모델에서 n2도 스프링으로 World에 묶음 | n1 = −0.3, n2 = 0 (간격 블록의 B 쪽이 움직임) |
| 간격 블록 방향을 뒤집음 | 다시 B 쪽이 움직임 |
| 간격 블록 목표 꺼짐 (기본값), 값 0.3 | n1 = n2 = 0 (값을 무시) |
| World–스프링 (변형 0.1, High)–관성 | 절점이 0.1로 움직임. 무부하 각은 0 |
| World→n1 스프링 둘 (변형 0.1, 0.3, High) | 절점은 0. 두 무부하 각이 −0.1, −0.3 |
| 스프링 목표가 None이고 무부하 각 0.4 | 무부하 각 0.4 유지, 시작 토크 4 N·m |
| PB 기본값 World–스프링–질량 | x = 0, 길이 0.1 유지, 시작 힘 100 N |

결론 (조언자 검토, 2026-12-14): 정해지지 않은 경우는 풀이기의 동률 처리다. 세 번째 검은 상자를 쫓지 않는다.

- Nuri는 명시적 초기값을 쓴다. 절점 시작 각도 (위치)는 기본 0이다.
- 시작 각도 차이를 정하는 블록 (간격 블록, Initial Relative Angle/Length, 시작 θ_rel을 준 스프링)이 "각도 간선"을 만든다. `ground`는 0이다.
- 간선으로 이어진 묶음마다 `ground`에서 (없으면 번호가 가장 작은 절점을 0으로 두고) 각도를 퍼뜨린다. 고리가 모순이면 오류다.
- Simscape의 변수 우선순위 풀이는 옵션 목록에 넣는다.
- Simscape와 비교하는 시험 모델은 모든 절점 각도와 무부하 각을 World에서 닿는 High 목표로 고정한다. 블록 순서를 바꾸고 B/F 방향을 하나 뒤집어도 시작값이 같은지 확인한다.

## Nuri 구현 방향

- 새 영역 타입 두 개 (`MechanicalRotationalAB`, `MechanicalTranslationalPB`). 위치량과 흐름량은 기존 회전·병진과 같다 (ω와 τ, v와 F). 영역 타입이 달라서 Interface 없이 직접 연결하면 오류가 난다.
- 각도가 필요한 블록은 자체 상태 θ_rel을 가진다 (기존 `RotationalSpring`, `RotationalMotionSensor`와 같은 방식). 시작값은 위 절점 시작 각도에서 계산한다. 망 수준의 절점 상태는 만들지 않는다.
- 각도 구동기와 길이 구동기는 입력의 미분이 필요하다. Nuri에는 아직 입력 미분 기능이 없다. 별도 작업으로 나눈다.

## 작업 나누기 (40개)

| 작업 | 블록 | 수 |
|---|---|---|
| 057a | AB 선형 핵심: Inertia, Spring, Damper, Inerter, World, Spacer, Initial Relative Angle, Torque Actuator, External Torque Source, Angular Velocity Actuator, External Angular Velocity Source, Rotational Motion Sensor, Torque Sensor, Interface (AB-Rotational) | 14 |
| 057b | PB 선형 핵심: Mass, Mass With Length, Spring, Damper, World, Spacer, Initial Length, Force Actuator, External Force Source, Translational Velocity Actuator, External Translational Velocity Source, Translational Motion Sensor, Force Sensor, Interface (PB-Translational), Mechanical Translational Properties | 15 |
| 057c | 마찰과 정지: Rotational Friction, Inertia With Friction, Rotational Hard Stop (AB), Translational Friction, Mass With Friction, Mass With Length & Friction, Translational Hard Stop (PB) | 7 |
| 057d | 각도·길이 구동기: Relative Angle Actuator (AB), Length Actuator (PB) | 2 |
| 057e | 기구: Cam and Follower (AB-PB), Wheel and Axle (AB-PB) | 2 |

## PB 영역 매개변수 g, β의 전파 (057b 준비, 2026-12-14)

Mass (PB)의 포트 힘은 f = m dv/dt + m g sin β다. Mass With Length (PB)는 Mass (B)와 Spacer (B→F, 길이 L)를 합친 블록이고, 질량 중심 비율은 에너지 기록에만 쓰인다. PB 스프링의 기본 정지 길이는 0.1 m이고 목표가 없다 (기본 모델의 시작 힘 100 N).

| 실험 (질량 m = 2, β = 30°) | 질량의 중력 항 |
|---|---|
| Properties를 질량 절점에 | 9.81 |
| Properties를 감쇠기 너머 절점에 | 9.81 |
| Properties를 World로만 이어진 다른 가지에 | 9.81 |
| Properties 없음 | 0 |
| Properties 둘 (값이 달라도, 같아도) | 컴파일 오류: 한 절점 묶음에 전파 출처는 하나만 |
| Properties를 Interface (PB-Translational) 너머에 (m = 3) | 0 |
| World 블록 둘, 서로 이어지지 않음 | 다른 물리망 (각각 Solver Configuration 필요) |

결론: g, β는 PB 포트끼리 이어진 묶음에서 퍼진다. 같은 World 블록은 묶음을 잇는다. Interface는 퍼뜨리지 않는다. Nuri는 `ground`가 하나이므로 `ground`에 이어진 PB 묶음은 모두 하나다.

057b 시험 모델 P1~P3: 기준해와 Simscape 차이 P1 1.3e-8, P2 5.5e-9, P3 2.5e-8. 블록 순서·방향을 바꿔도 Simscape 결과 차이 0. 시제품 `pb_prototype.jl` (기존 블록, 중력은 상수 힘 입력): rtol 1e-10에서 기준해와 1.9e-8 안, Simscape와 2.5e-8 안.

## 057c 준비: AB/PB 마찰과 Hard Stop (2026-12-14)

### Simscape 식 조사 (R2026a, 우리 기호로 적음)

- 마찰 (AB, PB): 기존 속도 기반 마찰과 같은 매끄러운 Stribeck 식이다. 정지 힘과 쿨롱 힘이 계수 × 법선력 (AB는 × 유효 반경)으로 바뀐다. 계수와 법선력 0을 허용한다.
- Inertia With Friction (AB), Mass With Friction (PB): 관성 (질량)에 마찰을 더하고, 마찰의 다른 쪽은 World다.
- Mass With Friction의 법선력은 N_ext + m g |cos β|다. 057b의 g, β가 여기서 처음 법선력에 쓰인다.
- Hard Stop (AB, PB): 정지면이 한쪽이다. 간격 g = x_F − x_B ≤ 0에서 접촉하고 f = −k g − b v_rel (밀어내는 힘). 네 모델은 기존 양쪽 Hard Stop의 아래쪽 경계와 같은 법칙이다. 간격 변수의 기본 목표는 High 0이다.
- 기본값의 단위: PB 전이 폭은 0.1 mm (= 1e-4 m), AB 전이 폭 1e-3 rad, AB 허용 속도 0.1 rad/s, PB 1e-3 m/s.

### 기본 g가 법선력에 쓰이는지 (Simscape 실험)

m = 1, μ_C = 0.25, N_ext = 0, v(0) = 1인 Mass With Friction의 처음 0.001 s 감속도:

| 경우 | Simscape dv/dt | 식 |
|---|---|---|
| Properties 없음 | −2.452500 | −0.25 × 9.81 |
| g = 3.7, β = 0 | −0.925000 | −0.25 × 3.7 |
| g = 9.81, β = 60° | −9.721959 | −0.25 × 9.81 cos 60° − 9.81 sin 60° |

Properties가 없어도 기본 g = 9.81이 법선력에 들어간다.

### 시험 모델: 030, 031의 물리를 AB/PB 블록으로

- F1, F2, H1, H2, H3 (030)과 I1 (031)을 AB/PB 블록으로 다시 만들었다. 양쪽 경계 ±0.1은 한쪽 Hard Stop 둘과 Spacer 둘로 만든다.
- 그래서 기존 기준해 (BigFloat RK4)를 그대로 쓴다. 새 기준해 파일이 없다.
- Simscape AB/PB 모델과 기존 기준해의 차이 (v, x): F1 계열 8.2e-11, 4.2e-10. F2 1.0e-9, 4.1e-10. F2b 1.3e-9, 6.8e-10. H1 1.5e-8, 8.6e-8. H2 3.8e-6, 1.0e-6. H3 1.2e-8, 3.1e-9. I1 4.4e-8, 3.5e-9.
- 기존 영역 Simscape 결과와의 차이는 2.8e-7 이하였다. 블록 순서를 거꾸로 해도 차이 0이었다.

### 시제품 (`friction_stop_prototype.jl`)

- 한쪽 Hard Stop을 기존 Hard Stop (아래 경계 0, 위 경계 1e3, 상태 = 간격)으로 흉내 냈다.
- 사건 수가 030, 031과 같았다: H1 15, H2 43, H3 21, I1 22.
- 오차는 030, 031의 한계 안이다 (명세의 표).

## 057d 각도·길이 구동기 (2026-12-14)

- 블록 식은 s_F − s_B = S 하나다. 입력 미분이 필요하다.
- Simulink-PS Converter의 필터 (계단 입력 실험, τ = 0.01): 1차는 1/(τ s + 1)과 4.8e-12 안, 2차는 1/(τ s + 1)²과 2.1e-11 안. 시작은 입력의 정상 상태 (y(0) = u(0), y'(0) = 0).
- Simulink 입력 + 변환기로 Simscape가 푸는 구성: 구동기 → 감쇠기 (S' 필요), 구동기 → 스프링 → 관성. 못 푸는 구성: 구동기 → 관성 (상수 입력, 2차 필터, 미분 직접 입력 모두 "초기 조건 풀이가 수렴하지 못했습니다"). PS Sine Wave 신호원으로는 관성 직접 구동도 풀린다.
- 실험 중 한 구성 (미분 0 또는 1차 필터 + 스프링 + 관성으로 추정)에서 MATLAB 시뮬레이션이 끝나지 않아 프로세스를 사용자 허락을 받고 종료했다. 이후 실험은 `sim(..., 'TimeOut', 60)`으로 돌렸다.
- Nuri 설계: 구동기 안에 2차 필터 상태 (f, f')를 두고 상대 속도를 f'으로 묶는다. `filter_actuator_probe.jl`에서 관성 직접 구동이 DOPRI5, BDF, NDF 모두 풀렸다 (ω(1) = 0.62824, 필터 지연 θ(1) = −1.26e-3 = −2τ·2π·0.1).
- 시험 모델 R1, R2, L1, L2: 기준해 (행렬 지수)와 Simscape의 차이 열마다 1.4e-8 안. 블록 순서를 거꾸로 해도 Simscape 차이 0.

## 057e Wheel and Axle (AB-PB)와 Cam and Follower (AB-PB) (2026-12-14)

- Wheel and Axle (AB-PB): Br과 Fr은 같은 축, v_Rt = o R ω, τ = −o R q. 기존 속도 기반 Wheel and Axle과 식이 같다. 시작 식은 없다.
- 시험 모델 W1 (감아올리기, 중력), W2 (음의 방향, Fr 구동, 스프링 둘): 기준해 (행렬 지수)와 Simscape의 차이 2.1e-8 안. 블록 순서를 거꾸로 해도 차이 0.
- Cam and Follower (AB-PB) 블록 식: v_Ft − v_Bt = D(θ) ω, τ = −f (e + L tan α), tan α = (D − e)/L이라 τ = −f D. D는 길이 표의 가중 중심 차분 (양쪽에 3점 감아 붙임)을 smooth (makima) 보간한 값이고 길이 L의 보간을 미분한 값이 아니다. θ는 mod 2π로 감고 영점 교차를 두지 않는다. 시작 식은 x_Ft − x_Bt = L(θ).
- 캠 일률 실험 (관성 J = 0.01, ω₀ = 10, Bt = World, Ft에 스프링 k = 50 또는 감쇠기 b = 1): 스프링이면 ½Jω² − ½k(x − x₀)²가 3.3e-9 J 안에서 일정하고 ½Jω² + ½k(x − x₀)²는 2.79 J 변한다. 감쇠기면 관성이 13 → 27 rad/s로 빨라진다. 같은 시험에서 Wheel and Axle은 ½Jω² + ½k(x − x₀)²를 1.6e-12 안에서 보존한다. 그래서 캠의 토크 부호만 일률 보존과 반대다.
- Simscape 기록 주의: SimscapeLogLimitData 기본값은 마지막 5000점만 남긴다. 처음 실험에서 시작 시각이 0.53 s로 보였다.
- Nuri 시험 부품 (`cam_dependent_state_probe.jl`): 종동절을 스프링으로 띄우면 풀리고, 종동절 질량을 직접 달면 종속 상태 오류가 난다 (가변 비율 제약).

## 057f Cam and Follower (AB-PB) (2026-12-14)

- 사용자 결정 ("추천안대로"): 일률 보존 부호 τ = +f D, Simscape와는 축을 속도 원천으로 돌리는 구성에서만 비교, 가변 비율 종속 상태는 개선 목록.
- Simscape 시작 각: 축 각을 정하는 블록이 없으면 시작 각이 임의로 정해진다. Initial Relative Angle (AB)의 High 목표로 고정했다.
- PB 스프링 `rest_length`는 시작 목표를 가진 변수다. None이면 Simscape가 값을 바꾼다. High로 고정했다.
- 표가 θ₁ = 0.2에서 시작하면 L, D가 2π에서 끊기고 Simscape가 최소 스텝 경고를 낸다 (정확도 3e-5). C2 표를 0에서 시작하게 바꿨다.
- 시험 모델 C1, C2: 기준해 (MATLAB makima와 ode89)와 Simscape의 차이 3.2e-8 안. 블록 순서를 거꾸로 해도 차이 0.
- Nuri: 종동절 위치는 v = D ω의 적분이라 L(θ)에서 벗어난다 (기본 표, 2 s에서 2.8e-4 m). 일률은 2.2e-10 안에서 보존한다.
