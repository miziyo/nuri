# 041 준비 메모 — Dog Clutch "Friction clutch approximation" (Simscape 이름 `clutch`)

출처: Simscape R2026a 검은 상자 시험 `fc_probe1.m` (F1~F10), `fc_probe2.m` (G1~G8), 매개변수 목록 `fc_params.m` (2026-12-03).
문서 (`sdl/ref/dogclutch.html`, R2026b)에는 이 모델의 식이 없다. "Fundamental Friction Clutch의 합성"이라고만 쓴다.
Simscape 오류 메시지의 내부 변수 이름: `D.friction_clutch.fundamental_clutch.clutch.t`, `D.friction_clutch.fundamental_clutch.torque`.

## 보이는 매개변수

- 공통: radius 50 mm, max_torque 1000 N·m, tooth_height 10 mm, ring_hub_gap 3 mm, direction positive, engagement_overlap 3 mm,
  initial_state_engaged false, thermal_port omit (model이면 온도 표의 max_torque와 열 질량).
- conserving만: back_stop true, transl_stiffness 1e6 N/m, transl_damping 1e3 N·s/m, visc_fric_transl 100 N·s/m,
  engagement_velocity inf rad/s, init_pos 0.
- 포트: PS도 LConn 2, RConn 2 (S 입력, H / X 출력, R).

## 법칙 (PS, 지금까지)

1. 미끄러짐 토크 (H → R 전달, 센서 값): T = sign(Δω) λ T_max, λ = clamp((z − gap − ov) / (h − ov), 0, 1).
   - F1 (ω 1): 6 mm에서 0, 13 mm에서 1000, 사이는 직선 (7 mm). F8 (h 20 mm): 6 → 23 mm (17 mm). F9 (ov 1 mm): 4 → 13 mm (9 mm).
   - F6 (max_torque 500): 절반. F7 (radius 100 mm): 같음 (PS에서 radius는 쓰이지 않는다).
   - 속도에 기대지 않는다: ω 0.001, 0.01, 1, 10 (F10, F3, F1, F4)이 모두 같다. 매끄럽게 한 부호 함수가 아니다.
   - X = z (자르지 않음, 0.015, 0.025).
2. 잠김: Δω가 0을 지나면 잠긴다 (G1 t = 10/1500, G4 느린 접근에서 Δω = 7e-5 다음 기록이 0. 속도 허용치로 일찍 잠기지 않는다).
3. 정지 마찰 한계 = 1.1 × 미끄러짐 토크 (G3 풀린 뒤 Δω 궤적으로 풀림 시각을 맞추면 비 1.0999999995, 기록 정밀도 안에서 1.1) (G3: τ_H 램프, 잠긴 토크 235.67 → 214.29로 풀림. G6: λ가 줄어 z 6.4240~6.4245 mm에서 풀림, 66.67 / (λ 1000) = 1.1006). 풀린 뒤 운동 토크는 λ T_max.
4. 시작: 두 속도가 같고 토크가 한계 안이면 처음부터 잠김 (G6, initial_state_engaged false여도).
   - initial_state_engaged true이고 속도 차가 있으면 두 속도의 평균 (G7: 10, 0 → 5. 040과 같은 초기화 결과, 운동량 보존 아님).
   - initial_state_engaged true여도 λ = 0이면 토크 0 (G8).
5. Nuri 구조: `FrictionClutch` (032)의 감싸개로 맞는다. tK = λ T_max, tP = 1.1 λ T_max, tM = −tP. λ가 0에서 커지는 순간은 035 문턱 감시 함수 (네 번째)와 같다.

## conserving (시험 `fc_probe3.m` H1~H9: 관성 JH 1 (ω_H0), JR 2, 링 질량 0.5 kg, 힘 F)

6. 토크 법칙은 PS와 같고 z 대신 u = dir X (H1, H3, H6: 미끄러짐 중 |T − sign(Δω) λ(u) 1000| ≤ 5.8e-11).
7. 링 축 힘은 039 BacklashDogClutch{:conserving}의 멈춤·점성과 같고 이빨 마찰은 없다:
   - 점성 b = visc_fric_transl (H1: 6 mm 전 v = 0.5 (1 − e^(−200 t)), 3.5e-11). 시작 속도 0 (충돌 멈춤 아님, 떠남 속도 되맞춤 없음).
   - 뒤 멈춤 스프링 (H2: X = −50/1e6), 앞 멈춤 u > gap + h (H1: 13.05 mm, H9: k_t 1e4, F 100 → 23 mm). 잠긴 채 앞 멈춤에 닿는다.
   - engagement_velocity: |Δω| > ω_e이면 gap에서 막힘 (H5: ω_e 1, Δω 10 → X 3.05 mm, T 0). H8 (Δω 0.5 < 1)은 결합.
   - radius는 쓰이지 않는다 (H4 = H1).
   - 방향 negative는 거울 (H7).

## 시험 `fc_probe4.m` (B1~B5, conserving)

- B1: gap에서 막힌 링이 Δω < ω_e가 되면 결합한다 (τ_H −50, 0.18 s 뒤 결합, 잠김).
- B2: 반쯤 (5 mm, λ = 0)에서 Δω가 ω_e를 넘으면 링이 밀려나 gap 아래 2.33 mm까지 간다 (039처럼 막힘 멈춤 힘 k_t (u − gap) + c_t u′가 켜진다고 본다. 시제품으로 확인할 것).
- B3 = B4: 속도가 같으면 initial_state_engaged는 차이가 없다. B5: 속도 차로 시작하면 미끄러진 뒤 잠김.

## 다음 시험

- conserving: 링 축 힘 (멈춤 k_t, c_t, 점성 b, back_stop), engagement_velocity (결합 속도 조건?), radius의 쓰임 (축 힘 = μ T / R?).
- 정지 마찰 비 1.1을 더 정밀하게 (느린 램프), 음의 방향, initial_state_engaged 효과 (속도 같을 때 차이?).

## 시제품 PS (`fc_prototype.jl`, 2026-12-03)

- `DogFrictionP <: FrictionClutch`: tK = λ T_max, tP = 1.1 tK, tM = −tP, 문턱 감시 (네 번째) 여유 z − gap − ov, 출력 X = z. 포트 H = B (1), R = F (2).
- 시험 G1~G6, G8 (DOPRI5와 BDF rtol 1e-10): T 5.0e-11 (Simscape 기록 정밀도), X 1.7e-18, ω 1e-8 이하 (G3, G6는 풀림 시각: Simscape 비 1.0999999995).
- λ의 꺾임 (z = gap + h에서 1로 포화)은 입력만의 꺾임이라 지금은 감시하지 않는다. conserving에서는 X가 상태라 모드 경계로 둘지 정할 것.

## 시제품 conserving (`fc_conserving.jl`, 2026-12-03)

- `DogFrictionC <: FrictionClutch`: ConeClutch{:conserving}처럼 클러치 모드 c와 연결 모드 l (zone + 5 (speed − 1))을 묶는다 (mode = 10 l + c + 1). 감시 함수 7개 (zone 경계 2, 속도 띠 2, 클러치 3).
- 시험 H1~H9 (H4 빼고), B1~B5 (DOPRI5와 BDF rtol 1e-10): X 8.9e-12, ω 1.0e-9, T 4e-7 이하 (T = λ(X) 1000이라 X 차이 1e-12가 1.4e-7이 된다).

## 기존 결함 발견: 문턱 감시 함수의 모드 정리 무한 반복 (035, 2026-12-03)

- FC1 처음 판 (PS를 일반 `FrictionClutch` 감싸개로, 네 번째 문턱 감시 함수): 1.5 s 토크 계단에서 "network modes did not settle".
- 원인: 잠긴 클러치가 입력 사건 (계단)에서 정지 한계를 넘어 미끄럼 −1로 간다. 그 순간 미끄럼 S = 0이고 문턱 여유 m > 0이라
  모드 정리가 감시 4 (양수)로 `next_mode`를 불러 다시 잠근다 (035 규칙: |S| ≈ 0이면 잠김). 잠김에서 감시 2로 다시 −1. 끝없이 되풀이.
- 기존 `DiscFrictionClutch`도 같다 (/tmp/discloop.jl: 압력 2e5 상수, 0.5 s 토크 계단 1e5 → 같은 오류). Loaded-Contact 둘, ConeClutch{:ps}도 같은 구조다.
- 시제품은 PS도 zone을 모드에 넣어 (`DogFrictionC(; ps=true)`) 피한다: 잠그는 규칙은 zone 3 → 4 전환 한 번에만 쓴다.
- 041 명세에서 일반 고침을 정할 것 (기존 결과 문자까지 같음이 조건).

## 시험 모델 FC1~FC3 (`fc_models.jl`, `benchmarks/matlab/simscape_friction_dog_clutch.m`, 2026-12-03)

- FC1 PS (z 램프 셋, τ_H 계단 1.505/1.805 s), FC2 conserving (ω_e 5, dr 0.3, τ_H 2.5 s +3, F 계단 셋), FC3 conserving (negative, X0 −8 mm, 처음 잠김, τ_H 8 sin 4πt).
- 처음 판의 FC2는 두 관성의 감쇠/관성 비가 같아 (0.05/0.05 = 0.1/0.1) 잠긴 동안 T = 0이라 토크 시험이 비었다 → dr 0.3과 구동 토크. FC1 계단이 기록 시각 (1.5 s)에 있어 T가 기록 한 점에서 달랐다 (사건 앞·뒤 값) → 1.505 s.
- Simscape 차이 (rtol 1e-10, DOPRI5/BDF, 출력별 상대): FC1 ω 3.5e-10, T 8.8e-12; FC2 ω 5.7e-9, T 5.7e-9, X 5.6e-8; FC3 ω 4.9e-9, T 1.6e-11. 사건 수 FC1 12, FC2 15, FC3 7 (두 방법 같음).
- PS도 zone 모드 판 (`DogFrictionC(; ps=true)`)으로 G1~G6, G8을 다시 돌림: 결과가 같다 (T 5.0e-11, ω 1e-8 이하).
- BigFloat 기준해 `reference.jl` (시제품 코드와 따로): 거친 간격 (기록당 40걸음)에서 사건 FC1 8, FC2 12, FC3 7개가 Nuri의 회로망 사건과 같은 시각.

## 측정과 고친 결함 (`measure.jl`, 2026-12-03)

기준해 `reference.jl` (기록당 FC1 1000, FC2 4000, FC3 1000걸음, 두 단계 외삽 차이 X 2.3e-18, ω 8e-21). Simscape 대 기준해: FC1 1.6e-10, FC2 2.7e-8, FC3 1.2e-9.
처음 측정에서 두 경우가 틀렸다 (FC1 BDF rtol 1e-8: 1.50, NDF rtol 1e-6: 2.0):
1. NDF: 1.505 s 토크 계단에서 잠김 → 미끄럼 −1로 간 뒤, 잠김 동안 쌓인 Δω −7e-15 때문에 모드 정리가 감시 5 (+S)로 방향을 +1로 뒤집었다 (거꾸로 미끄러져 에너지가 생김).
   고침: 미끄럼 모드의 감시 5는 |S| ≤ 1e-12 max(|ω|, 1)이면 모드를 바꾸지 않는다 (사건에서는 velocity_reset이 먼저 받는다). 기존 `FrictionClutch` (032)의 3인자 `next_mode`에도 같은 약점이 있다 (확인할 것).
2. BDF: 2.4 s에 λ → 0 (u → gap + ov)에서 잠김 토크 반올림 1e-13이 정지 한계를 넘어 감시 5 사건. u는 경계보다 6e-17 위라 zone 4에 남았고,
   사건 뒤 재시작의 왼쪽 감시 값은 t + δ에서 읽어 이미 양수라 zone 교차가 사건이 되지 않았다 (NuriODE `set_event_left!`). zone 4에 남아 λ < 0.
   고침: 사건 뒤 `fc_sync_zone`이 u로 zone을 맞춘다 (경계에서 1e-12 (gap + h) 안이면 움직이는 쪽으로). λ는 [0, 1]로 자른다 (PS는 입력 기울기를 모른다).
   일반 결함 (재시작 δ 안의 교차를 잃음)은 입력 감시 함수 결함 (032 1.6, 040 0.8)과 함께 다른 작업.
고친 뒤 (rtol 1e-6, 1e-8, 1e-10; atol 1e-3 rtol):

| 모델 | DOPRI5 | BDF | NDF | 사건 (1e-10) |
|---|---|---|---|---|
| FC1 | 3.34e-8, 1.09e-9, 1.27e-11 | 2.10e-6, 2.73e-8, 3.03e-10 | 3.40e-6, 2.98e-8, 6.65e-10 | 11 |
| FC2 | 1.99e-6, 7.44e-9, 4.49e-11 | 3.41e-5, 8.96e-7, 2.96e-8 | 3.31e-5, 1.04e-6, 2.75e-8 | 15 |
| FC3 | 2.40e-6, 4.07e-8, 3.49e-10 | 9.15e-6, 1.99e-7, 4.27e-9 | 6.51e-6, 1.86e-7, 3.96e-9 | 7 |

FC1의 사건 수는 rtol에 따라 10~12다 (λ → 0에서 반올림 토크의 잠김·풀림 사건). B3는 rtol 1e-10만 검사할 것.

## 검사 (`fc_checks.m`, C1~C22)

- 오류: max_torque ≤ 0, radius ≤ 0 (PS에서도), gap ≤ 0, h ≤ 0, ov ≤ 0, ov ≥ h, k_t ≤ 0, c_t ≤ 0, b < 0, ω_e ≤ 0, dir X0 < 0 (back_stop false여도), dir X0 > gap + h.
- 통과: b = 0, X0 = gap + h, max_torque = inf (C20). Nuri는 max_torque를 유한으로 제한한다 (λ = 0에서 0 · Inf = NaN, 무한 한계는 강체 잠김과 같아 Two-mode로 쓸 수 있다).
