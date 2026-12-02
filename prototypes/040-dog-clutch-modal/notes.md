# 040 준비 메모 — Dog Clutch "Dynamic modal" (conserving만)

출처: Simscape R2026a 검은 상자 시험 `dm_probe1.m`~`dm_probe3.m` (2026-12-03), 매개변수 목록 `dm_params.m`.

## 보이는 매개변수 (Dynamic modal, 기본값)

w_threshold 5 rpm, tooth_height 10 mm, ring_hub_gap 3 mm, back_stop true, engaged_fric_transl 100 N·s/m,
disengaged_fric_transl 50 N·s/m, v_tol 0.1 m/s, f_tol 0.001 N, direction positive, engagement_overlap 3 mm,
engagement_block_stiffness 1e7 N/m, engagement_block_damping 300 N·s/m, init_pos 0.
없는 것: clutch stiffness·damping (잠김은 강체), transl_stiffness·damping (멈춤은 충돌 멈춤), engagement_velocity (시험 N7: 0.1로 바꿔도 0.3 rad/s에서 결합).

## 시험 모델

관성 JH (0.01) — 토크 센서 — 클러치 H, 클러치 R — 관성 JR (0.02), 토크 원천 τ_H (H). S 마디: 질량 m 0.5 kg (처음 속도 0, High), 힘 원천 F(t) = 계단 둘, 운동 센서.

## 법칙 (지금까지)

1. 결합하면 강체 잠김 (Δω = 0). 잠김 토크 = τ_H J_R / (J_H + J_R) (N6: −0.6667, S6: 0.00667).
2. 결합 순간 각운동량 보존 충격: N3, N7 (ω_H0 0.3, J 0.01/0.02) → 0.1.
   - 시작 결합 (N5, init_pos 8 mm)에서 Simscape는 0.15 (두 속도의 평균)를 준다. "초기 조건 풀이 실패, High 우선을 Low로" 경고가 함께 나온다 (두 관성의 처음 속도를 모두 High로 지정한 충돌). 운동량 보존이 아니라 초기화 완화의 결과로 본다 (확인 필요).
3. 결합 조건: 링이 u = gap + ov (6 mm)를 위로 지날 때 |Δω| ≤ w_threshold (5 rpm)이면 결합, 아니면 막힘 (N1, N2: 6.005 mm = 6 mm + 50/1e7).
4. 막힘: 링에 k_b (u − gap − ov) + c_b u′ 힘 (양쪽 방향). 당겨도 u ≥ gap이면 막힘에 남는다 (N4: −50 N → 5.995 mm, S1: −1000 N → 5.9 mm, S3: k_b 1e4, −10 N → 5.005 mm). u < gap이면 풀린다 (S2).
   - 막힘에서 |Δω|가 w_threshold 아래로 내려가면 결합 (N6: τ_H −1로 속도 차가 줄어 결합, 링은 13 mm로).
   - 막힘 동안 앞 멈춤이 없다 (Q6: k_b 1e4에서 링이 16.9 mm까지 감).
   - Q7 (k_b 1e4, c_b 10, F −50으로 뒤로)의 6 mm 아래 궤적은 스프링 없이 보인다. 4와 맞는지 시제품으로 확인할 것.
5. 결합에서 풂: u < gap (S6: 토크가 X = 2.98 mm에서 0. 결합은 3 mm까지 유지).
6. 링 점성: 풂·막힘 50 (disengaged_fric_transl), 결합 100 (engaged_fric_transl). Q1: v = 1 − 0.9 e^(−100 t) (풂, m 0.5), 6 mm 뒤 끝 속도 0.5 (결합). Q2: F 5에서 0.1 → 0.05 m/s.
7. 링 멈춤 (뒤 u = 0 (back_stop), 앞 u = gap + h (결합일 때)): 충돌 멈춤, 반발 0 (Q1: 0.52 m/s로 닿고 되튀지 않음, Q4: −0.667 m/s).
   멈춤을 떠날 때 링 속도를 ±v_tol (0.1 m/s)로 되맞춘다 (S4: 뒤 멈춤에서 +0.1, S5: 앞 멈춤에서 −0.1). 시작에 뒤 멈춤에 있고 F가 밀면 시작에서 0.1 (Q1, Q2의 v(0) = 0.1).
   이것은 031 Hard Stop `:impact`와 같은 규칙이다 (`hard_stops.jl` `velocity_reset`: 접촉에서 떠나면 ±velocity_tolerance). f_tol은 떠나는 힘 문턱.

## Nuri 구조 문제

- 한 부품이 두 곳에서 속도를 되맞춘다: 회전 잠김 (포트 H − R, 각운동량)과 링 멈춤 (포트 S − 땅, 링 운동량). 지금 `impulse_reset!`은 포트 1 − 2의 상대 속도와 상태 1의 위치 맞춤만 다룬다.
- 작업 040에 되맞춤 경로 (channel) 인터페이스가 필요하다: `velocity_reset`이 경로를 함께 돌려주고, 경로마다 상대 속도, 시험 모드, 맞출 상태를 부품이 정한다. 기본 경로 1은 지금과 같다 (기존 결과 불변).

## 시제품 (`dm_prototype.jl`, 2026-12-03)

- 되맞춤 경로 패치 (`@eval NuriNetwork`): request의 넷째 값이 경로. 경로마다 `reset_channel_velocity`, `reset_channel_state`, `reset_free_mode(c, mode, channel)`, `reset_probe_mode(c, mode, channel)`. 경로 1 기본값은 지금 동작.
- 막힘에서는 링 점성 (50)이 없고 막힘 스프링·감쇠만 있다 (Q6 맞춤: 6 mm 뒤 가속도에서 감쇠 9.8 ≈ c_b 10). 처음 판은 50을 더해 Q6 X가 4.3e-3 틀렸다.
- 멈춤 접촉 중 반올림으로 X가 −4e-19가 되면 떠난 직후 뒤 멈춤 감시 (−u)가 이미 양수라 다시 접촉했다 (N6, τ_H −1). 고침: 떠날 때 위치를 경계에 맞추고, 충돌은 멈춤 쪽으로 움직일 때만 받는다.
- 접촉 반력 q의 감시 부호: 뒤 접촉 dir q − f_tol, 앞 접촉 −dir q − f_tol (S4, S5로 확인).
- 결과 (사건 시각 기록 제외, DOPRI5와 BDF rtol 1e-10): 시험 17개 모두 X 5.5e-11, ω 2.8e-11, T 3.3e-16 이하.

## 시험 결과 더 (dm_probe4, MD 모델)

- 방향 negative는 거울 (U1: X −13 mm). back_stop false이면 링이 0 아래로 자유롭게 간다 (U2).
- 처음 결합에서 속도 차가 있으면 Simscape는 초기화 충돌 경고와 함께 두 속도의 평균을 준다 (U3, U4: 0.15). 물리 법칙이 아니라 초기화 결과다. Nuri는 038처럼 운동량 보존으로 한다. 시험 모델은 속도 차 없이 결합으로 시작한다 (MD2).
- 검사 (C1~C16): w_threshold > 0 (Inf 허용), k_b > 0, c_b > 0, engaged_fric_transl ≥ 0, disengaged_fric_transl ≥ 0, v_tol ≥ 0 (0 허용), f_tol ≥ 0, 0 ≤ dir X0 ≤ gap + h, 0 < ov < h, gap > 0. shift_linkage는 Dynamic modal에서 무시된다 (PS로 두어도 conserving으로 돈다, C16).
- 막힘에서 결합은 |Δω| ≤ w이고 u ≥ gap + ov일 때만 (MD3: Δω가 띠 안인데 u = 5.8 mm라 막힘에 남음). 처음 판은 u를 보지 않아 MD3이 0.31 s부터 틀렸다.
- 막힘 모드에 속도 띠의 쪽 (Δω > w, 띠 안, Δω < −w)을 둔다. min(w ∓ Δω, u − gap − ov) 감시는 링이 6 mm 둘레에서 떨 때 빈 사건 9~11개를 냈다 (N1, N2, N4, S1).
- MD1 (토크 0.5~2.5 s), MD2, MD3 (토크 0.04)의 Simscape 차이 (DOPRI5 rtol 1e-10, 출력별 상대): MD1 ω 2.7e-10, T 1.9e-15, X 2.2e-8; MD2 ω 9.9e-10, T 3.5e-10, X 1.3e-10; MD3 ω 1.5e-11, T 5.2e-16, X 1.6e-10.
