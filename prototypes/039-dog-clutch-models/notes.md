# 039 준비 메모 — Dog Clutch의 나머지 모델 (Dynamic with backlash, Dynamic modal, Friction clutch approximation)

출처: 038 `prototypes/038-dog-clutch/notes.md` (문서 요약, Two-mode 시험), Simscape 검은 상자 시험 (`bl_probe*.m`).

## Synchronizer 구조 (`synchronizer.ssc`, 암호화 아님, R2026a)

- Synchronizer = Dog Clutch (`shift_linkage = conserving`, 모델 clutch·backlash·dynamicmodal 중 하나) + Cone Clutch (`shift_linkage = conserving`) + Translational Detent (peak 방식).
- 연결: `dog_clutch.R = cone_clutch.B = R`, `dog_clutch.H = cone_clutch.F = H`, `dog_clutch.S = detent.R = S`, `cone_clutch.S = detent.C`. X1 = dog X, X2 = cone X.
- 매개변수 전달: dog `ring_hub_gap = dog_clutch_ring_hub_gap` (기본 5 mm), cone `ring_hub_gap = cone_clutch_ring_hub_gap` (3 mm), detent `peak_force` 500 N, `width` 3 mm, `init_pos = dog_init − cone_init`. 검사: dog gap > cone gap > 0, 강성·감쇠 > 0.
- 그러므로 Synchronizer 작업 전에 Dog Clutch의 직선 보존 포트 (conserving) 방식이 세 모델 모두 필요하다.

## 작업 나누기 (제안)

| 작업 | 내용 |
|---|---|
| 039 | Dog Clutch Dynamic with backlash (PS와 conserving) |
| 040 | Dog Clutch Dynamic modal (conserving만) |
| 041 | Dog Clutch Friction clutch approximation (PS와 conserving) |
| 042 | Synchronizer, Double-Sided Synchronizer (합성) |

## Dynamic with backlash, PS 방식 검은 상자 시험 (`bl_probe1.m`~`bl_probe4.m`, 2026-12-02)

시험 모델: 각속도 원천 (ω) → 토크 센서 → 클러치 H, 클러치 R → 기준. S = z [m]. 공통 stiffness k 100 N·m/rad, damping c 1 N·m·s/rad, backlash δ 10°, 이빨 N 6.

1. 상대각 φ = φ0 (`init_rel_angle`) + ∫ (ω_H − ω_R) dt. 풀린 동안에도 적분된다 (K5: φ0 3°이면 토크가 k·3° = 5.24만큼 다름).
2. 결합 ⇔ z ≥ gap + overlap (`engagement_overlap`, 문서는 conserving에서만 쓴다고 하지만 PS에도 쓰인다). L1 (overlap 1 mm) 4 mm, L2 (gap 2 mm) 5 mm, K4 6 mm. 풂도 같은 위치 (L3: 6 mm 아래로 가면 바로 풂, 이력 없음). 속도 조건 없음: `engagement_velocity`는 PS에서 효과 없음 (M1: ω 0.1 > 0.05에서도 결합). 시작에서도 z ≥ gap + overlap이면 결합 (M4~M6, N1~N6). 결합 상한 없음 (z가 gap + h를 넘어도 결합 유지, L9).
3. 결합 토크 (센서 값, H → R 전달): 감은 각 φ_w = mod(φ + π/N, 2π/N) − π/N (이빨 간격마다 반복).
   - φ_w > δ/2: T = k (φ_w − δ/2) + c ω
   - |φ_w| < δ/2: T = 0 (감쇠 항도 없음)
   - φ_w < −δ/2: T = k (φ_w + δ/2) + c ω
   - 확인: K1 (ω 0.1) φ = 5.73°에서 1.37335 = 100 (0.1 − 0.087266) + 0.1. φ = 30°에서 +43.4 → −41.9로 뜀 (다음 이빨). 결합 순간 φ_w가 크면 토크가 바로 그 값 (K4 t = 6.0에서 3.29, L8 −35.79).
4. 겹침에 비례하지 않는다 (K4: z 6~13 mm에서 완전 결합 식과 비 1.0000).
5. X = z (자르지 않음, L6 0.02, L7 −0.001).
6. clutch_damping = 0은 오류 ("Torsional damping must be greater than zero").

## Dynamic with backlash, conserving 방식 시험 (`cons_probe1.m`, `cons_probe2.m`)

포트: LConn1 = S (직선 보존), LConn2 = H, RConn1 = X, RConn2 = R (컴파일로 확인). S 마디: 힘 원천, (직선 스프링), 운동 센서. 질량 없음.

| 시험 | 조건 | 결과 |
|---|---|---|
| C1 | F 50 N, ω 0 | 앞 멈춤: z = gap + h + F/k_t = 13.05 mm (k_t = transl_stiffness 1e6) |
| C2 | F −50 N | 뒤 멈춤: z = −0.05 mm |
| C6 | F −50, back_stop 끔 | 점성만: v = F/visc_fric_transl = −0.5 m/s |
| C3 | ω 0.1 > engagement_velocity 0.05 | gap에서 막힘: z = gap + F/k_t = 3.05 mm |
| C4 | ω 0.02 < 0.05 | 들어감 (13.05 mm) |
| C5, D2, D3, D5 | φ0 25°, 6°, 10°, −5.1° (F 5 N) | gap에서 막힘 (3.005 mm) |
| D1, D4 | φ0 4°, −4.9° | 들어감: 이빨 맞음 ⇔ \|φ_w\| ≤ δ/2 |
| D6, D8 | ω 0.5, 직선 스프링 1000 N/m, F 5 / 6.5 N | 반쯤 들어갔다가 (최대 4.13, 5.36 mm) φ_w가 δ/2를 넘는 순간 (t = 0.1745 s) gap으로 밀려남 |
| D7 | 같은 조건 F 8 N | t = 0.14에 6 mm (gap + overlap)를 넘어 결합, 토크 전달 |

축 방향 이빨 마찰 (D7, 결합 뒤): F − k_s z − c v = F_Z = μ_K (|T|/R_m) tanh(4 v / v_th), μ_K = fric_coeff 0.05, R_m = radius 50 mm, v_th = 1e-3 m/s (고정값, 매개변수 아님: t = 0.3, 0.42 s 값에서 1.0e-3). 처음 (v 큼)에는 F_Z = |T| (0.05/0.05).

정리 (conserving):
- 링 위치 z (상태, `init_pos`), z' = v_S. 점성 visc_fric_transl · v.
- 멈춤 셋 (스프링 k_t, 감쇠 c_t = transl_damping): 뒤 (z < 0, back_stop일 때), 앞 (z > gap + h), 막힘 (z > gap, 풂 상태에서 이빨이 맞지 않거나 |Δω| > engagement_velocity일 때).
- 결합 ⇔ z ≥ gap + overlap (풂은 확인할 것). 결합하면 토크 법칙은 PS와 같다.

추가 (`cons_probe3.m`, `cons_probe4.m`):
- X = init_pos + S 변위 (E1, E2: X는 10 mm, 센서 위치는 0에서 시작).
- direction negative: 음의 방향으로 결합 (E3: F −50 → X = −13.05 mm, E3b: F 50 → X = +0.05 mm 뒤 멈춤). 결합 좌표 u = dir · X.
- init_pos 8 mm (≥ gap + overlap)이면 시작부터 결합 (E4, 토크 16.77 = k (0.25 − δ/2) + c ω).
- 음의 토크에서도 마찰 크기는 μ_K |T| / R_m (E5).
- 풂 ⇔ u < gap + overlap (E6: 처음 각 20°로 결합 상태에서 −50 N으로 빼면 X = 5.979 mm에서 토크 0, E7 overlap 1 mm: 3.989 mm). 이력 없음.

## 시제품 비교 (`bl_prototype.jl`, 감시 함수 없음)

- PS (K1, K2, K4, K5, L1, L3, L8): 토크 차이 최대 1.0e-12 (토크 크기 17~44 N·m). X 차이 4e-18.
- conserving (C1~C5, D1, D6, D7, E3~E6): DormandPrince (rtol 1e-10)로 X 차이 최대 1.6e-10, 토크 차이 7e-14.
- D8 (반쯤 들어갔다 밀려남): DormandPrince는 t = 0.175 s (막힘 멈춤이 갑자기 켜지는 곳)에서 Newton 실패. BDF (rtol 1e-10)는 X 차이 3.9e-12 (D6 2.6e-12).
  그러므로 멈춤 힘 = k_t · 깊이 + c_t · u' (밀려나는 동안에도 감쇠가 있다, 되튐 감쇠 있음)를 확인했다.

## 추가 검은 상자 시험 (`bl_probe5.m`, `cons_probe5.m`, `cons_probe6.m`)

- max_torque로 토크를 자르지 않는다 (P1: k 1e7에서 127336 N·m, P7: max_torque 10에서도 ±43.7).
- 매개변수 검사 (PS와 conserving 공통): backlash > 0, backlash < 2π/N, stiffness > 0, damping > 0, overlap > 0, overlap < tooth_height. n_teeth 1 허용 (P6). PS는 radius 0 허용 (P8).
- conserving 검사: radius > 0, fric_coeff > 0, transl_stiffness > 0, transl_damping > 0, visc_fric_transl ≥ 0, engagement_velocity > 0, ring_hub_gap > 0, tooth_height > 0, 0 ≤ dir · init_pos ≤ gap + h.
  - visc 0이면 질량 없는 S 마디에서 초기 조건 풀이 실패 (Q6, 구조 문제).
- direction negative: init_pos는 부호 있는 X0다 (E8: init_pos −8 mm → X −8 mm, 처음부터 결합, 토크 16.77 = E4와 같음). 8 mm는 "≥ 0" 오류.

## 멈춤 되튐과 관성 되먹임 (`cons_probe7.m`, `bl_probe6.m`)

- 질량 1 kg 링 (R1~R5)에서 세 법칙 비교 (BDF rtol 1e-10, X 최대 차이):

| 시험 | 자르지 않음 k·깊이 + c·u' | max(0, ·) | 압축에서만 감쇠 |
|---|---|---|---|
| R1 앞 멈춤, c_t 1e3 | 3.0e-12 | 2.5e-6 | 3.5e-4 |
| R2 앞 멈춤, c_t 10 | 1.5e-11 | 1.8e-7 | 3.6e-5 |
| R3 뒤 멈춤, c_t 10 | 9.1e-13 | 9.1e-13 | 8.6e-7 |
| R4 막힘 멈춤, c_t 10 | 1.5e-11 | 1.3e-7 | 2.8e-5 |
| R5 앞 멈춤, visc 0 | 6.2e-12 | 1.0e-3 | 3.8e-3 |

  결론: 멈춤 힘은 들어간 동안 k_t · 깊이 + c_t · u'이고 자르지 않는다 (되튐에서 끌어당기는 힘도 있다). 새 감시 면이 없다.
- 회전 쪽도 자르지 않는다: L8에서 음의 면을 ω > 0으로 떠날 때 T = k (d + δ/2) + c ω가 부호를 바꾸며 1e-12로 맞는다.
- 관성 JH — 클러치 — JR (J 0.01, k 100, c 0.1): G1 (ω_H0 80, 이빨 건너뜀), G2 (돌던 중 결합), G3 (ω_H0 3, 데드존 왕복).
  감시 없는 시제품: DormandPrince 토크 차이 3.6e-6, 1.3e-6, 4.1e-7 (토크 크기 50). BDF (rtol 1e-10)는 G1, G2에서 걸음 너무 작음.

## 감시 함수 시제품 (`bl_guarded.jl`)

모드 = 구역 (5) × 각 영역 (3) × 속도 (3) × 토크 부호 (2) × 이빨 번호 n (정수). 감시 7개 (모두 상승 방향):
1. 구역 아래 경계 − u, 2. u − 구역 위 경계, 3. 영역 아래 경계 − d, 4. d − 영역 위 경계,
5, 6. 속도 띠 (038처럼 둘로 나눔, 느림: ±Δω − ω_e, 빠름+: ω_e − Δω, 빠름−: ω_e + Δω), 7. 토크 부호 (−T 또는 T).
- 각 영역, 속도, 부호는 영향이 있는 구역에서만 따라간다 (PS 풂이나 conserving u ≤ gap에서 자유 회전하면 사건이 없다).
- 새로 따라가기 시작하면 그 점의 값으로 정한다 (영역과 n은 φ, 속도는 Δω, 부호는 T 또는 데드존 경계에서 ω의 부호).
- 처음 판은 d = φ − p · round((φ − m_r)/p)를 썼다 (037 방식). G3 DormandPrince에서 첫 접촉을 놓쳤다:
  자유 회전에서 첫 걸음이 커서 d가 이빨 반대쪽 (±p/2)의 뜀을 넘었고, 끝점의 감시 4가 다시 음수였다. 그 뜀에서 감시 3이 잘못 불렸다.
  고침: 이빨 번호 n을 모드에 저장하고 d = φ − n p (모드 안에서 연속)를 쓴다. 이음매를 지나면 n ± 1.
  같은 위험이 037 Detent의 구간 위치에도 있다 (넓은 구간, 자유 회전, 큰 걸음). 따로 확인한다.
- 사건 시각과 같은 출력 점: Simscape는 사건 뒤 값, Nuri는 사건 전 값을 적는다. 비교에서 그 점을 뺀다.
- 결과 (사건 시각 점 제외): PS K1~L8 토크 1.0e-12 이하 (DP, BDF 모두). conserving C~E, R 모두 X 3e-11 이하 (D8도 DP 통과).
  덜컹거림 G1~G3: DP 1.9e-6, 1.1e-6, 3.4e-7; BDF 4.3e-5, 5.0e-5, 2.4e-6 (사건 39, 43, 13개, Simscape와 같은 사건 수인지는 기준해로 확인).

## 명세 전 확인 (2026-12-02)

- 시제품 속도 1회차 (`nuri_wp.jl`, `simscape_backlash_dog_clutch_timing.m`): 최대 0.56 (BK3 bdf), 합격.
- 희소·조밀: DOPRI5 rtol 1e-10에서 BK1 0, BK2 5.2e-13, BK3 2.4e-11. `system_jacobian_pattern` 희소 대 밀집 BDF (사건 없음) 끝 값 차이 0 (`linear_solver` :auto, :sparse).
- Detent 고침 패치로 기존 Detent 단위 테스트를 돌리면 모드 번호 검사 3개만 실패한다 (126 통과). 기존 `DETENT` 벤치마크 27줄은 문자까지 같다.
- 시험하지 못한 경우 (기록): 링이 반쯤 구역에 있는 동안 느림 → 빠름 (속도 감시 5, 6의 느림에서 빠름 방향). BK2는 빠름 → 느림만 있다.
- BK1의 기록 t = 0.3 s는 결합 사건과 같은 시각이다. 그때 φ가 데드존이라 (T = 0) 앞뒤 값이 같아 문제없다.
