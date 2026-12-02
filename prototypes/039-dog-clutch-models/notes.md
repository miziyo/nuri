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
