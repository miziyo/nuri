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
