# 046 메모 (042에서 준비) — Synchronizer, Double-Sided Synchronizer (Simscape Driveline)

출처: R2026a `sdl/+sdl/+clutches/synchronizer.ssc`, `double_sided_synchronizer.ssc` (암호화 아님, 2026-12-03 읽음).

## 구조 (합성 블록, 자기 식 없음)

Synchronizer: 포트 S (직선), R, H (회전), 출력 X1 (dog X), X2 (cone X), 열 포트 T (friction_model 3, 4일 때만).

    dog_clutch  = Dog Clutch (conserving, model = clutch | backlash | dynamicmodal, Two-mode는 없다)
    cone_clutch = Cone Clutch (conserving, visc_fric_transl 0)
    detent      = Translational Detent (parameterization 1 = peak force와 width, init_pos = dog_init − cone_init)
    connect(dog.R, cone.B, R)   connect(dog.H, cone.F, H)
    connect(dog.S, detent.R, S) connect(cone.S, detent.C)   ← cone.S는 안쪽 마디 (밖으로 나가지 않음)
    X1 = dog.X, X2 = cone.X

- 매개변수 전달: dog ring_hub_gap = dog_clutch_ring_hub_gap (기본 5 mm), cone ring_hub_gap = cone_clutch_ring_hub_gap (3 mm),
  dog/cone 각자의 transl_stiffness·damping, dog visc_fric_transl, 공통 direction, back_stop, tooth_height, engagement_overlap, engagement_speed.
  detent: peak_force 500, width 3 mm, mu_visc = detent_visc_fric_transl 0.1, friction_ratio 0.01, v_thr 0.05.
  cone: d_o, d_i, theta, mu_static 0.35, mu_coulomb 0.3, w_tol, force_min 1.
- 처음 상태 `initial_state_locked` (synchronizerIC): 1 풂, 2 cone 잠김, 3 cone과 dog 잠김 (dog initial_state_engaged = (==3), cone initial_state_locked = (==2 또는 3)).
- 검사: dog_visc ≥ 0, dog gap > cone gap > 0, dog/cone 강성·감쇠 > 0.

Double-Sided: 포트 S, R, HA, HB. dog_A, dog_B, cone_A, cone_B, detent 하나.
- A는 direction −1, B는 direction +1, back_stop 0, dog visc_fric_transl/2씩.
- connect(dog_A.R, dog_B.R, cone_A.B, cone_B.B, R), (dog_A.H, cone_A.F, HA), (dog_B.H, cone_B.F, HB), (dog_A.S, dog_B.S, detent.R, S), (cone_A.S, cone_B.S, detent.C).
- initial_state_locked: 1 dog A, 2 cone A, 3 풂, 4 cone B, 5 dog B (doubleSynchronizerIC).

## Nuri에 필요한 것

- 합성 부품 (macro): 한 부품을 넣으면 하위 부품 셋 (또는 다섯)과 안쪽 마디 (cone S)를 회로망에 펼친다. 출력 X1, X2를 하위 부품 출력으로 잇는다. CLI 이름 하나.
  지금 NuriNetwork에는 합성 방법이 없다 (`add_component!`는 부품 하나). 변속기 블록 (조립 Driveline: 여러 기어·클러치)도 같은 방법을 쓸 수 있다.
- 열 포트 모델 (friction_model 3, 4)은 범위 밖 (032~041과 같다).
- Translational Detent의 peak 방식 (037)과 Cone Clutch conserving의 back_stop false, visc 0이 있는지 확인할 것.

## 044 시험 결과 (2026-12-03)

포트: LConn = (S, R), RConn = (X1, X2, H) (sy_probe 컴파일로 확인).

시험 모델 (`sy_probe_build.m`, `sy_nuri.jl`): JH 0.05 (20 rad/s) − H, R − JR 0.1, dH 0.05, dR 0.3, 슬리브 질량 1 kg, 힘 F.
- SY1 (dog clutch 모델): F = 램프 1000 N/s (0 s) + 램프 −1000 N/s (0.7 s) + 계단 −1500 N (2 s). cone이 먼저 동기화하고 잠김, 0.51 s에 detent를 넘어 dog 물림.
- SY2 backlash, SY3 dynamicmodal (같은 하중). SY4 넘침 (계단 300, +400 at 0.5, −1500 at 2): 300 N 계단으로 detent를 넘어 미끄럼 18.6 rad/s에서 dog 물림.

Nuri 손 조립에서 막힌 곳과 시험 고침 (모두 작업 사본에만):
| # | 문제 | 원인 | 시험 고침 | 결과 |
|---|---|---|---|---|
| A | "dependent states in nonlinear networks are not supported" | detent tanh 때문에 회로망이 비선형, 잠긴 클러치가 두 관성을 묶음 | 비선형 회로망에서 줄인 식 [F_keep(z); Wᵀ(B_x ẋ(z) + b_t)] = 0을 Newton으로 풂. Wᵀ J(z) = 0 (구조적) 검사 | SY1 dog 잠김 통과 |
| B | 이중 잠김 (dog와 cone, 병렬 Fundamental 둘)이 "singular network equations" (선형 회로망에서도) | 겹친 제약: Wᵀ F ≡ 0인 조합은 미분해도 식이 없음 | 상태 계수 0인 조합 m개를 골라 줄인 행렬의 오른쪽 영공간 V로 Vᵀ z = 0 행을 더함 (토크 균등 분배) | Simscape `double_lock.m`도 균등 분배 (−9.36, −9.36 N·m). Nuri 병렬 시험 통과 |
| C | "impulse reset needs inertia at the component ports" | 다른 잠긴 부품이 포트를 이미 묶어 충격량 기울기 0 | 기울기 0이고 이미 목표 속도면 충격량 0으로 모드만 바꿈 | 통과 |
| D | Newton이 v = ±50 사이를 오감 | detent tanh 포화 구간에서 기울기 μ_v 0.1뿐 (cone 빈 구간이면 안쪽 마디 sc 속도를 detent 식 하나가 정함) | detent `newton_step_scale`: 0 쪽 걸음 |Δa| ≤ max(2, |a_old| − 1), a = 4v/v_thr | 통과 |
| E | SY3 cone이 슬리브를 따라가지 않음 | 시작 시험점 cone 위치 −6e-57 (반올림)로 뒤 접촉 모드 진입, 위치 0에서 재시작해 떠나는 사건을 놓침 | cone 뒤 멈춤 진입은 링 속도 < −1e-12 m/s일 때만 | SY3 최대 상대 차이 2e-3 |
| F1 | SY4 detent 구간 7 → 14를 한 사건에 건넘 | D3: detent 위치가 노치 중심 매듭 (0)에 정확히 있다가 cone 접촉 사건 순간부터 늘어남. 재시작 왼쪽 값을 t + δ에서 읽어 교차를 잃음 | (미정) 노치 중심은 양쪽 기울기가 같아 꺾임이 아님 → 같은 기울기 매듭을 빼면 이 경우는 사라짐 | t_end 0.007이면 Simscape와 같음 |
| F2 | SY2 0.563 s 뒤 거꾸로 된 마찰 | 시험 하중 때문에 접촉 순간 N = c v = 1000 × 0.001 = 1 N = N_min (경계). 마찰 모드로 들어간 뒤 N < N_min 교차 (δ 안)를 잃음 (D3), 모드 2의 s = (N − N_min) r가 음수 | (미정) 시험 하중을 경계에서 떼거나 모드 2의 s를 0 아래로 내리지 않기 | — |

현재 비교 (NDF rtol 1e-8): SY1 최대 상대 차이 9.3e-4, SY3 2.0e-3, SY2 0.67 (F2), SY4 0.39 (F1).

## 045 설계 메모 (044 뒤)

- 044 (회로망 풀이 고침 A~E)가 먼저다. 045는 그 위에서 합성 부품과 Synchronizer 두 블록을 만든다.
- 합성 부품: `abstract type CompositeComponent end` (Component가 아님). `add_component!(network, name, c::CompositeComponent, nodes...)`가
  `composite_ports(c)` (포트 분야)로 검사하고 `expand(c)` = [(하위 이름, 부품, 포트 표)]를 차례로 더한다. 포트 표 원소는 정수 (바깥 포트 번호)
  또는 문자열 (안쪽 마디 이름, 회로망에서는 "$name/$inner"). 하위 이름 "$name/dog", "$name/cone", "$name/detent".
  출력 순서는 부품 추가 순서라 Synchronizer는 [X1 (dog X), X2 (cone X)]가 된다 (detent는 출력 없음).
- detent는 `:tlu` 표 12점 (중심 매듭 0을 뺌: ξ = ±1/6 … ±1, η 같음, 범위 밖 끝 값 0)으로 만든다. 힘 곡선은 `:force` 13점과 같고
  (중심 양쪽 기울기 1.5 F_pk/(W/2)로 같음), 중심 매듭 사건이 없어 D3 (F1)을 피한다. friction_ratio의 F_pk = max|F_j| = peak로 같다.
- 시험 하중: 램프 1000 N/s는 접촉 순간 N = (1000/1e6) × 1000 = 1 N = N_min (경계, F2). 800 N/s로 바꾼다.
- 처음 상태: synchronizerIC 1 풂, 2 cone 잠김, 3 cone과 dog 잠김. Double-Sided: 1 dog A, 2 cone A, 3 풂, 4 cone B, 5 dog B.
- Double-Sided: A는 direction −1, B는 +1, back_stop 없음, dog visc를 반씩. detent 하나 (R = S, C = 두 cone S의 공통 안쪽 마디).
- 800 N/s 하중 (램프 800 N/s, −800 N/s at 0.9 s, 계단 −1500 at 2 s) 결과, Nuri 손 조립 (044 시험 고침, detent는 아직 `:force`) 대 Simscape ode15s 1e-10,
  NDF rtol 1e-8, 기록 3001개의 출력별 최대 상대 차이: SY1 [6.9e-9, 2.5e-8, 1.0e-7, 1.6e-7], SY2 [8.1e-9, 3.0e-8, 4.3e-6, 4.4e-6], SY3 [1.5e-8, 5.3e-8, 4.6e-8, 3.8e-8].
- 중심 매듭 없는 `:tlu` 12점 detent (sy_nuri.jl `sy_detent`)로 다시 비교 (NDF rtol 1e-8): SY1 최대 1.6e-7, SY2 2.4e-6, SY3 5.4e-8,
  SY4 (넘침, 1000 N/s 아님: 계단 하중) 1.7e-7 (`:force` 13점이면 0.39, F1).
- 처음 상태: SY5 (synchronizerIC locked = cone과 dog 잠김, dog X0 15 mm, cone X0 3.2 mm (cone 잠김은 X0 ≥ gap 3 mm가 Simscape 검사), ω 10/10, 0.5 s −780 N)
  최대 상대 차이 3.2e-8 (시작부터 이중 잠김: 044 B). SY6 (coneLocked, dog X0 4.2 mm, cone X0 3.5 mm, 450 N + 램프) 1.1e-7.
- Double-Sided (`ds_probe.m`, `ds_nuri.jl`): 포트 LConn = (S, R, HA), RConn = (X1, X2, HB). X1 = dog A X, X2 = cone A X.
  JA 0.05 (20 rad/s), JB 0.05 (−10), JR 0.1, 감쇠 0.05/0.05/0.3, F = 램프 800 (0) − 램프 800 (0.9) − 계단 1500 (1.5) + 계단 780 (2.5).
  DS1 clutch 최대 2.0e-7, DS2 backlash 2.3e-4 (ω_R), DS3 dynamicmodal 1.7e-7. (dynamicmodal은 engaged/disengaged 점성을 반으로 나누지 않는다. 다른 모델은 dog visc/2.)
- 처음 상태 enum: synchronizerIC = unlocked 1, coneLocked 2, locked 3. doubleSynchronizerIC = lockedA 1, coneLockedA 2, unlocked 3, coneLockedB 4, lockedB 5.

## 046 준비 (2026-12-03, 045 병합 뒤)

- 기준해 `reference.jl` (손 조립, DOPRI5 rtol 1e-13)을 `benchmarks/data/synchronizer_reference_<이름>.csv`로 썼다. Double-Sided 손 조립의 부품 순서를
  합성 부품 순서 (dog A, cone A, dog B, cone B, detent)로 바꿨다 (출력 7행 X1, 8행 X2).
- Simscape CSV `benchmarks/matlab/simscape_synchronizer.m` (301개)가 이전 시험 기록 (3001개의 10개마다)과 ≤ 7e-7 (SY2) 안에서 같다.
- `measure_reference.jl`: 9개 모델 × 3 방법 × rtol 1e-6, 1e-8, 1e-10. 표는 명세 B1. DS1 DOPRI5 rtol 1e-6만 2.6e-3.
- `measure_b2_b4.jl`: rtol 1e-10 대 Simscape (B2) SY2 8.1e-7, 나머지 ≤ 3.6e-8. 처음 상태 시험 (B4) ≤ 1.4e-8.
- 처음 상태 시험 (`init_probe.m`, `init_nuri.jl`):
  | 이름 | 구성 | Simscape | Nuri 손 조립 차이 |
  |---|---|---|---|
  | SI1 | backlash, locked, dog 15 mm, cone 3.2 mm | 풀림 | 1.5e-8 (dog 잠김 표시 없이) |
  | SI2 | dynamicmodal, locked, dog 15 mm (= gap + h, 앞 멈춤 경계) | 풀림 | 0.16 (X), 처음 1 ms부터. Modal dog 링이 앞 멈춤 경계에서 시작하는 경우. 범위 밖 |
  | SI3, SI4 | dynamicmodal, locked와 coneLocked, dog 14 mm | 둘이 같음 | 6.5e-10 |
  | DI1~DI4 | Double-Sided, dog X0 ±15, ±4.2 mm | 컴파일 오류 "Initial shift linkage position must be ≥ 0" (dog A, B가 같은 X0를 반대 방향으로 씀) | — |
  | DZ1~DZ5 | Double-Sided, dog와 cone X0 0 | 컴파일 오류 (잠긴 cone은 |X0| ≥ gap) | — |
  | DY1, DY2, DY4, DY5 | Double-Sided, dog X0 0, cone X0 ∓3.5 mm | 풀림. lockedA = coneLockedA, coneLockedB = lockedB | ≤ 4.3e-9 |
- 045 띠 폭 비교 (문제 기록 045 2.1): 1e-13 gap은 SY4 BDF rtol 1e-6 "inconsistent dependent states", 1e-14 gap은 SY3, DS3 DOPRI5 1e-13이 깨진다. 1e-12 gap 유지.
