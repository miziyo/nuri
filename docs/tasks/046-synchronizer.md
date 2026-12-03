# 046 — Simscape Driveline Synchronizer, Double-Sided Synchronizer (합성 부품)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3)를 읽는다. 이어서 아래 명세를 읽는다.

- `docs/tasks/034-cone-clutch.md`: `ConeClutch{:conserving}`.
- `docs/tasks/037-detent.md`: `TranslationalDetent`, `:tlu` 표.
- `docs/tasks/039-backlash-dog-clutch.md`, `040-modal-dog-clutch.md`, `041-friction-dog-clutch.md`: 세 Dog Clutch 모델과 CLI 표.
- `docs/tasks/044-network-robustness.md`: 겹친 잠김, 비선형 종속 상태.
- `docs/tasks/045-event-zero-guard.md`.

참고 파일 (`prototypes/046-synchronizer/`):

- `notes.md`: 구조, 검은 상자 시험, 측정.
- `sy_nuri.jl`, `ds_nuri.jl`, `init_nuri.jl`, `sy_nuri_defs.jl`: 손 조립 시험 모델.
- `reference.jl`, `measure_reference.jl`, `nuri_wp.jl`.
- `benchmarks/matlab/simscape_synchronizer.m`, `benchmarks/matlab/simscape_synchronizer_timing.m`.

시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 기존 규칙은 그대로 둔다.

## 목표

1. 회로망에 합성 부품 (여러 부품과 안쪽 마디를 한 이름으로 넣는 부품)을 더한다.
2. Simscape Synchronizer와 Double-Sided Synchronizer를 합성 부품으로 더한다. 새 물리 식은 없다. 기존 Dog Clutch (세 모델), Cone Clutch (conserving), Translational Detent를 잇는다.
3. 시험 모델 SY1~SY6, DS1~DS3을 기준해와 Simscape에 비교하고, Simscape 처음 상태 시험 8개를 재현하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Simscape 구조 (R2026a `sdl/+sdl/+clutches/synchronizer.ssc`, `double_sided_synchronizer.ssc`, 암호화 아님)

Synchronizer는 자기 식이 없는 합성 블록이다.

    dog_clutch  = Dog Clutch (shift_linkage conserving, model = clutch | backlash | dynamicmodal)
    cone_clutch = Cone Clutch (shift_linkage conserving, visc_fric_transl = 0)
    detent      = Translational Detent (parameterization = peak force와 width, init_pos = dog_init − cone_init)
    connect(dog.R, cone.B, R)    connect(dog.H, cone.F, H)
    connect(dog.S, detent.R, S)  connect(cone.S, detent.C)   ← cone.S는 안쪽 마디다 (밖으로 나가지 않는다)
    출력 X1 = dog.X, X2 = cone.X

- 매개변수 전달: 아래 "생성자" 표. 공통 direction, back_stop, tooth_height, engagement_overlap, engagement_speed를 dog와 cone에 함께 준다.
- 처음 상태 (`initial_state_locked`, enum synchronizerIC): 1 unlocked, 2 coneLocked, 3 locked.
  - dog `initial_state_engaged` = (상태 == locked).
  - cone `initial_state_locked` = (상태가 coneLocked 또는 locked).
- 검사 (`assert`): dog_clutch_visc_fric_transl ≥ 0, dog gap > cone gap, cone gap > 0, dog와 cone의 멈춤 강성 > 0, 멈춤 감쇠 > 0.

Double-Sided Synchronizer: dog_A, dog_B, cone_A, cone_B, detent 하나.

    connect(dog_A.R, dog_B.R, cone_A.B, cone_B.B, R)
    connect(dog_A.H, cone_A.F, HA)    connect(dog_B.H, cone_B.F, HB)
    connect(dog_A.S, dog_B.S, detent.R, S)    connect(cone_A.S, cone_B.S, detent.C)
    출력 X1 = dog_A.X, X2 = cone_A.X

- A는 direction negative, B는 positive. back_stop은 둘 다 없다. direction과 back_stop 매개변수가 없다.
- dog visc_fric_transl은 A와 B에 반씩 준다 (dynamicmodal의 engaged/disengaged 점성은 반으로 나누지 않는다. dynamicmodal에는 visc_fric_transl이 없다).
- 네 부품이 같은 처음 위치를 쓴다: dog A, B는 dog_clutch_init_pos, cone A, B는 cone_clutch_init_pos.
- 처음 상태 (doubleSynchronizerIC): 1 lockedA, 2 coneLockedA, 3 unlocked, 4 coneLockedB, 5 lockedB.
  - dog A 잠김 표시 = (상태 == lockedA), dog B = (lockedB).
  - cone A 잠김 = (lockedA 또는 coneLockedA), cone B = (coneLockedB 또는 lockedB).
- init_rel_angle은 A, B 따로다 (init_rel_angle_A, init_rel_angle_B).

### 검은 상자 시험으로 확인한 것 (2026-12-03, `notes.md`)

- 포트: Synchronizer LConn = (S, R), RConn = (X1, X2, H). Double-Sided LConn = (S, R, HA), RConn = (X1, X2, HB).
- 손 조립 (Nuri 부품 셋 또는 다섯과 안쪽 마디)이 Simscape 시험 모델 9개와 1e-7 안에서 맞는다 (DS2 1e-5).
- Translational Detent는 `:tlu` 표 12점으로 만든다: 037 `DETENT_NOTCH_POSITION_RATIOS`와 `DETENT_NOTCH_VALUE_RATIOS`에서 가운데 점 (0, 0)을 뺀 점. 위치는 비율 × (width/2), 힘은 비율 × peak_force다.
  - 힘 곡선은 peak 방식 13점과 같다. 중심 양쪽 기울기가 같아서 중심 매듭은 꺾임이 아니다.
  - friction_ratio의 기준 힘도 같다 (`:tlu`는 max|F_j| = peak).
  - 중심 매듭을 빼는 이유: 중심 매듭에 정확히 선 detent에서 SY4가 한 사건에 구간 7 → 14를 건넌다 (044 문제 0.10, 차이 0.39 → 1.7e-7).
- 처음 상태 (`init_probe.m`, `init_nuri.jl`):
  - SI1 (backlash, locked, dog X0 15 mm, cone X0 3.2 mm)이 손 조립과 1.5e-8 안에서 맞는다. backlash dog에는 잠김 표시를 주지 않는다 (결합은 위치로 정해진다).
  - SI3 (dynamicmodal, locked, dog 14 mm)과 SI4 (같은 모델, coneLocked)의 Simscape 결과가 같다. 이 시험 (ω_H0 = ω_R0)에서 dynamicmodal dog의 잠김 표시는 효과가 없었다. 손 조립 (표시 없음)과 6.5e-10 안에서 맞는다.
  - Double-Sided: dog 링 두 개가 같은 X0를 반대 방향으로 쓰므로 dir X0 ≥ 0 검사 때문에 dog X0는 0이어야 한다 (0이 아니면 Simscape 컴파일 오류). 잠긴 cone은 |X0| ≥ cone gap이어야 한다. dog X0 0, cone X0 ∓3.5 mm로 처음 상태 네 개 (DY1, DY2, DY4, DY5)가 풀리고 손 조립과 4.3e-9 안에서 맞는다. lockedA와 coneLockedA는 결과가 같다 (이 시험은 세 속도가 같다. 위치 0의 dog 잠김 표시는 효과가 없었다). Nuri 손 조립은 clutch dog A에 `initial_engaged=true`를 주고도 같은 결과다.
- Nuri의 하위 부품 검사가 같은 오류를 낸다: `FrictionDogClutch`·`BacklashDogClutch` conserving의 dir X0 ≥ 0, `ConeClutch`의 "잠김이면 dir X0 ≥ gap, 풂이면 dir X0 ≤ gap".

### 시험 모델 (`sy_nuri.jl`, `ds_nuri.jl`, `simscape_synchronizer.m`)

Synchronizer 공통: `sh` (h), `sr` (r) 회전 센서, `jh` 관성 0.05 (h), `jr` 0.1 (r), `dh` 감쇠 0.05 (h − 기준), `dr` 0.3 (r − 기준), `sync` (h, r, s), `m` 질량 1 kg (s), `fs` 힘 원천 (s − 기준). 블록 `net`, 힘 합 `f` (`Sum(ones(n))`), 원천 `f_1`, `f_2`, ….

| 모델 | dog 모델 | 처음 상태, 위치, ω_H0/ω_R0 | 힘 F | 사건 (DOPRI5, BDF, NDF rtol 1e-10) |
|---|---|---|---|---|
| SY1 | clutch | unlocked, 0, 20/0 | 램프 800 N/s (0 s) + 램프 −800 N/s (0.9 s) + 계단 −1500 N (2.0 s) | 47, 47, 47 |
| SY2 | backlash | SY1과 같다 | SY1과 같다 | 55, 55, 55 |
| SY3 | dynamicmodal | SY1과 같다 | SY1과 같다 | 29, 39, 44 |
| SY4 | clutch | SY1과 같다 | 계단 +300 (0 s), +400 (0.5 s), −1500 (2.0 s) | 44, 45, 44 |
| SY5 | clutch | locked, dog 15 mm, cone 3.2 mm, 10/10 | 계단 −780 N (0.5 s) | 30, 30, 30 |
| SY6 | clutch | coneLocked, dog 4.2 mm, cone 3.5 mm, 10/10 | 계단 450 N (0 s) + 램프 800 (0.5 s) + 램프 −800 (0.8 s) | 12, 13, 12 |

- 램프는 `NuriSystem.Ramp(; slope, start_time_s)`, 계단은 `NuriSystem.Step(time_s, 0, 크기; zero_crossing=true)`다.
- SY5의 원천은 `f_1` 계단, `f_2`, `f_3` `Constant(0)`이다 (`sy_nuri.jl`과 같다).
- 출력: [ω_H, ω_R, X1, X2] = 회로망 출력 1, 3, 5, 6행.

Double-Sided 공통: `sa` (ha), `sr` (r), `sb` (hb) 회전 센서, `ja` 0.05 (ha, 20 rad/s), `jb` 0.05 (hb, −10 rad/s), `jr` 0.1 (r), `da` 0.05, `db` 0.05, `dr` 0.3 (모두 기준으로), `sync` (ha, r, hb, s), `m` 1 kg (s), `fs` (s − 기준), `ms` 직선 센서 (s − 기준). F = 램프 800 (0 s) + 램프 −800 (0.9 s) + 계단 −1500 (1.5 s) + 계단 +780 (2.5 s).

| 모델 | dog 모델 | 사건 (DOPRI5, BDF, NDF rtol 1e-10) |
|---|---|---|
| DS1 | clutch | 50, 50, 50 |
| DS2 | backlash | 63, 63, 63 |
| DS3 | dynamicmodal | 50, 50, 50 |

- 출력: [ω_HA, ω_R, ω_HB, X1, X2] = 회로망 출력 1, 3, 5, 7, 8행.
- 시험 모델 이름의 부품 순서는 위 목록 순서다. 합성 부품은 `sync` 자리에 하위 부품을 펼친다.
- 시간은 모두 3 s, 기록 301개 (`n_steps` 300).

### 기준해 (`reference.jl`)

손 조립 회로망 (하위 부품 순서와 마디가 합성 부품과 같다)을 DOPRI5 rtol 1e-13, atol 1e-16으로 푼 해다. 파일 `benchmarks/data/synchronizer_reference_<이름>.csv`. 열: Synchronizer t_s, w_h, w_r, x1, x2. Double-Sided t_s, w_ha, w_r, w_hb, x1, x2.

- 이 기준해는 Nuri 자신의 해다. B1은 자기 수렴 검사이고, 독립 검사는 B2 (Simscape)다.
- 같은 모델의 DOPRI5 rtol 1e-12와 이 해의 차이: DS2 6.2e-9, 나머지 ≤ 4.2e-11.
- Simscape (기록 301개)와 rtol 1e-10 해의 차이: SY2 8.1e-7, 나머지 ≤ 3.6e-8 (아래 B2).
- Simscape CSV: `benchmarks/data/simscape_synchronizer_<이름>.csv` (ode15s RelTol 1e-10, AbsTol 1e-12, 기록 301개, 같은 열).

## 구현할 것

### 1. 합성 부품 (`packages/NuriNetwork/src/composite_component.jl`, 새 파일)

- `abstract type CompositeComponent end`. `Component`의 하위 타입이 아니다. 내보낸다.
- 인터페이스 (합성 부품 타입이 정의한다):
  - `composite_port_domains(c)`: 바깥 포트의 분야 튜플.
  - `composite_parts(c)`: 하위 부품 목록. 원소는 `(suffix::String, component::Component, ports::Tuple)`다. `ports`의 원소는 바깥 포트 번호 (`Int`) 또는 안쪽 마디 이름 (`String`)이다.
- `add_component!(network, name, c::CompositeComponent, nodes::AbstractString...)`:
  1. 먼저 모두 검사한다. 오류가 나면 회로망을 바꾸지 않는다 (기존 `add_component!`와 같다).
     - `nodes` 수 = `length(composite_port_domains(c))`. 아니면 오류 "$name ($(typeof(c))) needs N nodes, got M".
     - 하위 이름 "$name/$suffix"가 이미 있으면 오류 "duplicate component name: …".
     - 안쪽 마디 이름 "$name/$inner"가 이미 회로망에 있거나 `nodes`에 있으면 오류 "internal node … already exists".
     - 마디마다 분야가 맞아야 한다: 기존 마디의 분야, 이 검사에서 먼저 정한 분야, 하위 부품 포트의 분야 (`port_domains`)가 모두 같다. 바깥 포트에서는 `composite_port_domains(c)`도 같아야 한다. 아니면 기존 오류 문장과 같은 형식 ("$name/$suffix port k is …, node … is …").
     - "ground"는 바깥 마디로 허용한다 (분야 검사 없음, 기존과 같다).
  2. 하위 부품을 `composite_parts` 순서대로 기존 `add_component!`로 더한다. 이름은 "$name/$suffix", 마디는 바깥 포트 번호를 `nodes`로, 안쪽 이름을 "$name/$inner"로 바꾼 것이다.
  3. 더한 하위 부품 번호의 벡터를 돌려준다.
- docstring에 규칙과 예 (Synchronizer)를 쓴다.
- 이름에 "/"가 들어가도 기존 코드에 문제가 없다 (이름을 나누는 코드가 없다: 검수 확인).

### 2. Synchronizer (`packages/NuriNetwork/src/synchronizer.jl`, 새 파일)

`Synchronizer <: CompositeComponent`. 필드: `dog` (세 Dog Clutch 타입 중 하나), `cone::ConeClutch{:conserving}`, `detent::TranslationalDetent`. 내보낸다.

- 포트: H (1, 회전), R (2, 회전), S (3, 직선). Dog Clutch와 같이 회전 포트가 먼저다.
- `composite_parts`: ("dog", dog, (1, 2, 3)), ("cone", cone, (2, 1, "sc")), ("detent", detent, (3, "sc")).
  - cone의 B = R, F = H (Simscape 연결과 같다).
  - 회로망 출력 순서는 부품 순서라 [X1 (dog X), X2 (cone X)]다. detent는 출력이 없다.

생성자 키워드와 기본값 (Simscape 기본값, SI):

| 묶음 | 키워드 = 기본값 | 쓰는 부품 |
|---|---|---|
| dog 모델 | `dog_model=:clutch` (`:clutch`, `:backlash`, `:dynamicmodal`) | dog 타입 선택 |
| cone | `outer_diameter_m=0.15`, `inner_diameter_m=0.1`, `cone_half_angle_rad=12π/180`, `static_coefficient=0.35`, `kinetic_coefficient=0.3`, `threshold_force_N=1` | cone |
| dog 공통 | `mean_radius_m=0.05` | clutch, backlash |
| clutch | `max_torque_N_m=1000` | `FrictionDogClutch` |
| backlash | `tooth_count=6`, `backlash_rad=10π/180`, `stiffness_N_m_rad=1e7`, `damping_N_m_s_rad=100`, `tooth_friction_coefficient=0.05`, `initial_angle_rad=0` | `BacklashDogClutch` |
| dynamicmodal | `engagement_threshold_rad_s=5·2π/60`, `engaged_viscous_N_s_m=100`, `disengaged_viscous_N_s_m=50`, `velocity_tolerance_m_s=0.1`, `force_tolerance_N=0.001`, `block_stiffness_N_m=1e7`, `block_damping_N_s_m=300` | `ModalDogClutch` |
| detent | `peak_force_N=500`, `notch_width_m=0.003`, `detent_viscous_N_s_m=0.1`, `friction_ratio=0.01`, `threshold_velocity_m_s=0.05` | detent |
| 연결 | `direction=:positive`, `engagement_speed_rad_s=Inf`, `dog_ring_hub_gap_m=0.005`, `engagement_overlap_m=0.003`, `tooth_height_m=0.01`, `cone_ring_hub_gap_m=0.003`, `back_stop=true` | 아래 |
| 멈춤 | `dog_stop_stiffness_N_m=1e6`, `cone_stop_stiffness_N_m=1e6`, `dog_stop_damping_N_s_m=1e3`, `cone_stop_damping_N_s_m=1e3`, `dog_linkage_viscous_N_s_m=100` | 아래 |
| 처음 | `initial_state=:unlocked` (`:unlocked`, `:cone_locked`, `:locked`), `dog_initial_position_m=0`, `cone_initial_position_m=0` | 아래 |

하위 부품 (모두 conserving 연결):

- `:clutch` → `FrictionDogClutch(; shift_linkage=:conserving, max_torque_N_m, mean_radius_m, ring_hub_gap_m=dog_ring_hub_gap_m, tooth_height_m, engagement_overlap_m, initial_engaged=(initial_state == :locked), back_stop, stop_stiffness_N_m=dog_stop_stiffness_N_m, stop_damping_N_s_m=dog_stop_damping_N_s_m, linkage_viscous_N_s_m=dog_linkage_viscous_N_s_m, engagement_speed_rad_s, direction, initial_position_m=dog_initial_position_m)`.
- `:backlash` → `BacklashDogClutch(; shift_linkage=:conserving, stiffness_N_m_rad, damping_N_m_s_rad, backlash_rad, tooth_count, ring_hub_gap_m=dog_ring_hub_gap_m, tooth_height_m, engagement_overlap_m, initial_angle_rad, mean_radius_m, tooth_friction_coefficient, stop_stiffness_N_m=dog_…, stop_damping_N_s_m=dog_…, linkage_viscous_N_s_m=dog_…, back_stop, engagement_speed_rad_s, direction, initial_position_m=dog_initial_position_m)`. 잠김 표시는 주지 않는다 (SI1).
- `:dynamicmodal` → `ModalDogClutch(; engagement_threshold_rad_s, ring_hub_gap_m=dog_ring_hub_gap_m, tooth_height_m, engagement_overlap_m, back_stop, engaged_viscous_N_s_m, disengaged_viscous_N_s_m, velocity_tolerance_m_s, force_tolerance_N, direction, block_stiffness_N_m, block_damping_N_s_m, initial_position_m=dog_initial_position_m)`. 잠김 표시는 주지 않는다 (SI3 = SI4).
- cone → `ConeClutch(; shift_linkage=:conserving, outer_diameter_m, inner_diameter_m, cone_half_angle_rad, static_coefficient, kinetic_coefficient, threshold_force_N, initial_state=(initial_state이 :cone_locked 또는 :locked이면 :locked, 그 밖 :unlocked), back_stop, ring_hub_gap_m=cone_ring_hub_gap_m, stop_stiffness_N_m=cone_…, stop_damping_N_s_m=cone_…, linkage_viscous_N_s_m=0, direction, initial_position_m=cone_initial_position_m)`.
- detent → `TranslationalDetent(; parameterization=:tlu, relative_positions_m=(가운데 뺀 12점 비율) .* (notch_width_m / 2), forces_N=(가운데 뺀 12점 비율) .* peak_force_N, interpolation=:linear, viscous_N_s_m=detent_viscous_N_s_m, friction_ratio, threshold_velocity_m_s, initial_position_m=dog_initial_position_m − cone_initial_position_m)`.
  - detent R = S (슬리브), C = sc (cone 링). 상대 위치는 R − C다.

검사 (하위 부품을 만들기 전, `if … throw(ArgumentError(…)) end`):

- `dog_model`이 세 값 중 하나. 아니면 "dog_model must be :clutch, :backlash or :dynamicmodal".
- `initial_state`가 세 값 중 하나. 아니면 "initial_state must be :unlocked, :cone_locked or :locked".
- 유한 값: 모든 실수 키워드 (`engagement_speed_rad_s`는 Inf 허용, NaN 오류).
- Simscape `assert`: `dog_linkage_viscous_N_s_m >= 0`, `dog_ring_hub_gap_m > cone_ring_hub_gap_m`, `cone_ring_hub_gap_m > 0`, 네 멈춤 강성·감쇠 > 0. dog 모델과 상관없이 검사한다 (Simscape와 같다).
- detent: `peak_force_N > 0`, `notch_width_m > 0` (037 peak 방식과 같은 문장: "peak must be positive", "notch width must be positive").
- 나머지는 하위 부품 생성자가 검사한다 (오류 문장 그대로).

### 3. Double-Sided Synchronizer (같은 파일)

`DoubleSidedSynchronizer <: CompositeComponent`. 필드: `dog_a`, `cone_a`, `dog_b`, `cone_b`, `detent`. 내보낸다.

- 포트: HA (1, 회전), R (2, 회전), HB (3, 회전), S (4, 직선).
- `composite_parts`: ("dog_a", dog_a, (1, 2, 4)), ("cone_a", cone_a, (2, 1, "sc")), ("dog_b", dog_b, (3, 2, 4)), ("cone_b", cone_b, (2, 3, "sc")), ("detent", detent, (4, "sc")).
  - 출력 순서: [dog A X (X1), cone A X (X2), dog B X, cone B X].
- 키워드: Synchronizer와 같고 아래만 다르다.
  - `direction`, `back_stop`, `initial_angle_rad`가 없다. 대신 `initial_angle_a_rad=0`, `initial_angle_b_rad=0` (backlash dog A, B).
  - `initial_state=:unlocked` (`:locked_a`, `:cone_locked_a`, `:unlocked`, `:cone_locked_b`, `:locked_b`).
- 하위 부품: Synchronizer와 같은 규칙에 아래를 바꾼다.
  - A는 `direction=:negative`, B는 `:positive`. 네 부품 모두 `back_stop=false`.
  - clutch·backlash dog의 `linkage_viscous_N_s_m = dog_linkage_viscous_N_s_m / 2`.
  - clutch dog A `initial_engaged = (initial_state == :locked_a)`, dog B `= (:locked_b)`.
  - cone A 잠김 = `initial_state`이 `:locked_a` 또는 `:cone_locked_a`, cone B 잠김 = `:cone_locked_b` 또는 `:locked_b`.
  - dog A, B는 `dog_initial_position_m`, cone A, B는 `cone_initial_position_m`, detent는 그 차이를 쓴다.
- 검사: Synchronizer와 같다 (`initial_state` 문장은 다섯 값).

### 4. CLI (`network_case.jl`)

- `NETWORK_COMPONENT_TYPES`에 `synchronizer=(Synchronizer, (...))`, `double_sided_synchronizer=(DoubleSidedSynchronizer, (...))`를 더한다.
- 키 (Simscape 이름 → 키워드):

| 키 | 키워드 |
|---|---|
| `d_o`, `d_i`, `theta` | `outer_diameter_m`, `inner_diameter_m`, `cone_half_angle_rad` |
| `mu_static`, `mu_coulomb`, `force_min` | `static_coefficient`, `kinetic_coefficient`, `threshold_force_N` |
| `model` | `dog_model` (표 `SYNCHRONIZER_DOG_MODELS`: `clutch`, `backlash`, `dynamicmodal`) |
| `radius`, `max_torque`, `w_threshold`, `n_teeth` | `mean_radius_m`, `max_torque_N_m`, `engagement_threshold_rad_s`, `tooth_count` |
| `clutch_backlash`, `clutch_stiffness`, `clutch_damping`, `fric_coeff` | `backlash_rad`, `stiffness_N_m_rad`, `damping_N_m_s_rad`, `tooth_friction_coefficient` |
| `engaged_fric_transl`, `disengaged_fric_transl`, `v_tol`, `f_tol` | `engaged_viscous_N_s_m`, `disengaged_viscous_N_s_m`, `velocity_tolerance_m_s`, `force_tolerance_N` |
| `engagement_block_stiffness`, `engagement_block_damping` | `block_stiffness_N_m`, `block_damping_N_s_m` |
| `peak_force`, `width`, `detent_visc_fric_transl`, `friction_ratio`, `v_thr` | `peak_force_N`, `notch_width_m`, `detent_viscous_N_s_m`, `friction_ratio`, `threshold_velocity_m_s` |
| `engagement_speed`, `dog_clutch_ring_hub_gap`, `engagement_overlap`, `tooth_height`, `cone_clutch_ring_hub_gap` | `engagement_speed_rad_s`, `dog_ring_hub_gap_m`, `engagement_overlap_m`, `tooth_height_m`, `cone_ring_hub_gap_m` |
| `dog_clutch_transl_stiffness`, `cone_clutch_transl_stiffness`, `dog_clutch_transl_damping`, `cone_clutch_transl_damping`, `dog_clutch_visc_fric_transl` | `dog_stop_stiffness_N_m`, `cone_stop_stiffness_N_m`, `dog_stop_damping_N_s_m`, `cone_stop_damping_N_s_m`, `dog_linkage_viscous_N_s_m` |
| `initial_state_locked` | `initial_state` (표 `SYNCHRONIZER_INITIAL_STATES`: `unlocked`, `coneLocked` → `:cone_locked`, `locked`. Double-Sided는 `DOUBLE_SYNCHRONIZER_INITIAL_STATES`: `lockedA` → `:locked_a`, `coneLockedA` → `:cone_locked_a`, `unlocked`, `coneLockedB` → `:cone_locked_b`, `lockedB` → `:locked_b`) |
| `dog_clutch_init_pos`, `cone_clutch_init_pos` | `dog_initial_position_m`, `cone_initial_position_m` |
| Synchronizer만: `direction`, `back_stop`, `init_rel_angle` | `direction` (기존 `Symbol(value)` 분기), `back_stop`, `initial_angle_rad` |
| Double-Sided만: `init_rel_angle_A`, `init_rel_angle_B` | `initial_angle_a_rad`, `initial_angle_b_rad` |

- `model`과 `initial_state_locked`는 위 표로 바꾼다. 기존 일반 분기 (`key === :model`은 Hard Stop 표, `:initial_state`는 `Symbol(value)`)보다 먼저 처리한다. 모르는 값은 `case_entry` 오류 ("unknown Synchronizer model rigid; available: clutch, backlash, dynamicmodal", "unknown Synchronizer initial state …; available: …").
- 마디: Synchronizer 3개 (`["h", "r", "s"]`), Double-Sided 4개 (`["ha", "r", "hb", "s"]`). `physical_network_from_params`는 바꾸지 않는다 (합성 부품의 `add_component!`로 디스패치된다).
- 열 포트 키 (`friction_model`, `thermal_mass`, `T_init` 등)와 `w_tol`은 받지 않는다 (알 수 없는 키 오류).

### 5. 예제 `examples/system/synchronizer.toml`

모델 **SY1** (fixture와 같은 부품, 같은 순서, 같은 이름, `sync`는 `type = "synchronizer"`, `model = "clutch"`). method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 3, n_steps = 100. 예제를 모두 도는 기존 검사 셋을 확인한다: `bench_system_speed.jl` 이름 목록에 `synchronizer`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.

### 6. 공용 파일 `benchmarks/synchronizer_fixtures.jl`

모듈 `SynchronizerFixtures`. 041 `friction_dog_clutch_fixtures.jl`과 같은 구조.

- `build_synchronizer_system(name; linear_solver=:auto, assembly=:composite)`: SY1~SY6, DS1~DS3. `assembly=:hand`이면 같은 모델을 하위 부품과 안쪽 마디 "sync/sc"로 손 조립한다 (하위 부품 이름 "sync/dog" 등, 순서와 마디가 합성 부품과 같다).
- 출력 행 (Synchronizer [1, 3, 5, 6], Double-Sided [1, 3, 5, 7, 8]), 끝 시각 3 s, 기준·Simscape CSV 읽기, 상대 오차 (출력마다 max|차| / max|기준|의 최대).
- 처음 상태 시험 모델 `build_initial_state_system(name)`: SI1, SI3, SI4 (Synchronizer), DY1, DY2, DY4, DY5 (Double-Sided). `init_nuri.jl`의 SI·DY 모델과 같다 (부품 `sync` 자리만 합성 부품).

### 7. 속도 측정

- `benchmarks/compare/synchronizer_work_precision.jl`: 문제 SY1~SY6, DS1~DS3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. 자동 절대 허용치는 끈다. `friction_dog_clutch_work_precision.jl`과 같은 구조. CSV 줄 수는 9 × 67 + 1 = 604.
- `alternating_timing.jl`의 `MEASUREMENTS`에 `"synchronizer"`: Nuri 스크립트 위 파일, MATLAB 함수 `simscape_synchronizer_timing`, 쌍 셋 (dopri5/ode45, bdf/ode15s, ndf/ode15s), 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

### 8. 데이터 파일 (검수 에이전트가 미리 넣었다)

`synchronizer_reference_<9개>.csv`, `simscape_synchronizer_<9개>.csv`. 처음 상태 시험 CSV `synchronizer_init_<SI1, SI3, SI4, DY1, DY2, DY4, DY5>.csv` (머리글 한 줄, 열 t_s와 출력, 기록 3001개, Simscape ode15s RelTol 1e-10, 유효 숫자 15개).

## 단위 테스트 (`packages/NuriNetwork/test/synchronizer.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다.

1. 합성 부품 펼침:
   - `Synchronizer()`를 "sync"로 더하면 하위 이름 "sync/dog", "sync/cone", "sync/detent"가 이 순서로 생기고, 안쪽 마디 "sync/sc"가 하나 생긴다. 돌려준 번호가 그 세 부품의 번호다.
   - 하위 부품 타입: `dog_model`마다 `FrictionDogClutch{:conserving}`, `BacklashDogClutch{:conserving}`, `ModalDogClutch`. cone은 `ConeClutch{:conserving}`.
   - `DoubleSidedSynchronizer()`: "sync/dog_a", "sync/cone_a", "sync/dog_b", "sync/cone_b", "sync/detent".
2. 원자성: 아래마다 오류가 나고 회로망의 부품 수, 마디 수, 이름이 바뀌지 않는다.
   - 마디 수 2개 (Synchronizer).
   - 분야가 틀린 마디 (S 자리에 회전 마디).
   - 이미 있는 이름 "sync/cone" (먼저 다른 부품을 그 이름으로 더함).
   - 이미 있는 마디 "sync/sc".
3. 하위 부품 매개변수:
   - 기본 Synchronizer의 detent 표가 peak 방식 detent (`TranslationalDetent(; peak_force_N=500, notch_width_m=0.003)`)와 같은 힘을 준다. 상대 위치 −2 mm ~ 2 mm의 41점 (0.1 mm 간격)에서 힘 차이 ≤ 1e-12 N.
     - 힘은 테스트 도우미로 계산한다: `interval = clamp(searchsortedlast(table.positions, x), 0, length(table.positions))`로 구간을 찾고 `NuriNetwork.detent_interval_value(table, x, interval)`를 부른다 (구간 0과 매듭 수는 끝 값).
     - `kinetic` 필드 (friction_ratio × 기준 힘)가 `==`로 같다.
   - Double-Sided clutch dog A, B의 연결 점성 50, direction −1, +1, back_stop 없음. dynamicmodal의 engaged 점성 100 (반이 아님).
   - 처음 상태: Synchronizer `:locked` (clutch)이면 dog 잠김 표시와 cone 잠김, `:cone_locked`이면 cone만. backlash와 dynamicmodal은 `:locked`여도 dog 처음 모드가 위치로만 정해진다 (`:cone_locked`와 같은 처음 모드).
4. 검사 오류: `dog_model=:rigid`, `initial_state=:open`, dog gap = cone gap, cone gap 0, 네 멈춤 강성·감쇠 각각 0, dog 연결 점성 −1, peak 0, width 0, NaN 하나 (`peak_force_N=NaN`). 오류가 아닌 것: `engagement_speed_rad_s=Inf`.
   - Double-Sided: `initial_state=:locked_a`와 cone X0 0 (cone 잠김 위치 오류, `ConeClutch` 문장), `dog_initial_position_m=0.004` (dog 뒤 멈춤 오류, dog A dir X0 < 0).
5. 손 조립과 같음: SY1~SY6, DS1~DS3을 합성 부품과 손 조립 (`assembly=:hand`)으로 DOPRI5 rtol 1e-8 (atol 1e-11)과 NDF rtol 1e-8로 풀면 시각, 출력, 사건 목록이 `==`로 같다.
6. SY1~SY6, DS1~DS3 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 = 위 표의 DOPRI5 값.
7. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): 9개 모델 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음.
8. CLI: 예제 (SY1)가 fixture SY1 (DOPRI5 rtol 1e-8, atol 1e-11)과 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (SY3 dynamicmodal과 DS2 backlash, 사례 글. `initial_state_locked = "coneLocked"`로 SY6). `model = "rigid"`는 오류 ("unknown Synchronizer model rigid; available: clutch, backlash, dynamicmodal"). `initial_state_locked = "lockedA"` (Synchronizer)는 오류. `friction_model` 키는 오류.

## 벤치마크 (`benchmarks/bench_synchronizer.jl`, `run.jl`이 자동으로 찾는다)

줄 `SYNCHRONIZER <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`. 처음 상태 줄 `SYNCHRONIZER_INIT <이름> <방법> simscape=<상대 차이> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 9개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 아래 표 |
| B3 사건 수 | rtol 1e-10. SY1, SY2, SY5, DS1, DS2, DS3은 세 방법이 위 표의 값과 같다. SY3, SY4, SY6은 DOPRI5만 위 표의 값과 같다 (아래 설명) |
| B4 처음 상태 | SI1, SI3, SI4, DY1, DY2, DY4, DY5 × DOPRI5, BDF (rtol 1e-10, atol 1e-13, `n_steps` 3000). Simscape CSV와 상대 차이 ≤ 아래 표 |

B3 설명 (검수 에이전트 확인, `prototypes/046-synchronizer/event_diff.jl`, `event_diff2.jl`):

- SY3: 2.0068 s 뒤 cone 링이 뒤 멈춤 경계 (x ≈ 0)에 힘 없이 쉰다 (Simscape 끝 값 X2 = 6e-13 m). BDF·NDF는 위치 오차가 045 띠 ε (3e-15 m)보다 커서 0.13~0.16 s마다 떠남·닿음 사건 쌍을 낸다. 접촉 힘이 0이라 결과는 같다 (B1 BDF 2.3e-10). 045 문제 기록 2.3.
- SY4 BDF, SY6 BDF: DOPRI5에 없는 사건이 하나씩 더 있다 (cone 감시 함수 3, dog 감시 함수 5). 결과는 B1 한계 안이다.

B1 설명: DS1 DOPRI5 rtol 1e-6 (2.6e-3)은 cone A 위치 X2만 크다 (1.52~3 s, 약 9 µm). 링이 detent 마찰 (tanh) 띠 안에서 멈추는 위치가 경로에 민감하다. rtol 1e-8이면 2.6e-7로 줄어든다.

B1 한계 (손 조립 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SY1 | 6e-5, 8e-8, 4e-10 | 4e-5, 7e-7, 2e-8 | 3e-5, 7e-7, 9e-9 |
| SY2 | 7e-4, 2e-6, 4e-9 | 3e-4, 9e-6, 5e-8 | 6e-4, 9e-6, 3e-7 |
| SY3 | 5e-6, 7e-8, 5e-10 | 5e-6, 8e-8, 7e-10 | 4e-6, 6e-8, 2e-9 |
| SY4 | 7e-6, 4e-7, 8e-10 | 3e-5, 4e-7, 3e-9 | 2e-5, 3e-7, 4e-9 |
| SY5 | 4e-7, 3e-7, 8e-9 | 4e-6, 7e-8, 8e-10 | 4e-6, 5e-8, 9e-10 |
| SY6 | 6e-5, 5e-8, 3e-10 | 5e-5, 4e-7, 8e-9 | 4e-5, 3e-7, 4e-9 |
| DS1 | 8e-3, 8e-7, 4e-9 | 9e-5, 2e-6, 2e-8 | 8e-5, 7e-7, 4e-8 |
| DS2 | 2e-5, 3e-7, 7e-10 | 3e-5, 8e-7, 2e-8 | 3e-5, 4e-7, 7e-8 |
| DS3 | 3e-4, 7e-8, 7e-10 | 4e-5, 7e-7, 1e-8 | 3e-5, 4e-7, 8e-9 |

손 조립 측정 (`measure_reference.jl`, 자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| SY1 | 1.84e-05, 2.53e-08, 1.02e-10 | 1.18e-05, 2.20e-07, 3.42e-09 | 8.66e-06, 2.09e-07, 2.89e-09 |
| SY2 | 2.15e-04, 3.82e-07, 1.23e-09 | 8.81e-05, 2.81e-06, 1.42e-08 | 1.74e-04, 2.83e-06, 9.55e-08 |
| SY3 | 1.57e-06, 2.03e-08, 1.57e-10 | 1.65e-06, 2.40e-08, 2.31e-10 | 1.24e-06, 1.94e-08, 6.09e-10 |
| SY4 | 2.24e-06, 1.29e-07, 2.40e-10 | 7.86e-06, 1.06e-07, 9.44e-10 | 4.21e-06, 9.33e-08, 1.01e-09 |
| SY5 | 1.08e-07, 7.24e-08, 2.48e-09 | 1.25e-06, 2.02e-08, 2.46e-10 | 1.09e-06, 1.47e-08, 2.79e-10 |
| SY6 | 1.95e-05, 1.42e-08, 1.00e-10 | 1.49e-05, 1.25e-07, 2.66e-09 | 1.11e-05, 9.23e-08, 1.19e-09 |
| DS1 | 2.60e-03, 2.64e-07, 1.30e-09 | 2.99e-05, 3.46e-07, 3.64e-09 | 2.58e-05, 2.13e-07, 1.08e-08 |
| DS2 | 4.44e-06, 9.12e-08, 2.16e-10 | 6.67e-06, 2.55e-07, 5.54e-09 | 8.16e-06, 1.23e-07, 2.23e-08 |
| DS3 | 6.69e-05, 2.26e-08, 2.05e-10 | 1.05e-05, 2.01e-07, 3.13e-09 | 8.41e-06, 1.22e-07, 2.57e-09 |

B2 한계 (손 조립 rtol 1e-10 측정 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 모델 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| SY1 | 2e-7 | 3.62e-8, 3.27e-8, 3.33e-8 |
| SY2 | 3e-6 | 7.94e-7, 8.10e-7, 7.00e-7 |
| SY3 | 2e-9 | 4.98e-10, 4.56e-10, 4.55e-10 |
| SY4 | 5e-9 | 1.21e-9, 1.54e-9, 9.35e-10 |
| SY5 | 8e-9 | 2.49e-9, 4.23e-10, 4.20e-10 |
| SY6 | 2e-8 | 5.80e-9, 3.21e-9, 4.85e-9 |
| DS1 | 2e-7 | 3.42e-8, 3.12e-8, 3.17e-8 |
| DS2 | 8e-8 | 1.33e-8, 1.03e-8, 2.57e-8 |
| DS3 | 1e-7 | 3.17e-8, 2.88e-8, 2.93e-8 |

B4 처음 상태 시험 (`init_probe.m`, Simscape ode15s RelTol 1e-10, AbsTol 1e-12, 0~3 s, 기록 3001개). 시험 모델은 `init_nuri.jl`과 같다:

- SI*: Synchronizer 시험 모델 (위 공통 구성)에서 ω_H0 = ω_R0 = 10, cone X0 3.2 mm, 처음 상태 locked (SI4는 cone_locked), F = 계단 −780 N (0.5 s). SI1 backlash dog X0 15 mm, SI3과 SI4 dynamicmodal dog X0 14 mm.
- DY*: Double-Sided 시험 모델 (위 공통 구성, `ms` 없음)에서 ω 세 개 모두 10, dog X0 0, F = 계단 +300 N (0.5 s). DY1 locked_a, DY2 cone_locked_a (cone X0 −3.5 mm), DY4 cone_locked_b, DY5 locked_b (cone X0 +3.5 mm).
- 출력은 SY·DS와 같은 행이다.

| 이름 | 한계 | 사건 (DOPRI5, BDF) | 측정 (DOPRI5, BDF) |
|---|---|---|---|
| SI1 | 5e-8 | 43, 43 | 1.42e-8, 6.62e-9 |
| SI3 | 3e-9 | 15, 16 | 6.60e-10, 7.38e-10 |
| SI4 | 3e-9 | 15, 16 | 6.60e-10, 7.38e-10 |
| DY1 | 2e-8 | 12, 12 | 3.63e-9, 5.59e-9 |
| DY2 | 2e-8 | 12, 12 | 3.63e-9, 5.59e-9 |
| DY4 | 2e-8 | 27, 27 | 3.93e-9, 3.30e-9 |
| DY5 | 2e-8 | 27, 27 | 3.93e-9, 3.30e-9 |

B4는 사건 수도 위 표와 같아야 한다. SI3 = SI4, DY1 = DY2, DY4 = DY5는 출력이 `==`로 같다 (잠김 표시가 효과 없음).

## 시험 속도 판정 (검수 에이전트, 2026-12-03, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 손 조립 시제품 (`nuri_wp.jl`, 자동 절대 허용치 꺼짐), MATLAB은 `simscape_synchronizer_timing.m`이다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| SY1 | 0.12 / 0.21 | 0.26 / 0.28 | 0.25 / 0.27 |
| SY2 | 0.098 / 0.19 | 0.26 / **0.89** | 0.25 / 0.33 |
| SY3 | 0.019 / 0.12 | 0.30 / 0.39 | 0.29 / 0.41 |
| SY4 | 0.12 / 0.20 | 0.28 / 0.33 | 0.26 / 0.33 |
| SY5 | 0.085 / 0.15 | 0.19 / 0.20 | 0.18 / 0.37 |
| SY6 | 0.16 / 0.25 | 0.29 / 0.43 | 0.26 / 0.41 |
| DS1 | 0.12 / 0.16 | 0.33 / 0.38 | 0.30 / 0.38 |
| DS2 | 0.060 / 0.13 | 0.31 / **0.81** | 0.28 / **1.28** |
| DS3 | 0.042 / 0.12 | 0.35 / 0.47 | 0.38 / 0.47 |

판정: 불합격 (DS2 ndf/ode15s의 한 점 1.28, Simscape rtol 3.2e-11, scd 8.38).

원인 (검수 에이전트 확인, `prototypes/046-synchronizer/ds2_floor.jl`, `ref14.jl`):

- 기준해는 충분히 정확하다: DOPRI5 rtol 1e-14와 1e-13의 차이가 DS2 2.7e-11, SY2 2.5e-12다.
- backlash 모델 (SY2, DS2)에서만 BDF·NDF 오차가 rtol 1e-11 아래로 줄지 않는다. SY2 BDF X1 (1.14 s): rtol 1e-11 4.8e-10, 1e-12 9.5e-9. DS2 BDF ω_R: 1e-11 1.6e-9, 1e-12 6.6e-9. DOPRI5는 계속 줄어든다 (SY2 1e-12 5.7e-12).
- clutch 모델 (SY1, DS1)은 BDF·NDF도 rtol 1e-12까지 줄어든다. 합성 부품과 상관없는 결함이다 (BDF와 `BacklashDogClutch`).
- 검수 에이전트가 따로 조사하고 고친다 (다음 작업). 이 작업의 판정은 그 뒤에 한다. 구현은 시제품보다 느려지면 안 된다 (`add_component!` 펼침 뒤의 회로망은 손 조립과 같다).
- 시험 측정 최대가 0.7을 넘으므로 검수의 번갈아 측정은 10회차다 (docs/timing-method.md). 고친 뒤 최대가 0.7 이하이면 3회차다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B4 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `synchronizer_work_precision.jl`이 CSV를 쓴다 (604줄). 속도 판정은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 열 포트 (`friction_model` 3, 4: 온도 표, 열 질량)와 속도 표 마찰 (`friction_model` 2): 하지 않는다 (032~041과 같다).
- Cone Clutch `w_tol`: Nuri `ConeClutch`에 없다 (034).
- Modal Dog Clutch 링이 앞 멈춤 경계 (X0 = gap + h)에서 정확히 시작하는 경우 (SI2: dog X0 15 mm). Simscape와 출력이 0.16 다르다. 040 Modal Dog Clutch 자체의 경계 사례다 (14 mm이면 6.5e-10). 다른 작업에서 다룬다.
- 다른 합성 블록 (변속기 등): 이 작업의 합성 부품 방법을 쓸 수 있지만 더하지 않는다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 합성 부품을 회로망에 펼친다 (새 `Component`가 아님) | Simscape도 하위 부품의 연결이다. 모드, 감시 함수, 충격량 되맞춤, 겹친 잠김을 하위 부품과 044 회로망 규칙이 그대로 다룬다. 손 조립이 Simscape와 1e-7 안에서 맞는다 | 044 (손 조립에서 찾은 결함을 회로망에서 고침) |
| 펼치기 전에 모두 검사 | 오류가 난 합성 부품의 일부가 회로망에 남지 않게 한다 | 기존 `add_component!` |
| 포트 순서 (H, R, S), (HA, R, HB, S) | 038~041 Dog Clutch가 회전 포트를 먼저 둔다 | 038 |
| detent를 중심 매듭 없는 `:tlu` 12점으로 | 같은 힘 곡선이고 중심 매듭에 선 detent의 D3 결함 (SY4 0.39)을 피한다. 홀로 쓰는 peak 방식 detent의 결함은 남는다 | 044 문제 0.10 |
| backlash·dynamicmodal dog에 잠김 표시를 주지 않는다 | Simscape 시험: SI1은 표시 없이 맞고, SI3 = SI4 (표시 효과 없음). 두 Nuri 부품에는 잠김 표시 키워드가 없다 (결합은 위치로 정해진다) | 이 작업 |
| Double-Sided 처음 상태를 막지 않는다 | Simscape도 컴파일 검사로만 막는다. dog X0 0, cone X0 ±3.5 mm로 네 상태가 풀리고 Nuri 하위 부품 검사가 같은 경우를 거부한다 | 이 작업 |
| 기준해가 Nuri 손 조립 | 하위 부품 셋은 각자 BigFloat 기준해로 검증됐다 (034, 037~041). 합성의 독립 검사는 Simscape B2다 | 041 |
| B1, B2, B4 한계는 측정의 3배 | 023~041과 같은 규칙 | 041 |
