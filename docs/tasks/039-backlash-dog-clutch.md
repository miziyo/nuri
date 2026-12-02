# 039 — Simscape Driveline Dog Clutch (Dynamic with backlash)와 Detent 회전 수 고침

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/037-detents.md`(Detent 구간 모드), `docs/tasks/038-dog-clutch.md`(Dog Clutch Two-mode, 형식), `docs/tasks/034-cone-clutch.md`(conserving 변속 연결의 포트, 상태, 멈춤 힘)를 읽는다. 참고: `prototypes/039-dog-clutch-models/notes.md`(검은 상자 시험 결과), `prototypes/039-dog-clutch-models/bl_guarded.jl`(감시 함수가 있는 시제품 부품 `DogBacklashG`, 법칙은 `bl_prototype.jl`의 `DogBacklashP`), `prototypes/039-dog-clutch-models/bl_models.jl`(시험 모델 `build_bk_system`), `prototypes/039-dog-clutch-models/reference.jl`(BigFloat 기준해), `prototypes/039-dog-clutch-models/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_backlash_dog_clutch.m`(Simscape 시험 모델 BK1~BK3), `benchmarks/matlab/simscape_backlash_dog_clutch_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`, `G`가 붙은 이름, 삼항 연산자, `@eval` 패치). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~038의 규칙은 그대로 둔다.

## 목표

1. Dog Clutch의 Dynamic with backlash 모델을 회로망 부품 `BacklashDogClutch`로 더한다. 변속 연결은 PS (위치 신호)와 conserving (직선 보존 포트) 둘이다 (Synchronizer가 conserving을 쓴다).
2. 037 Detent (회전)의 구간 위치 결함을 고친다: 모드에 회전 수를 저장한다.
3. 시험 모델 BK1~BK3를 독립 기준해와 Simscape에 비교하고, Simscape 검은 상자 시험 9개를 재현하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Dog Clutch "Dynamic with backlash" (R2026a `dog_clutch.sscp` 암호화, 문서 `sdl/ref/dogclutch.html`, 열 포트 없음)

법칙은 검은 상자 시험으로 정했다 (`notes.md`, 시험 K, L, M, N, P, C, D, E, Q, R, G). 기호:

- k = `stiffness_N_m_rad` (Simscape `clutch_stiffness`), c = `damping_N_m_s_rad` (`clutch_damping`), δ = `backlash_rad` (`clutch_backlash`), N = `tooth_count` (`n_teeth`), p = 2π/N [rad] (이빨 간격).
- gap = `ring_hub_gap_m`, h = `tooth_height_m`, ov = `engagement_overlap_m`.
- conserving만: R_m = `mean_radius_m` (`radius`), μ = `tooth_friction_coefficient` (`fric_coeff`), k_t = `stop_stiffness_N_m` (`transl_stiffness`), c_t = `stop_damping_N_s_m` (`transl_damping`), b = `linkage_viscous_N_s_m` (`visc_fric_transl`), ω_e = `engagement_speed_rad_s` (`engagement_velocity`), dir = +1 (`direction = :positive`) 또는 −1 (`:negative`), `back_stop`.
- v_th = 1e-3 m/s: 이빨 축 마찰의 문턱 속도. 매개변수가 아닌 고정값이다 (시험 D7, t = 0.3 s와 0.42 s에서 1.0e-3).

포트와 상태:

- PS (`shift_linkage = :ps`, 기본값): 포트 H (1번), R (2번), 회전. 입력 z [m] 하나 (변속 위치). 상태 φ [rad] 하나. 출력 X = z [m] (자르지 않음, 시험 L6, L7).
- conserving (`shift_linkage = :conserving`): 포트 H (1번), R (2번) 회전, S (3번) 직선 (한 포트, 땅 기준, ConeClutch{:conserving}과 같다). 입력 없음. 상태 φ [rad], X [m] 둘. 출력 X [m].
- 상태 식: φ′ = Δω = ω_H − ω_R (풀린 동안에도 적분한다, 시험 K5). conserving은 X′ = v_S. 처음 값 φ(0) = `initial_angle_rad` (`init_rel_angle`), X(0) = `initial_position_m` (`init_pos`, 부호 있는 값, 시험 E8).
- 결합 좌표 u [m]: PS는 u = z, conserving은 u = dir · X. u′ = dir · v_S.

토크 법칙 (H에서 R로 전달하는 흐름 T [N·m], 포트 1에 +T, 포트 2에 −T):

    결합 ⇔ u ≥ gap + ov  (풂 ⇔ u < gap + ov. 이력 없음, 속도 조건 없음. 시험 K4, L1~L3, E6, E7)
    감은 각 w = φ − n p, n = 이빨 번호 (모드에 저장, 아래 "모드")
    결합이고 w > δ/2:   T = k (w − δ/2) + c Δω
    결합이고 w < −δ/2:  T = k (w + δ/2) + c Δω
    그 밖:              T = 0   (데드존에서는 감쇠 항도 없다)

- 겹침 깊이에 비례하지 않는다 (시험 K4). PS는 결합 상한이 없다 (z > gap + h에서도 결합, 시험 L9).
- `max_torque`로 자르지 않는다 (시험 P1: 127336 N·m). Nuri에는 `max_torque`를 두지 않는다.
- T는 접촉 경계 w = ±δ/2에서 c Δω만큼 뛰고, 이음매 w = ±p/2 (다음 이빨)에서 ±k (p/2 − δ/2) + c Δω로 뛴다. 둘 다 모드 경계다.
- 토크를 자르지 않는다: 면을 떠나는 중에 c Δω 때문에 T가 부호를 바꿀 수 있다 (시험 L8, 1e-12로 확인).

conserving 축 힘 (u 방향 저항 F_u [N], 포트 S 흐름 = dir · F_u):

    F_u = b u′ + F_stop + F_tooth
    F_stop:  뒤 멈춤 (back_stop이고 u < 0):                         k_t u + c_t u′
             앞 멈춤 (u > gap + h):                                 k_t (u − gap − h) + c_t u′
             막힘 (gap < u < gap + ov이고 (|w| > δ/2 또는 |Δω| > ω_e)):  k_t (u − gap) + c_t u′
             그 밖 0
    F_tooth: 결합이고 |w| > δ/2:  μ |T| / R_m · tanh(4 u′ / v_th),  그 밖 0

- 멈춤 힘은 들어간 동안 자르지 않는다 (되튐에서 끌어당기는 힘도 있다). 질량 1 kg 링 시험 R1~R5에서 `max(0, ·)`와 "압축에서만 감쇠"는 1e-7~1e-3 틀리고, 자르지 않은 식은 1e-11로 맞는다 (`notes.md` 표).
- 막힘 멈춤: 이빨이 맞지 않거나 (|w| > δ/2) 속도 차가 크면 (|Δω| > ω_e) 링이 gap에서 막힌다 (시험 C3, C5, D2, D3, D5). 반쯤 들어간 링도 w가 데드존을 떠나면 gap으로 밀려난다 (시험 D6, D8).
- 음의 토크에서도 마찰 크기는 μ |T| / R_m이다 (시험 E5).
- ω_e = Inf (기본값, Simscape 기본값 inf)이면 속도 조건이 없다. PS에서 `engagement_velocity`는 효과가 없다 (시험 M1).

Simscape 검사 (시험 K6, P2~P11, Q1~Q14, E8~E9). 모든 값은 유한해야 한다 (ω_e는 Inf 허용, NaN 오류):

- 공통: k > 0, c > 0, δ > 0, δ < 2π/N, N은 1 이상의 정수 (N = 1 허용, 시험 P6), gap > 0, h > 0, ov > 0, ov < h.
- conserving만: R_m > 0, μ > 0, k_t > 0, c_t > 0, b ≥ 0, ω_e > 0, 0 ≤ dir · X(0) ≤ gap + h.
- PS는 conserving 매개변수를 저장하되 쓰지 않고 검사하지 않는다 (ConeClutch{:ps}와 같다. 시험 P8: PS에서 radius 0을 받는다).
- b = 0과 질량 없는 S 마디는 Simscape에서도 풀리지 않는다 (시험 Q6, 구조 문제). 검사하지 않는다.

### 모드와 감시 함수 (시제품 `bl_guarded.jl`)

모드는 정수 하나다. 다섯 부분을 묶는다.

    mode = zone + 5 (region − 1) + 15 (speed − 1) + 45 (sign − 1) + 90 n

- zone (구역, u의 위치): 1 뒤 멈춤 (u < 0), 2 물러남 [0, gap], 3 반쯤 (gap, gap + ov), 4 결합 [gap + ov, gap + h], 5 앞 멈춤 (u > gap + h). PS는 2 (풂, u < gap + ov)와 4 (결합, u ≥ gap + ov)만 쓴다.
- region (각 영역): 1 음의 면 (w < −δ/2), 2 데드존 (|w| ≤ δ/2), 3 양의 면 (w > δ/2). 이빨 n의 영역 경계는 φ = n p − p/2, n p − δ/2, n p + δ/2, n p + p/2다.
- speed (속도 띠): 1 느림 (|Δω| ≤ ω_e), 2 빠름 (Δω > ω_e), 3 빠름 (Δω < −ω_e).
- sign (토크 부호): 1 T ≥ 0, 2 T < 0. |T| = s T (s = +1 또는 −1)로 축 마찰을 모드 안에서 매끄럽게 쓴다.
- n (이빨 번호, 정수, 음수 가능): w = φ − n p. 디코드는 `fld`와 `mod`로 한다 (k = mode − 1, n = fld(k, 90), 나머지 mod(k, 90)에서 zone, region, speed, sign).

따라가는 곳 (그 밖에서는 기본값 region 2, n 0, speed 1, sign 1로 둔다. 같은 상태가 한 모드 번호를 갖게 한다):

| 부분 | PS | conserving |
|---|---|---|
| region, n | zone 4 | zone 3, 4, 5 |
| speed | 없음 | zone 3이고 ω_e 유한 |
| sign | 없음 | zone 4, 5이고 region ≠ 2 |

- 풀린 채 자유 회전하면 (PS zone 2, conserving zone 1, 2) 각 영역을 따라가지 않으므로 사건이 없다. 따라가면 회전마다 3N개 사건이 생긴다.

감시 함수 7개, 방향 모두 +1 (교차 상승):

1. 구역 아래 경계 − u (경계가 없으면 −1). conserving: zone 2의 아래 경계 0은 back_stop일 때만 있다. PS: zone 4의 아래 경계 gap + ov.
2. u − 구역 위 경계 (없으면 −1). PS: zone 2의 위 경계 gap + ov.
3. 영역 아래 경계 − φ, 4. φ − 영역 위 경계 (따라갈 때만, 그 밖 −1). 경계는 위 표의 φ 값 (n 포함)이다.
5, 6. 속도 띠 (따라갈 때만): 느림: g5 = Δω − ω_e, g6 = −Δω − ω_e. 빠름 (2): g5 = ω_e − Δω, g6 = −1. 빠름 (3): g5 = −1, g6 = ω_e + Δω. (038처럼 V 모양 함수 하나를 쓰지 않는다.)
7. 토크 부호 (따라갈 때만): sign 1이면 −T, sign 2이면 T.

`next_mode(component, mode, guard, view, point)` (5인자):

- 감시 1: conserving은 zone − 1, PS는 zone 2. 감시 2: conserving은 zone + 1, PS는 zone 4.
- 감시 3: region 1이면 (region 3, n − 1), 그 밖 region − 1. 감시 4: region 3이면 (region 1, n + 1), 그 밖 region + 1.
- 감시 5: speed 1이면 2, 그 밖 1. 감시 6: speed 1이면 3, 그 밖 1. 감시 7: sign을 바꾼다.
- 그다음 새 모드를 완성한다:
  - region, n: 새 zone에서 따라가지 않으면 (2, 0). 새로 따라가기 시작하면 그 점의 φ로 정한다: n = round(Int, φ / p), w = φ − n p, w > δ/2이면 3, w < −δ/2이면 1, 그 밖 2.
  - speed: 따라가지 않으면 1. 새로 따라가기 시작하면 그 점의 Δω로 정한다 (Δω > ω_e이면 2, Δω < −ω_e이면 3, 그 밖 1).
  - sign: 따라가지 않으면 1. 따라가고 감시가 7이 아니면 새 모드에서 그 점의 T로 정한다 (T > 0이면 1, T < 0이면 2, T = 0이면 Δω ≥ 0일 때 1, 그 밖 2). 감시 7이면 위의 바꾼 값을 쓴다.
- sign을 감시 7 밖에서도 다시 정하는 이유: 회로망은 사건 뒤 그 부품을 얼려 (`apply_event!`의 `work.frozen`) 같은 정리 회차에서 다시 보지 않는다. 이음매를 넘으면 T가 뛰어 부호가 바뀔 수 있다. 시제품 처음 판은 이것을 놓쳐 BK3에서 1.1e-4 틀렸다 (부호 사건 하나를 놓침).
- 처음 모드 (`initial_mode`)는 zone 2, region 2, speed 1, sign 1, n 0 (= 2)이다. 시작 모드 정리 (`start_mode!`)가 감시 함수로 나머지를 맞춘다 (예: X(0) = 8 mm이면 2 → 3 → 4).
- `velocity_reset`, `resets_while_settling`, `settled_mode`는 기본값을 쓴다 (충격량 되맞춤 없음).
- `is_linear`: PS true (모드마다 J 일정), conserving false (tanh).

이빨 번호를 모드에 넣는 이유 (`notes.md`): 037 방식 d = φ − p round((φ − m_r)/p)은 감시 함수가 영역 반대쪽 (가운데에서 p/2 떨어진 곳)에서 뛴다. 자유 회전 뒤 큰 걸음 하나가 그 뜀을 넘으면 걸음 끝의 감시 함수가 다시 음수라 접촉 사건을 놓치고, 뜀에서 엉뚱한 감시 함수가 불린다 (시제품 G3, DormandPrince에서 첫 접촉을 놓침). w = φ − n p는 모드 안에서 φ의 1차식이라 뛰지 않는다.

### Jacobian (`evaluate!`의 ∂F/∂z)

- 회전: `stamp_conductance!(J, view, 1, 2, ∂T/∂Δω)`, ∂T/∂Δω = c (면 접촉이고 결합), 그 밖 0.
- conserving 축 (S 마디 행, s = sign의 ±1, θ = tanh(4 u′/v_th)):
  - J[S, S] += b + (멈춤이 있으면 c_t) + (마찰이 있으면 μ s T / R_m · (4/v_th)(1 − θ²)). dir² = 1이다.
  - 마찰이 있으면 J[S, H] += dir μ s c / R_m · θ, J[S, R] −= 같은 값 (T가 Δω에 기대므로). 시제품 처음 판에는 이 항이 없었다 (검토 의견). 단위 테스트 1 (j)가 차분으로 확인한다.

### Detent 회전 수 고침 (037 결함, `detents.jl`)

- 결함: `detent_segment_position`의 d = φ − 2π round((φ − m_s)/2π)는 구간 가운데에서 π 떨어진 곳에서 뛴다. 노치 밖 구간은 거의 한 바퀴 (2π − W)라 마찰 없이 자유 회전하면 DormandPrince가 걸음을 크게 키우고, 걸음이 뜀을 넘으면 잘못된 감시 함수가 불려 구간이 거꾸로 간다. 시험 (관성 0.01, `RotationalDetent(; viscous_N_m_s_rad=0, friction_ratio=0)`, ω0 5 또는 50, 2 s): 고치기 전 DOPRI5 rtol 1e-4에서 노치 밖 각속도가 83 rad/s 틀린다 (보존계라 같아야 한다). 사건 수도 rtol마다 다르다.
- 고침: 회전 (`table.wrapped`) Detent의 모드 = s + S n (s 구간 1..S, S = 구간 수, n 회전 수 정수). 디코드는 s = mod(mode − 1, S) + 1, n = fld(mode − 1, S). d = φ − 2π n. 감시 함수 식은 그대로 (구간 s의 경계)다. `next_mode`: 감시 1이고 s = 1이면 (S, n − 1), 감시 2이고 s = S이면 (1, n + 1), 그 밖 s ∓ 1 (n 그대로). `initial_mode`: n = fld(φ0 + π, 2π), s = clamp(searchsortedlast(경계, φ0 − 2π n), 1, S). 직선 Detent (`wrapped` false)는 모드 = s 그대로다.
- `evaluate!`의 표 구간은 `table.intervals[s]`다 (mode가 아니다).
- 고친 시제품 (`@eval` 패치, 측정): 자유 회전 시험에서 DOPRI5와 BDF의 rtol 1e-4~1e-10 사건 수가 모두 같고 (ω0 5: 21개, ω0 50: 217개), rtol 1e-12 결과와 각속도 차이가 DOPRI5 1.3e-6 이하, BDF 1.4e-3 이하다. 기존 `DETENT` 벤치마크 27줄은 고친 뒤에도 문자까지 같다 (확인함).

### 시험 모델 (`bl_models.jl`, `simscape_backlash_dog_clutch.m`, 2026-12-02, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

공통: 클러치 매개변수는 따로 적지 않으면 기본값이다 (δ 10°, N 6, gap 3 mm, h 10 mm, ov 3 mm, k_t 1e6, c_t 1e3, b 100, back_stop 켬). 토크 센서 `ts`는 관성 H 마디 a와 클러치 H 마디 h 사이에 있다 (`TorqueSensor()`, a − h).

| 모델 | 구성 (시제품 `build_bk_system`과 같다. 부품 순서도 같다) | 시간 | 사건 (Nuri, 블록 사건 포함) | Simscape 대 기준해 |
|---|---|---|---|---|
| BK1 | PS. 센서 `sh` (a), `sr` (b), 관성 `jh` 0.02 (a, 10 rad/s), 관성 `jr` 0.05 (b), 감쇠 `dr` 0.2 (b − 기준), 토크 원천 `th` (a, 입력 1 = 1 N·m), `ts`, 클러치 `dog` (h − b, k 200, c 0.5, 입력 2 = z). z = Ramp 넷의 합 (기울기 0.02, −0.02, −0.02, 0.02, 시작 0, 0.6, 2.0, 2.6 s) | 3 s | 20 (결합 0.3 s, 풂 2.3 s, 영역 15, 램프 꺾임 3) | 9.1e-8 |
| BK2 | conserving. `sh`, `sr`, `jh` 0.05 (a, 20 rad/s), `jr` 0.1 (b), 감쇠 `dh` 0.05 (a − 기준), `dr` 0.1 (b − 기준), `dc` 0.2 (a − b), `th` (입력 1 = 2 N·m), `ts`, `dog` (h − b − s, k 100, c 1, ω_e 6.5 rad/s), 질량 `m` 1 kg (s), 힘 원천 `fs` (s − 기준, 입력 2 = Step(0.1, 0, 30) + Step(3.0, 0, −60), 영점 교차 켬) | 4 s | 26 (링 막힘 0.118 s, 느림 0.414 s, 결합 0.570 s, 앞 멈춤 0.597 s, 부호, 풂과 뒤 멈춤 3.00~3.05 s, 계단 2) | 8.7e-9 |
| BK3 | conserving, direction negative, X(0) = −8 mm (처음 결합). `sh`, `sr`, `jh` 0.01 (a, 0), `jr` 0.02 (b), `dr` 0.5 (b − 기준), `th` (입력 1 = `SineWave(; amplitude=80, angular_frequency_rad_s=4π)`), `ts`, `dog` (h − b − s, k 100, c 1, μ 0.01, R_m 0.1 m), `m` 2 kg (s), `fs` (입력 2 = −20 N) | 1 s | 157 (이빨 건너뜀 이음매 142, 앞 멈춤, 부호) | 5.5e-8 |

- 출력: [ω_H, ω_R, T, X] (회로망 출력 1, 3, 5, 6행: 센서 sh의 각속도, 센서 sr의 각속도, 토크 센서, 클러치 X). 기록 101개.
- BK1은 접촉 감쇠·결합·풂, BK2는 링 막힘 (속도, 이빨 정렬), 반쯤 들어감, 결합, 앞·뒤 멈춤과 되튐, 이빨 축 마찰, BK3은 이음매 건너뜀 (토크 뜀), 음의 방향, 처음 결합, 토크 부호 바뀜을 시험한다.
- 기준해 (`reference.jl`): 손 미분식, 감시 함수 이분법 120회, 걸음 시작의 모드 정리, 계단 시각 나누기 (계단 함수는 걸음 가운데 시각으로 구간을 고른다). 128비트 BigFloat 고정 간격 RK4, 기록 간격당 BK1 1600, BK2 16000, BK3 2000걸음과 그 2배, 4배의 두 단계 외삽 (두 단계 차이 BK1 9.3e-18, BK2 2.1e-13 (X), 1.8e-15 (ω), BK3 3.2e-13 (X), 5.6e-21 (T)). 사건 수는 세 간격에서 같다 (BK1 17, BK2 24, BK3 168. 정리에서 바꾼 부호도 센다).
- Simscape 차이의 대부분은 Simscape 쪽이다: DOPRI5 rtol 1e-10의 기준해 오차가 BK1 1.6e-9, BK2 4.1e-11, BK3 3.5e-10인데 Simscape는 9.1e-8, 8.7e-9, 5.5e-8이다.
- 파일: `benchmarks/data/backlash_dog_clutch_reference_<BK1, BK2, BK3>.csv`, `benchmarks/data/simscape_backlash_dog_clutch_<BK1, BK2, BK3>.csv` (열 t_s, w_h, w_r, torque, x).

### 검은 상자 시험 재현 (B4, `backlash_probe_<이름>.csv`, Simscape ode15s RelTol 1e-10, AbsTol 1e-12, 4001 기록 중 4번째마다 1001개)

시험 모델 (시제품 `probe_system`, `rattle_system`):

- PS 시험: 각속도 원천 `src` (n − 기준, 입력 1 = ω 상수), 토크 센서 `ts` (n − h), 클러치 `dog` (h − 기준, PS, k 100, c 1, 입력 2 = z). 출력 1행 T, 2행 X.
- conserving 시험: `src` (n − 기준, 입력 1 = ω), `ts` (n − h), `dog` (h − 기준 − s, conserving, k 100, c 1), 힘 원천 `fs` (s − 기준, 입력 2 = F 상수), 직선 스프링 `ks` (s − 기준, 있을 때), 직선 운동 센서 `ms` (s − 기준), 질량 `m` (s, 있을 때). 출력 1행 T, 2행 X.
- 덜컹거림 G1: 관성 `jh` 0.01 (a, 80 rad/s), `ts` (a − h), `dog` (h − b, PS, k 100, c 0.1, 입력 1 = z 0.012), 관성 `jr` 0.01 (b). 출력 1행 T, 2행 X.
- z 신호: 상수는 `Constant`, 램프는 `Ramp(; slope, start_time_s=0)`, 삼각형은 Ramp(v, 0) − Ramp(2v, 10) (`Sum([1.0, -1.0])`).

| 이름 | 연결 | 입력과 매개변수 | 시간 | 시험하는 것 |
|---|---|---|---|---|
| K1 | PS | z 0.012, ω 0.1 | 8 s | 토크 법칙, 데드존, 이음매 |
| L3 | PS | z 삼각형 (0.001 m/s, 10 s에 꺾임), ω 0.02 | 20 s | 결합 6 s, 풂 14 s |
| L8 | PS | z 램프 0.002 m/s, ω 0.2 | 5 s | 결합 순간 면 접촉 (−35.79), 이음매 |
| D7 | conserving | F 8, ω 0.5, 스프링 1000 N/m | 0.5 s | 막힘 뒤 결합, 이빨 축 마찰 |
| D8 | conserving | F 6.5, ω 0.5, 스프링 1000 N/m | 0.5 s | 반쯤 들어간 링을 gap으로 밀어냄 |
| E6 | conserving | F −50, X(0) 0.01, φ(0) 20° | 0.1 s | 결합에서 빼냄, 풂 위치 |
| R2 | conserving | F 50, 질량 1 kg, c_t 10 | 0.1 s | 앞 멈춤 되튐 (자르지 않는 멈춤 힘) |
| R4 | conserving | F 50, 질량 1 kg, φ(0) 25°, c_t 10 | 0.1 s | 막힘 멈춤 되튐 |
| G1 | 덜컹거림 | ω_H0 80 | 1 s | 토크 되먹임, 이빨 건너뜀, 데드존 왕복 |

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/backlash_dog_clutch.jl`: `BacklashDogClutch{L}` (L = `:ps` 또는 `:conserving`, ConeClutch처럼 타입 매개변수). 위 법칙, 모드, 감시 함수, Jacobian, 검사. docstring에 식, 모드, 단위를 쓴다. 내보낸다. 생성자 키워드와 기본값 (Simscape 기본값, SI):
   - `shift_linkage=:ps` (`:ps` 또는 `:conserving`, 다른 값은 오류 "shift_linkage must be :ps or :conserving")
   - `stiffness_N_m_rad=1e7`, `damping_N_m_s_rad=100`, `backlash_rad=10π/180`, `tooth_count=6`
   - `ring_hub_gap_m=0.003`, `tooth_height_m=0.01`, `engagement_overlap_m=0.003`, `initial_angle_rad=0`
   - `mean_radius_m=0.05`, `tooth_friction_coefficient=0.05`, `stop_stiffness_N_m=1e6`, `stop_damping_N_s_m=1e3`, `linkage_viscous_N_s_m=100`, `back_stop=true`, `engagement_speed_rad_s=Inf`, `direction=:positive` (`:positive` 또는 `:negative`), `initial_position_m=0` (conserving만 쓴다)
   - `tooth_count`는 정수 (Integer) 1 이상이다. 2.5 같은 값은 오류다. `back_stop`은 Bool이다 (ConeClutch와 같은 오류).
   - 파일 머리 주석과 모드 상수에 위 "모드와 감시 함수"를 요약한다. 모드 인코드·디코드 도우미 함수를 둔다 (한 곳에서만 계산).
2. Detent 고침 (`detents.jl`): 위 "Detent 회전 수 고침". `detent_segment_position`, `evaluate!`, `guards!`, `next_mode`, `initial_mode`와 그 주석. docstring의 모드 설명도 고친다 (모드 = s + S n).
3. CLI (`network_case.jl`): 타입 `dog_clutch`의 키 `model`로 생성자를 고른다. 다이오드 (`DIODE_MODELS`)와 같은 방식이다.
   - 새 표 `DOG_CLUTCH_COMPONENTS = (twomode=(DogClutch, (...)), backlash=(BacklashDogClutch, (...)))`. `kind == "dog_clutch"`이면 `model = get(params, "model", "twomode")`로 고르고 `model`을 metadata에 넣는다. 알 수 없는 값은 `case_entry` 오류 ("unknown Dog Clutch model <값>; available: twomode, backlash").
   - Two-mode 키 표는 지금 `NETWORK_COMPONENT_TYPES.dog_clutch`에서 `model`을 뺀 것이다 (`shift_linkage_twomode`, `w_threshold`, `ring_hub_gap`, `tooth_height`, `engagement_overlap`). 지금의 `constructor === DogClutch && key === :model` 분기와 `DOG_CLUTCH_MODELS` 표는 없앤다. `DOG_CLUTCH_LINKAGES` 분기는 그대로 둔다. `NETWORK_COMPONENT_TYPES`의 `dog_clutch` 항목은 남겨 타입 이름 검사가 통과하게 한다 (생성자는 `DogClutch`, 키 표는 Two-mode 표).
   - Backlash 키 (Simscape 이름 → 키워드): `shift_linkage` → `shift_linkage` (문자열 "ps" 또는 "conserving", 기존 `Symbol(value)` 분기), `clutch_stiffness` → `stiffness_N_m_rad`, `clutch_damping` → `damping_N_m_s_rad`, `clutch_backlash` → `backlash_rad` [rad], `n_teeth` → `tooth_count`, `ring_hub_gap` → `ring_hub_gap_m`, `tooth_height` → `tooth_height_m`, `engagement_overlap` → `engagement_overlap_m`, `init_rel_angle` → `initial_angle_rad` [rad], `radius` → `mean_radius_m`, `fric_coeff` → `tooth_friction_coefficient`, `transl_stiffness` → `stop_stiffness_N_m`, `transl_damping` → `stop_damping_N_s_m`, `visc_fric_transl` → `linkage_viscous_N_s_m`, `back_stop` → `back_stop`, `engagement_velocity` → `engagement_speed_rad_s` (Inf 허용, TOML `inf`), `direction` → `direction` (문자열 "positive" 또는 "negative", 기존 `Symbol(value)` 분기), `init_pos` → `initial_position_m`.
   - conserving의 회로망 마디는 세 개다 (`nodes = ["h", "b", "s"]`). ConeClutch conserving과 같다.
4. 예제 `examples/system/backlash_dog_clutch.toml`: 모델 **BK2** (아래 fixture와 같은 부품, 같은 순서, 같은 이름). 블록: `constant` (토크 2), `step` 둘 (0.1 s에 30, 3.0 s에 −60, `zero_crossing = true`) → `sum` → `physical_network`. method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록에 `backlash_dog_clutch`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (사건 없이 `solve_ode`로 푼다. 검수 에이전트가 시제품 BK1~BK3으로 같은 검사 (`system_jacobian_pattern` 희소 패턴 대 밀집, `linear_solver` :auto와 :sparse)를 돌려 끝 값 차이 0을 확인했다), `sparse_network.jl`.
5. 공용 파일 `benchmarks/backlash_dog_clutch_fixtures.jl`: 모듈 `BacklashDogClutchFixtures`. BK1~BK3 (`build_backlash_dog_clutch_system(name)`, 패키지 부품, 부품 추가 순서와 이름은 시제품 `build_bk_system`과 같다), 검은 상자 시험 9개 (`build_backlash_probe_system(name)`, 아래 B4 표), 출력 행 [1, 3, 5, 6], 기준·Simscape·시험 CSV 읽기, 상대 오차, 끝 시각, 사건 시각 빼기 도우미.
6. 속도 측정 `benchmarks/compare/backlash_dog_clutch_work_precision.jl`: 문제 BK1~BK3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 3 × 67 = 201줄. 자동 절대 허용치는 끈다 (기본값). `dog_clutch_work_precision.jl`과 같은 구조.
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"backlash_dog_clutch"`: Nuri 스크립트 `backlash_dog_clutch_work_precision.jl`, MATLAB 함수 `simscape_backlash_dog_clutch_timing`, 쌍 셋 (dopri5/ode45, bdf/ode15s, ndf/ode15s), 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.
8. 데이터 파일 (검수 에이전트가 미리 넣는다): `benchmarks/data/backlash_dog_clutch_reference_<BK1, BK2, BK3>.csv`, `benchmarks/data/simscape_backlash_dog_clutch_<BK1, BK2, BK3>.csv`, `benchmarks/data/backlash_probe_<K1, L3, L8, D7, D8, E6, R2, R4, G1>.csv` (Simscape 검은 상자 시험, 열 t_s, torque, x, 1001줄).

## 단위 테스트 (`packages/NuriNetwork/test/backlash_dog_clutch.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다. "PS 시험 모델", "conserving 시험 모델"은 위 B4의 시험 모델이다 (클러치 k 100, c 1, 그 밖 기본값). δ/2 = 5π/180, p = π/3다.

1. 인터페이스:
   - PS (`BacklashDogClutch()`): 포트 2 (회전, 회전), 입력 1, 출력 1, 상태 1, 내부 미지수 0, 감시 함수 7, 방향 (1, 1, 1, 1, 1, 1, 1), `is_linear` true, 처음 모드 2, `initial_states` = [φ0].
   - conserving: 포트 3 (회전, 회전, 직선), 입력 0, 상태 2, `initial_states` = [φ0, X0], `is_linear` false.
   - 모드 인코드·디코드: (zone 4, region 3, speed 1, sign 2, n −3) ↔ 4 + 10 + 0 + 45 − 270 = −211. (zone 5, region 1, speed 3, sign 1, n 2) ↔ 5 + 0 + 30 + 0 + 180 = 215. 왕복이 같다.
2. 검사 오류: k 0, c 0, δ 0, δ = π/3 (= 2π/6), δ 70π/180, N 0, N 2.5, gap 0, h 0, ov 0, ov = h, ov > h, k NaN, k Inf, `shift_linkage=:foo`. conserving만: R_m 0, μ 0, μ −0.1, k_t 0, c_t 0, b −1, ω_e 0, ω_e −1, ω_e NaN, X0 −0.001, X0 0.0131, (`direction=:negative`, X0 0.008), `direction=:up`, `back_stop=1`. 오류가 아닌 것: N 1, PS에서 R_m 0과 μ 0, conserving b 0, ω_e Inf, (`:negative`, X0 −0.008), X0 = gap + h.
3. PS 토크 법칙 (PS 시험 모델, z 0.012):
   - ω 0.1: T(0.5 s) = 0, T(1 s) = 100 (0.1 − δ/2) + 0.1, T(6 s) = 100 (0.6 − p + δ/2) + 0.1, T(8 s) = 100 (0.8 − p + δ/2) + 0.1. 허용치 1e-9.
   - ω −0.1: T(1 s) = −(100 (0.1 − δ/2) + 0.1). φ(0) 3π/180, ω 0.1: T(1 s) = 100 (0.1 + 3π/180 − δ/2) + 0.1.
   - 기록 시각은 `n_steps`로 맞춘다.
4. PS 결합과 X:
   - z 램프 0.001 m/s, ω 0.02, 13 s: 결합 사건 t = 6 (1e-9), T(7 s) = 100 (0.14 − δ/2) + 0.02 (1e-9). ov 0.001이면 결합 사건 t = 4 (1e-9).
   - z 삼각형 (L3과 같다): 풂 사건 t = 14 (1e-9), T(15 s) = 0.
   - z 0.02이면 X = 0.02, z −0.001이면 X = −0.001 (1e-15).
5. conserving 정적 위치 (conserving 시험 모델, 질량 없음, 0.2 s 끝 값, 1e-12):
   - F 50, ω 0: X = 0.013 + 50/1e6. F −50: X = −50/1e6. `back_stop=false`, F −50: X(0.2) = −0.1 (점성만, −0.5 m/s).
   - F 50, ω 0.1, ω_e 0.05: X = 0.003 + 50/1e6 (막힘). 같은 모델 ω 0.02: X = 0.013 + 50/1e6.
   - F 5, φ(0) 6π/180: X = 0.003 + 5/1e6 (정렬 안 됨). F 5, φ(0) 4π/180: X = 0.013 + 5/1e6. 이 둘은 0.5 s 끝 값이다 (5 N은 0.05 m/s라 13 mm까지 0.26 s 걸린다).
   - `direction=:negative`, F −50: X = −(0.013 + 50/1e6).
   - 처음 결합: X(0) 0.008, ω 0.5, F 0: T(0.5 s) = 100 (0.25 − δ/2) + 0.5 (1e-9). `direction=:negative`, X(0) −0.008: 같은 T.
6. 큰 걸음과 이빨 번호 (시제품의 첫 판 결함):
   - 덜컹거림 모델 (G1과 같고 ω_H0 3), DOPRI5 rtol 1e-6, atol 1e-9: 첫 사건 (첫 접촉) 시각 = (5π/180)/3 (1e-9). 끝 1 s의 T가 rtol 1e-10 결과와 1e-3 안이다 (시제품 2.7e-4).
   - conserving 자유 회전: 관성 `jh` 0.01 (a, 100 rad/s) — `dog` (a − 기준 − s, F 0, 질량 없음): 1 s 동안 사건 0개, ω_H 끝 100.
7. Jacobian (`LocalView([1, 2, 3], 1:0, 1:2, 1:0, 1:1, 1:7)`, `NetworkPoint(z, x, Float64[], 0.0)`, z = [ω_H, ω_R, v_S], x = [φ, X]): conserving 클러치 (기본값과 k 100, c 1)의 `evaluate!` J를 z에 대한 중앙 차분 (간격 1e-7 max(1, |z_i|))과 비교한다 (|J − 차분| ≤ 1e-6 max(1, max|J|)). 경우:
   - (a) zone 4, region 3, sign 1, n 0: φ 0.2, X 0.008, z = [0.7, 0.2, 3e-4].
   - (b) zone 4, region 1, sign 2, n 1: φ π/3 − 0.2, X 0.008, z = [0.2, 0.7, −2e-4].
   - (c) zone 3 (막힘), region 3, n 0: φ 0.2, X 0.004, z = [0.7, 0.2, 1e-3].
   - (d) zone 5, region 3, sign 1, n 0: φ 0.2, X 0.0131, z = [0.7, 0.2, 5e-4].
   - (e) (a)와 같고 `direction=:negative`, X −0.008, z = [0.7, 0.2, −3e-4].
   - (a)에서 J[3, 1]과 J[3, 2]가 0이 아니고 서로 부호가 반대다 (마찰의 Δω 항).
8. Detent 회전 수 고침:
   - 관성 0.01 (ω0 5 또는 50) — `RotationalDetent(; viscous_N_m_s_rad=0, friction_ratio=0)` (a − 기준), 회전 운동 센서. 2 s, `n_steps` 20. DOPRI5와 BDF, rtol 1e-4와 1e-6 (atol 1e-3 rtol): 사건 수 = DOPRI5 rtol 1e-12 (atol 1e-15) 결과의 사건 수 (ω0 5: 21, ω0 50: 217), 기록의 각속도 차이 ≤ 1e-2.
   - 모드: `RotationalDetent(; initial_angle_rad=2π)`의 처음 모드 22, `initial_angle_rad=-2π`는 −6. 회전 Detent: `next_mode(d, 14, 2) == 15`, `next_mode(d, 1, 1) == 0`, `next_mode(d, 15, 1) == 14`, `next_mode(d, 0, 2) == 1`. 직선 Detent의 `next_mode`는 바뀌지 않는다 (`next_mode(t, 14, 2) == 1`, 무한 경계라 실제로 오지 않는다).
9. BK1~BK3 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 BK1 20, BK2 26, BK3 157.
10. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): BK1~BK3 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음 (시제품: BK1 0, BK2 5.2e-13, BK3 2.4e-11).
11. CLI: 예제 (BK2)가 fixture BK2 (DOPRI5 rtol 1e-8, atol 1e-11)와 `==`. CLI 키 (`model = "backlash"`)가 API 부품과 같은 결과를 낸다 (BK1과 BK3, 사례 글). `model = "dynamicmodal"`은 오류 ("unknown Dog Clutch model"). `model`이 없거나 "twomode"이면 `DogClutch`다 (038 예제가 그대로 돈다).

## 벤치마크 (`benchmarks/bench_backlash_dog_clutch.jl`, `run.jl`이 자동으로 찾는다)

줄 `BACKLASH_DOG_CLUTCH <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`. 상대 오차는 네 출력 [ω_H, ω_R, T, X]마다 (최대 절대 차이 / 기준 최대 크기)의 최대다. B4 줄은 `BACKLASH_PROBE <이름> <방법> torque=<최대 절대 차이> x=<최대 절대 차이> skipped=<뺀 기록 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ BK1 3e-7, BK2 3e-8, BK3 2e-7 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 BK1 20, BK2 26, BK3 157 |
| B4 검은 상자 시험 | 9개 × DOPRI5, BDF (rtol 1e-10, atol 1e-13, `n_steps` 1000). 기록 시각이 Nuri 사건 시각과 1e-9 s 안이면 뺀다 (Simscape는 사건 시각의 기록에 사건 뒤 값, Nuri는 사건 앞 값을 쓴다). 토크 [N·m]와 X [m]의 최대 절대 차이 ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| BK1 | 8e-5, 8e-7, 5e-9 | 2e-3, 3e-5, 3e-7 | 4e-4, 2e-5, 2e-7 |
| BK2 | 5e-7, 2e-8, 2e-10 | 2e-4, 2e-6, 3e-8 | 9e-5, 2e-6, 4e-8 |
| BK3 | 2e-6, 3e-8, 2e-9 | 2e-3, 2e-5, 2e-7 | 4e-4, 2e-5, 2e-7 |

시제품 측정 (자동 절대 허용치 꺼짐, `measure.jl`):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| BK1 | 2.56e-5, 2.64e-7, 1.63e-9 | 3.82e-4, 7.01e-6, 7.08e-8 | 1.29e-4, 4.23e-6, 3.73e-8 |
| BK2 | 1.52e-7, 3.89e-9, 4.13e-11 | 4.78e-5, 3.44e-7, 9.97e-9 | 2.98e-5, 3.87e-7, 1.05e-8 |
| BK3 | 6.06e-7, 8.84e-9, 3.46e-10 | 3.54e-4, 5.06e-6, 4.17e-8 | 1.27e-4, 3.67e-6, 3.75e-8 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): BK1 8.9e-8/5.4e-8/5.4e-8, BK2 8.7e-9/7.2e-9/4.4e-9, BK3 5.5e-8/2.1e-8/2.1e-8.

B4 한계 (시제품 측정 최대의 3배를 유효 숫자 1개로 올림. 토크는 1e-12, X는 1e-15보다 작게 하지 않는다):

| 이름 | 토크 한계 | X 한계 | 시제품 (DOPRI5 / BDF) 토크, X | 뺀 기록 |
|---|---|---|---|---|
| K1 | 1e-12 | 1e-15 | 1.6e-13 / 1.6e-13, 0 / 0 | 0 |
| L3 | 1e-12 | 1e-15 | 2.6e-13 / 2.5e-13, 4.1e-18 | 3 |
| L8 | 4e-12 | 1e-15 | 1.0e-12 / 1.0e-12, 1.7e-18 | 1 |
| D7 | 2e-12 | 3e-11 | 5.3e-14 / 6.5e-13, 6.2e-12 / 8.2e-12 | 0 |
| D8 | 1e-12 | 2e-11 | 0 / 0, 4.3e-12 / 4.2e-12 | 0 |
| E6 | 1e-12 | 9e-11 | 4.3e-14 / 4.6e-14, 4.5e-12 / 2.8e-11 | 0 |
| R2 | 1e-12 | 5e-11 | 0 / 0, 6.6e-12 / 1.6e-11 | 0 |
| R4 | 1e-12 | 4e-11 | 0 / 0, 3.4e-12 / 1.3e-11 | 0 |
| G1 | DOPRI5 6e-6, BDF 2e-4 | 1e-15 | 1.9e-6 / 4.2e-5, 0 / 0 | 0 |

## 시험 속도 판정 (검수 에이전트, 2026-12-02, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`, 자동 절대 허용치 꺼짐), MATLAB은 `simscape_backlash_dog_clutch_timing.m`이다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| BK1 | 0.062 / 0.10 | 0.097 / 0.14 | 0.099 / 0.13 |
| BK2 | 0.45 / 0.52 | 0.35 / 0.53 | 0.35 / 0.54 |
| BK3 | 0.47 / 0.56 | 0.51 / 0.55 | 0.52 / 0.55 |

판정: 합격 (최대 0.56). BK2, BK3은 앞 작업보다 비가 크다 (이빨 축 마찰 tanh(4u′/1e-3)의 강성, 사건 26, 157개). 구현은 시제품보다 느려지면 안 된다 (모드 인코드·디코드에서 할당 금지, `evaluate!`에서 배열을 만들지 않는다).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~11, 벤치마크 B1~B4 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다). Detent 고침 뒤에도 `DETENT` 줄은 문자까지 같아야 한다 (검수 에이전트가 시제품으로 확인했다).
3. 루트 `Pkg.test()` 통과.
4. `backlash_dog_clutch_work_precision.jl`이 CSV를 쓴다 (201줄). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/detents.jl` 97~99행 반복문 | 회전과 직선 모두 `next_mode(detent, 14, 2) == 1` | 회전은 `== 15`, 직선은 `== 1` (반복문을 나눈다. 5 → 4, 5 → 6은 둘 다 그대로) | 회전 모드에 회전 수를 넣었다 (Detent 고침) |
| 같은 파일 101행 | `next_mode(rotational, 1, 1) == 14` | `== 0` | 같은 이유 (14 + 14 · (−1) = 0) |
| `packages/NuriNetwork/test/dog_clutch.jl` 191행 CLI 오류 검사 | `model = "backlash"`는 오류 | `model = "dynamicmodal"`은 오류 | backlash가 이제 지원된다 |

기준값과 허용 오차는 바꾸지 않는다. 그 밖의 `initial_mode` 검사 (8, 14, 1)는 φ0가 [−π, π)라 그대로다.

## 범위 밖

- Dog Clutch의 Dynamic modal, Friction clutch approximation 모델, Synchronizer: 다음 작업 (040~042).
- 열 포트: 하지 않는다.
- Simscape의 `max_torque`, `engagement_block_stiffness`, `engagement_block_damping`, `engaged_fric_transl`, `disengaged_fric_transl`, `v_tol`, `f_tol`: Dynamic with backlash에서 쓰이지 않는다 (시험 P1, P7. 앞의 둘과 마찰 매개변수는 다른 모델용).
- 질량 없는 S 마디와 b = 0 (Simscape도 풀지 못한다, 시험 Q6).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 법칙을 검은 상자 시험으로 정한다 | 소스가 암호화되어 있고 문서에 식이 없다. 시제품이 시험 25개를 1e-11~1e-13 (Simscape 기록 정밀도)로 재현한다 | 032, 036, 037, 038 |
| 모든 뜀과 꺾임을 모드 경계로 둔다 | 감시 없는 시제품은 D8 (막힘 멈춤이 켜지는 순간)에서 DOPRI5 Newton이 실패했다. 모드로 나누면 통과한다 | 037 (꺾임 감시), 메모 mode-wise-smooth-laws |
| 축 마찰의 |T| 꺾임도 모드 (sign)로 나눈다 | 면을 떠날 때 T가 부호를 바꾼다 (L8). 꺾임은 BDF 걸음을 줄인다 | 037 |
| 이빨 번호를 모드에 넣는다 | round로 접는 각은 감시 함수가 뛰어 큰 걸음에서 접촉을 놓친다 (G3) | 같은 결함을 037 Detent에서 찾았다 |
| Detent 고침을 이 작업에 넣는다 | 같은 결함, 같은 고침이고 기존 결과는 문자까지 같다 | 이 작업 |
| next_mode가 sign을 다시 정한다 | 사건 뒤 그 부품은 얼려 다시 정리하지 않는다. 시제품 첫 판이 BK3에서 1.1e-4 틀렸다 | 038 (next_mode가 점을 본다) |
| 풀린 채 회전할 때 각 영역을 따라가지 않는다 | 회전마다 3N개 사건은 Synchronizer (자유 회전이 대부분)의 속도를 잃는다 | 검토 의견 |
| 멈춤 힘을 자르지 않는다 | 질량 있는 링 시험 R1~R5에서 자르지 않은 식만 1e-11로 맞는다 | 검은 상자 시험 |
| 예제는 BK2와 DOPRI5 | conserving 키를 가장 많이 쓰고, 사건 없는 희소·조밀 검사를 시제품으로 통과했다 (메모 12) | 037 1.1, 038 |
| B1 한계는 측정의 3배 | 023~038과 같은 규칙 | 038 B1 |
| B4 시험 데이터를 1001점으로 줄인다 | 저장소 크기. 사건 시각을 뺀 비교에는 충분하다 | 이 작업 |
