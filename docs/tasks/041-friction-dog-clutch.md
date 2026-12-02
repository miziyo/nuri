# 041 — Simscape Driveline Dog Clutch (Friction clutch approximation)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/032-driveline-clutches.md`(마찰 클러치 핵심 `FrictionClutch`: 모드, 감시 함수, 되맞춤), `docs/tasks/034-cone-clutch.md`(`ConeClutch{:conserving}`: 클러치 모드와 연결 모드를 묶는 방법), `docs/tasks/035-clutch-threshold-guard.md`(마찰이 생기는 순간의 잠김 규칙), `docs/tasks/039-backlash-dog-clutch.md`(conserving 링 멈춤과 막힘, 형식), `docs/tasks/040-modal-dog-clutch.md`(형식, CLI 표)를 읽는다. 참고: `prototypes/041-dog-clutch-friction/notes.md`(검은 상자 시험 결과와 시제품에서 고친 결함), `prototypes/041-dog-clutch-friction/fc_conserving.jl`(시제품 부품 `DogFrictionC`, PS는 `ps=true`, 시험 모델 `conserving_probe`, `CONSERVING_CASES`), `prototypes/041-dog-clutch-friction/fc_prototype.jl`(PS 시험 모델 `friction_probe`, `FRICTION_CASES`. 이 파일의 `DogFrictionP`는 쓰지 않는다), `prototypes/041-dog-clutch-friction/fc_models.jl`(시험 모델 `build_fc_system`), `prototypes/041-dog-clutch-friction/reference.jl`(BigFloat 기준해), `prototypes/041-dog-clutch-friction/measure.jl`, `prototypes/041-dog-clutch-friction/nuri_wp.jl`, `benchmarks/matlab/simscape_friction_dog_clutch.m`, `benchmarks/matlab/simscape_friction_dog_clutch_timing.m`. 시제품은 코드 규칙을 따르지 않는다 (삼항 연산자, `@goto`, 짧은 이름, 한 줄 함수). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~040의 규칙은 그대로 둔다.

## 목표

1. Dog Clutch의 Friction clutch approximation 모델을 회로망 부품 `FrictionDogClutch{L}`로 더한다 (L = `:ps` 또는 `:conserving`). 마찰 클러치 핵심 (`FrictionClutch`)의 하위 타입이다.
2. 시험 모델 FC1~FC3을 독립 기준해와 Simscape에 비교하고, Simscape 검은 상자 시험 11개를 재현하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Dog Clutch "Friction clutch approximation" (Simscape 이름 `clutch`, R2026a `dog_clutch.sscp` 암호화, 문서 `sdl/ref/dogclutch.html`)

문서에는 이 모델의 식이 없다 ("Fundamental Friction Clutch의 합성"). 법칙은 검은 상자 시험으로 정했다 (`notes.md`, 시험 F1~F10, G1~G8, H1~H9, B1~B5, C1~C22). 기호:

- T_max = `max_torque_N_m` (Simscape `max_torque`), gap = `ring_hub_gap_m`, h = `tooth_height_m`, ov = `engagement_overlap_m`, R_m = `mean_radius_m` (`radius`, 검사만 하고 쓰지 않는다: 시험 F7, H4).
- conserving만: k_t = `stop_stiffness_N_m` (`transl_stiffness`), c_t = `stop_damping_N_s_m` (`transl_damping`), b = `linkage_viscous_N_s_m` (`visc_fric_transl`), ω_e = `engagement_speed_rad_s` (`engagement_velocity`), dir = +1 (`direction = :positive`) 또는 −1, `back_stop`, X(0) = `initial_position_m` (`init_pos`).
- 공통: `initial_engaged` (`initial_state_engaged`, Bool).

포트와 상태 (`BacklashDogClutch`와 같다):

- PS (`shift_linkage = :ps`, 기본값): 포트 H (1번), R (2번) 회전. 입력 z [m] 하나. 상태 없음. 출력 X = z [m] (자르지 않음, F1 0.015).
- conserving: 포트 H, R 회전, S (3번) 직선. 입력 없음. 상태 X [m] 하나 (X′ = v_S). 출력 X [m].
- 결합 좌표 u: PS는 u = z, conserving은 u = dir X. 내부 미지수 τ [N·m] 하나 (`FrictionClutch`와 같다: B = H (포트 1), F = R (포트 2), τ는 B에 주는 토크, B → F 흐름 −τ, 미끄럼 S = ω_R − ω_H).

토크 법칙 (`FrictionClutch`의 한계):

    λ(u) = clamp((u − gap − ov) / (h − ov), 0, 1)
    tK = λ T_max,   tP = 1.1 tK,   tM = −tP      [N·m]

- 미끄러질 때 전달 토크의 크기는 λ T_max이고 속도에 기대지 않는다 (F1, F3, F4, F10: ω 0.001~10에서 같음). 6 mm에서 0, 13 mm에서 T_max, 사이는 직선 (F1, F8 h 20 mm, F9 ov 1 mm).
- 정지 마찰 한계는 운동 한계의 1.1배다 (G3: 풀린 뒤 Δω 궤적으로 맞춘 풀림 토크의 비 1.0999999995, G6: 1.1006).
- 잠김: 미끄럼이 0을 지나면 잠긴다 (G4: 속도 허용치로 일찍 잠기지 않는다). 처음 두 속도가 같으면 처음부터 잠김 (G6, initial_state_engaged false여도). 이것은 `FrictionClutch`의 기존 동작 (사건 되맞춤, `settled_mode`)과 같다.
- `initial_engaged`: 처음 클러치 모드를 잠김 (0)으로 둔다 (`FrictionClutch`의 `initial_state = :locked`와 같다). 속도가 같으면 효과가 없다 (B3 = B4). 처음 속도 차가 있으면 Simscape는 두 속도의 평균을 준다 (G7, 040 U3과 같은 초기화 결과). Nuri는 `FrictionClutch`처럼 잠김에서 시작해 한계를 넘으면 미끄러진다. 시험 모델은 이 경우를 쓰지 않는다.

conserving 링 법칙 (039와 같고 이빨 마찰 없음, H1~H9, B1~B5). S 흐름 = dir F_u:

    F_u = b u′ + F_stop
    F_stop:  zone 1 (뒤 멈춤, back_stop이고 u < 0):          k_t u + c_t u′
             zone 5 (앞 멈춤, u > gap + h):                    k_t (u − gap − h) + c_t u′
             막힘 (zone 3 = gap < u < gap + ov이고 |Δω| > ω_e):  k_t (u − gap) + c_t u′
             그 밖 0

- Δω = ω_H − ω_R. 막힘은 속도 차만 본다 (이빨 정렬 없음). ω_e = Inf (기본값)이면 막힘이 없다.
- 시작 속도 되맞춤과 충돌 멈춤은 없다 (039와 같은 스프링 멈춤. H1: v(0) = 0, 점성 v = 0.5 (1 − e^(−200 t))).
- 반쯤 들어간 링도 Δω가 ω_e를 넘으면 밀려난다 (B2: 5 mm → 2.33 mm).

Simscape 검사 (C1~C22). 모든 값은 유한해야 한다 (ω_e는 Inf 허용, NaN 오류):

- 공통: T_max > 0, R_m > 0 (PS에서도), gap > 0, h > 0, ov > 0, ov < h.
- conserving만: k_t > 0, c_t > 0, b ≥ 0, ω_e > 0, 0 ≤ dir X(0) ≤ gap + h (back_stop false여도 dir X(0) ≥ 0).
- PS는 conserving 매개변수를 저장하되 쓰지 않고 검사하지 않는다 (`BacklashDogClutch{:ps}`와 같다).
- Simscape는 max_torque = inf를 받는다 (C20). Nuri는 유한만 받는다 (λ = 0에서 0 · Inf = NaN. 무한 한계는 강체 잠김이라 Two-mode `DogClutch`로 쓴다).

### 모드와 감시 함수 (시제품 `fc_conserving.jl`)

`ConeClutch{:conserving}` (034)처럼 클러치 모드 c와 연결 모드 l을 정수 하나로 묶는다.

    mode = 10 l + (c + 1),   l = zone + 5 (speed − 1)

- c ∈ {−1, 0, 1, 2, 3}: 032와 같다 (1, −1 미끄럼 τ = ±tK, 0 잠김, 2 자유, 3 시험).
- zone (u의 구간): 1 뒤 멈춤 (u < 0, conserving이고 back_stop일 때만), 2 물러남 [0, gap] (PS와 back_stop false는 (−∞, gap]), 3 반쯤 (gap, gap + ov), 4 결합 [gap + ov, gap + h], 5 앞 (u > gap + h).
- speed (conserving, zone 3, ω_e 유한일 때만 따라간다. 그 밖 1): 1 느림 (|Δω| ≤ ω_e), 2 빠름 (Δω > ω_e), 3 빠름 (Δω < −ω_e). 막힘 = zone 3이고 speed ≠ 1.
- PS도 zone을 모드에 둔다 (u = z). 한계의 꺾임 (u = gap + ov, gap + h)을 모드 경계로 두고, 마찰이 생기는 순간의 잠김 규칙을 zone 3 → 4 전환 한 번에만 쓰기 위해서다 (아래 "결정 이유": 035의 네 번째 감시 함수를 쓰면 모드 정리가 끝없이 되풀이된다).
- 디코드: c = mod(mode, 10) − 1, l = div(mode, 10), zone = mod(l − 1, 5) + 1, speed = div(l − 1, 5) + 1. 인코드·디코드 도우미를 한 곳에 둔다.

한계는 모드의 zone으로 정한다: zone 4이면 λ = clamp((u − gap − ov)/(h − ov), 0, 1), zone 5이면 1, 그 밖 0.

감시 함수 7개, 방향 (1, 1, 1, 1, 1, 1, 0):

1. zone 아래 경계 − u (경계가 −∞이면 −1). 아래 경계: zone 2는 0 (back_stop일 때만), 3은 gap, 4는 gap + ov, 5는 gap + h.
2. u − zone 위 경계 (+∞이면 −1). 위 경계: zone 1은 0, 2는 gap, 3은 gap + ov, 4는 gap + h.
3, 4. 속도 띠 (따라갈 때만, 그 밖 −1): speed 1이면 g3 = Δω − ω_e, g4 = −Δω − ω_e. speed 2이면 g3 = ω_e − Δω, g4 = −1. speed 3이면 g3 = −1, g4 = ω_e + Δω.
5, 6, 7. 클러치 (032 `guards!`의 1, 2, 3과 같은 값, 한계는 지금 모드로 계산): c = 1이면 (−S, −1, −1), c = −1이면 (S, −1, −1), c = 0이면 (τ − tP, tM − τ, −1), c = 2이면 (−1, −1, 1), c = 3이면 (−1, −1, −1).

`next_mode(component, mode, guard, view, point)`:

- 감시 5~7:
  - c = ±1이고 감시 5이고 |S| ≤ 1e-12 max(|ω_H|, |ω_R|, 1)이면 모드를 바꾸지 않는다. 사건에서는 `velocity_reset`이 먼저 잠근다. 이 규칙은 모드 정리에서 반올림 미끄럼 (잠김 뒤 BDF/NDF의 Δω 7e-15)으로 방향을 뒤집지 않기 위해서다 (FC1 NDF rtol 1e-6에서 거꾸로 미끄러져 끝 값이 2.0 틀렸다).
  - 그 밖: c를 032 3인자 `next_mode(component, c, guard − 4)`로 바꾸고 아래 "zone 맞춤"을 한다.
- 감시 3: speed 1이면 2, 그 밖 1. 감시 4: speed 1이면 3, 그 밖 1. 그다음 zone 맞춤.
- 감시 1: zone − 1. 감시 2: zone + 1. 새 zone의 speed는 그 점의 Δω로 정한다 (따라가지 않으면 1). 새 zone이 4이고 옛 zone이 3이고 c = ±1이고 |S| ≤ 1e-12 max(|ω_H|, |ω_R|, 1)이면 c = 0 (035 규칙: 한계 0 동안 반올림으로 들어간 미끄럼을 마찰이 생기는 순간 잠근다).
- zone 맞춤: 사건 뒤 그 부품은 얼려 다시 정리하지 않고, 재시작의 왼쪽 감시 값은 t + δ에서 읽으므로 (NuriODE `set_event_left!`) zone 경계를 같은 순간에 지나는 교차는 사건이 되지 않는다 (FC1 BDF rtol 1e-8: 2.4 s에 감시 5가 먼저 와서 zone 4에 남았다). 그 점의 u로 zone을 맞춘다: tol = 1e-12 (gap + h), rate = dir v_S (PS는 0). u < 아래 경계이거나 (u − 아래 경계 ≤ tol이고 rate < 0)이면 zone − 1, u > 위 경계이거나 (위 경계 − u ≤ tol이고 rate > 0)이면 zone + 1, 바뀌지 않을 때까지 되풀이한다. zone이 바뀌면 speed를 그 점의 Δω로 다시 정한다.

그 밖의 함수:

- `initial_mode`: c = 0 (`initial_engaged`) 또는 2, zone은 conserving이면 u(0) = dir X(0)의 zone, PS는 2, speed 1. 시작 모드 정리가 나머지를 맞춘다 (PS z(0) = 0.013이면 2 → 3 → 4 → 5).
- `settled_mode`: c = 2만 바꾼다. |S| ≤ 1e-12 max(|ω_H|, |ω_R|, 1)이면 0, S > 0이면 1, 그 밖 −1.
- `velocity_reset`: c = ±1이고 감시 5이면 ((c 0, 같은 l), 0.0, `nothing`). 그 밖 `nothing`. 3개 값 요청 (경로 1).
- `reset_free_mode(component, mode)`, `reset_probe_mode(component, mode)`: (c 2 또는 3, 같은 l).
- `mode_after_reset`: `ConeClutch{:conserving}`과 같다 (되맞춘 점의 τ로 τ > tP이면 1, τ < tM이면 −1, tK ≤ 0이면 −c_old, 그 밖 0. l은 그대로).
- `resolves_after_reset` true (`FrictionClutch` 기본값), `is_linear` true, `resets_while_settling` false (기본값).

### Jacobian (`evaluate!`)

- 회전: `stamp_internal_flow!(J, view, 1, 2, 1, −1)` (B → F 흐름 −τ). c = 0이면 잠김 행 ω_H − ω_R = 0 (`stamp_across_difference!`), 그 밖 τ − target = 0 (∂/∂τ = 1). target = tK (c = 1), −tK (c = −1), −1 (c = 3), 0 (c = 2). 한계는 상태 X에만 기대므로 z에 대한 기울기가 없다.
- conserving 링: J[S, S] += b (+ c_t, 멈춤이나 막힘이 있을 때). dir² = 1이다.

### 시험 모델 (`fc_models.jl`, `simscape_friction_dog_clutch.m`, 2026-12-03, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

공통: 클러치 T_max 10 N·m, 그 밖 기본값. 부품 순서와 이름은 시제품 `build_fc_system`과 같다: `sh` (a), `sr` (b), `jh`, `jr`, (`dh` (a − 기준), `dr` (b − 기준)), `th` (a − 기준, 입력 1), `ts` (a − h), `dog`, (`m` (s), `fs` (s − 기준, 입력 2)). 블록 순서도 같다 (`net`, 그다음 입력 1의 블록들, 그다음 입력 2의 블록들).

| 모델 | 구성 | 시간 | 사건 (Nuri rtol 1e-10, 블록 사건 포함) | Simscape 대 기준해 |
|---|---|---|---|---|
| FC1 | PS. `jh` 0.05 (20 rad/s), `jr` 0.1, `dh` 0.05, `dr` 0.1, `dog` (h − b). τ_H = 계단 합 `tau` (1.505 s +12, 1.805 s −12). z = `Sum([1, 1, 1])` (`z`)에 `Ramp(; slope=0.01)` (`z_1`), `Ramp(; slope=-0.01, start_time_s=1)` (`z_2`), `Ramp(; slope=-0.01, start_time_s=2)` (`z_3`) | 3 s | 11 | 1.6e-10 |
| FC2 | conserving, ω_e 5 rad/s. `jh` 0.05 (20), `jr` 0.1, `dh` 0.05, `dr` 0.3, `dog` (h − b − s), `m` 1 kg, `fs`. τ_H = 계단 합 `tau` (2.5 s +3). F = 계단 합 `f` (0 s +40, 2.0 s −100, 3.0 s +100) | 4 s | 15 | 2.7e-8 |
| FC3 | conserving, direction negative, X(0) −8 mm, `initial_engaged=true`. `jh` 0.01 (0), `jr` 0.02 (0), `dog`, `m` 0.5 kg, `fs`. τ_H = `SineWave(; amplitude=8, angular_frequency_rad_s=4π)`. F = `Constant(0)` | 1 s | 7 | 1.2e-9 |

- 계단 합은 040 `add_steps!`와 같다 (`Sum(ones(n))`, `Step(시각, 0, 크기; zero_crossing=true)`, 이름 `<신호>_<k>`).
- 출력: [ω_H, ω_R, T, X] (회로망 출력 1, 3, 5, 6행). 기록 101개.
- FC1: 미끄러짐 (λ 늘어남) → 잠김 → 토크 계단으로 풀림 → 다시 잠김 → λ 줄어 (2.4 s) → 풂. FC2: 막힘 (Δω > 5) → 결합·미끄러짐·잠김 → 앞 멈춤 → 빼냄 (λ 줄어 풀림)·뒤 멈춤 → 구동 토크 → 다시 결합 (미끄러짐 → 잠김). FC3: 처음 잠김, 음의 방향, 사인 토크로 풀림과 잠김을 되풀이 (λ = 2/7 고정).
- FC1의 사건 수는 rtol마다 10~12다 (λ → 0인 2.4 s 둘레에서 반올림 토크로 생기는 잠김·풀림). B3는 rtol 1e-10만 검사한다.
- 기준해 (`reference.jl`): 손 미분식, 감시 함수 이분법, 걸음 시작의 모드 정리, 계단·램프 꺾임 시각 나누기. 128비트 BigFloat 고정 간격 RK4, 기록 간격당 FC1 1000, FC2 4000, FC3 1000걸음과 그 2배, 4배의 두 단계 외삽 (두 단계 차이 X 2.3e-18, ω 8e-21). 사건 수는 세 간격에서 같다 (FC1 8, FC2 12, FC3 7. 회로망 사건만).
- 파일: `benchmarks/data/friction_dog_clutch_reference_<FC1, FC2, FC3>.csv`, `benchmarks/data/simscape_friction_dog_clutch_<FC1, FC2, FC3>.csv` (열 t_s, w_h, w_r, torque, x).

### 검은 상자 시험 재현 (B4, `friction_probe_<이름>.csv`, 1001 기록, 열 t_s, torque, x, w_h, w_r)

PS 시험 모델 (시제품 `friction_probe`): `jh` (a, J_H 1, ω_H0), `jr` (b, J_R 2), `th` (a − 기준, 입력 1 = τ 신호), `ts` (a − h), `dog` (h − b, PS, 입력 2 = z 신호), `sh` (a), `sr` (b). 블록 `net`, `tau`, `z`. 신호: 상수 `Constant`, 램프 `Ramp(; slope)`, 늦은 램프 `Ramp(; slope, start_time_s, initial_output)`.

conserving 시험 모델 (시제품 `conserving_probe`): `jh` (a, 1, ω_H0 기본 10), `jr` (b, 2), `th`, `ts`, `dog` (h − b − s), `m` (s, 0.5 kg), `fs` (s − 기준), `sh`, `sr`. 블록 `net`, `tau` (`Constant(τ_H)`), `f1` (`Step(0, 0, F1; zero_crossing=true)`), `f2` (`Step(t2, 0, F2; zero_crossing=true)`), `f` (`Sum([1, 1])`).

출력 1행 T, 2행 X, 3행 ω_H, 5행 ω_R. 클러치는 T_max 1000 (기본값).

| 이름 | 연결 | 시험 모델 값 | 클러치 | 시간 | 시험하는 것 |
|---|---|---|---|---|---|
| G1 | PS | ω_H0 10, z 0.013 | 기본값 | 0.1 s | 미끄러짐 뒤 잠김 |
| G3 | PS | τ 램프 1000 N·m/s, z 0.0075 | 기본값 | 0.5 s | 정지 한계 1.1 tK로 풀림 |
| G5 | PS | ω_H0 10, z 램프 0.01 m/s | 기본값 | 1.5 s | 결합하며 잠김 |
| G6 | PS | τ 100, z = 0.0075에서 0.1 s부터 −0.001 m/s | 기본값 | 1.5 s | λ가 줄어 풀림 |
| H1 | conserving | F1 50 | 기본값 | 0.2 s | 링 점성, 미끄러짐 토크 (u), 잠김, 앞 멈춤 |
| H2 | conserving | F1 −50 | 기본값 | 0.2 s | 뒤 멈춤 |
| H5 | conserving | F1 50 | ω_e 1 | 0.2 s | 속도 막힘 |
| H6 | conserving | F1 50, F2 −100, t2 0.1 | 기본값 | 0.2 s | 빼냄 |
| H9 | conserving | F1 100 | k_t 1e4, c_t 10 | 0.3 s | 앞 멈춤 침투 |
| B1 | conserving | τ_H −50, F1 50 | ω_e 1 | 0.4 s | 막힘에서 결합 |
| B2 | conserving | ω_H0 0.5, τ_H 100 | ω_e 1, X(0) 5 mm | 0.1 s | 반쯤 들어간 링이 밀려남 |

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/friction_dog_clutch.jl`: `FrictionDogClutch{L} <: FrictionClutch`. 위 법칙, 모드, 감시 함수, Jacobian, 검사. docstring에 식, 모드, 단위를 쓴다. 내보낸다. 생성자 키워드와 기본값 (Simscape 기본값, SI):
   - `shift_linkage=:ps` (`:ps` 또는 `:conserving`, `BacklashDogClutch`와 같은 오류)
   - `max_torque_N_m=1000`, `mean_radius_m=0.05`, `ring_hub_gap_m=0.003`, `tooth_height_m=0.01`, `engagement_overlap_m=0.003`, `initial_engaged=false` (Bool)
   - `back_stop=true`, `stop_stiffness_N_m=1e6`, `stop_damping_N_s_m=1e3`, `linkage_viscous_N_s_m=100`, `engagement_speed_rad_s=Inf`, `direction=:positive`, `initial_position_m=0` (conserving만 쓴다)
   - 파일 머리 주석과 모드 상수에 위 "모드와 감시 함수"를 요약한다. 검사 도우미는 `backlash_dog_clutch.jl`의 것을 쓴다.
   - `FrictionClutch`의 일반 메서드 (`evaluate!`, `guards!`, `next_mode` 5인자, `settled_mode`, `velocity_reset`, `reset_free_mode`, `reset_probe_mode`, `mode_after_reset`, `initial_mode`, `component_guards`, `guard_directions`, 포트·입력·상태·출력 수)를 이 타입에 맞게 재정의한다 (`ConeClutch{:conserving}`처럼). `torque_limits`는 쓰지 않는다. 032의 3인자 `next_mode(::FrictionClutch, mode, guard)`, `clutch_slip`, `CLUTCH_FREE_MODE`, `CLUTCH_PROBE_MODE`는 그대로 쓴다. 기존 `FrictionClutch` 코드는 바꾸지 않는다.
2. CLI (`network_case.jl`): `DOG_CLUTCH_COMPONENTS`에 `clutch=(FrictionDogClutch, (...))`를 넷째로 더한다. 키 (Simscape 이름 → 키워드): `shift_linkage` → `shift_linkage` (기존 `Symbol(value)` 분기), `max_torque` → `max_torque_N_m`, `radius` → `mean_radius_m`, `ring_hub_gap` → `ring_hub_gap_m`, `tooth_height` → `tooth_height_m`, `engagement_overlap` → `engagement_overlap_m`, `initial_state_engaged` → `initial_engaged`, `back_stop` → `back_stop`, `transl_stiffness` → `stop_stiffness_N_m`, `transl_damping` → `stop_damping_N_s_m`, `visc_fric_transl` → `linkage_viscous_N_s_m`, `engagement_velocity` → `engagement_speed_rad_s` (Inf 허용), `direction` → `direction`, `init_pos` → `initial_position_m`. conserving은 마디 셋이다.
3. 예제 `examples/system/friction_dog_clutch.toml`: 모델 **FC2** (fixture와 같은 부품, 같은 순서, 같은 이름). method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 100. 예제를 모두 도는 기존 검사 셋을 확인한다: `bench_system_speed.jl` 이름 목록에 `friction_dog_clutch`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값", `sparse_network.jl`.
4. 공용 파일 `benchmarks/friction_dog_clutch_fixtures.jl`: 모듈 `FrictionDogClutchFixtures`. FC1~FC3 (`build_friction_dog_clutch_system(name; linear_solver=:auto)`), 검은 상자 시험 11개 (`build_friction_probe_system(name)`, 위 B4 표), 시험 모델 조립 함수 (`friction_ps_probe_system(clutch; ...)`, `friction_conserving_probe_system(clutch; ...)`), 출력 행 [1, 3, 5, 6], 기준·Simscape·시험 CSV 읽기, 상대 오차, 끝 시각, 사건 시각 빼기 도우미. 040 `modal_dog_clutch_fixtures.jl`과 같은 구조.
5. 속도 측정 `benchmarks/compare/friction_dog_clutch_work_precision.jl`: 문제 FC1~FC3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 201줄. 자동 절대 허용치는 끈다. `modal_dog_clutch_work_precision.jl`과 같은 구조 (최대 걸음 도우미는 없다).
6. `alternating_timing.jl`의 `MEASUREMENTS`에 `"friction_dog_clutch"`: Nuri 스크립트 `friction_dog_clutch_work_precision.jl`, MATLAB 함수 `simscape_friction_dog_clutch_timing`, 쌍 셋 (dopri5/ode45, bdf/ode15s, ndf/ode15s), 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.
7. 데이터 파일 (검수 에이전트가 미리 넣었다): `friction_dog_clutch_reference_<FC1, FC2, FC3>.csv`, `simscape_friction_dog_clutch_<FC1, FC2, FC3>.csv`, `friction_probe_<G1, G3, G5, G6, H1, H2, H5, H6, H9, B1, B2>.csv`.

## 단위 테스트 (`packages/NuriNetwork/test/friction_dog_clutch.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다. "PS 시험 모델", "conserving 시험 모델"은 위 B4의 시험 모델이다 (클러치 T_max 1000).

1. 인터페이스:
   - PS (`FrictionDogClutch()`): 포트 2 (회전, 회전), 입력 1, 출력 1, 상태 0, 내부 미지수 1, 감시 함수 7, 방향 (1, 1, 1, 1, 1, 1, 0), `is_linear` true, 처음 모드 23 ((c 2, zone 2, speed 1)), `initial_engaged=true`이면 21.
   - conserving: 포트 3 (회전, 회전, 직선), 입력 0, 상태 1, `initial_states` = [X0]. 처음 모드: X0 0 → 23, X0 0.004 → 33, X0 0.008 → 43, X0 0.0131 → 53, (`back_stop=false`, X0 0) → 23, (`direction=:negative`, X0 −0.008) → 43.
   - 인코드·디코드: (c −1, zone 5, speed 3) ↔ 150, (c 3, zone 1, speed 2) ↔ 64, (c 0, zone 4, speed 1) ↔ 41. 왕복이 같다.
2. 검사 오류: T_max 0, T_max −1, T_max Inf, T_max NaN, R_m 0, gap 0, h 0, ov 0, ov = h, ov > h, `shift_linkage=:foo`, `initial_engaged=1`. conserving만: k_t 0, c_t 0, c_t −1, b −1, ω_e 0, ω_e −1, ω_e NaN, X0 −0.001, X0 0.0131, (`back_stop=false`, X0 −0.001), (`direction=:negative`, X0 0.005), `direction=:up`, `back_stop=1`. 오류가 아닌 것: PS에서 k_t 0과 c_t 0, conserving b 0, ω_e Inf, X0 = gap + h, (`:negative`, X0 −0.008).
3. PS 해석해 (PS 시험 모델):
   - G1 (ω_H0 10, z 0.013): 첫 회로망 사건 (잠김) 시각 10/1500 (1e-9). T(0.005) = 1000 (1e-9). T(0.1) = 0 (1e-9).
   - G2 (ω_H0 10, z 0.0075): T(0.01) = 1000 · 1.5/7 (1e-9), 잠김 사건 시각 10 / (1.5 · 1000 · 1.5/7) (1e-9).
   - G3: 풀림 사건 시각 = 1.1 · (1000 · 1.5/7) · 1.5 / 1000 (1e-9). T(0.5) = 1000 · 1.5/7 (1e-9).
   - G6: 풀림 사건 시각 = 0.1 + (0.0075 − z_u)/0.001, z_u = 0.006 + 0.007 · (200/3)/1100 (1e-8). X = z (1e-15).
4. conserving 해석해 (conserving 시험 모델):
   - H1: X(0.01) = 0.5 · 0.01 − 0.0025 (1 − e^(−2)) (1e-10, 3 mm 전). X(0.2) = 0.013 + 50/1e6 (1e-10). ω_H(0.2) = ω_R(0.2) = 10/3 (1e-9).
   - H2: X(0.2) = −50/1e6 (1e-12). H5: X(0.2) = 0.003 + 50/1e6 (1e-10), 모든 기록의 T = 0. H9: X(0.3) = 0.023 (1e-9).
   - 거울: H1을 `direction=:negative`, F1 −50으로 돌리면 X는 부호만 반대, ω와 T는 같다 (1e-12).
5. 모드 정리 결함 회귀 (시제품의 처음 판이 틀린 경우): FC1을 BDF rtol 1e-8 (atol 1e-11)과 NDF rtol 1e-6 (atol 1e-9)으로 풀면 기준해 상대 오차가 각각 1e-7, 2e-5 이하다 (시제품 2.73e-8, 3.40e-6. 고치기 전 1.50, 2.0). 같은 풀이가 오류 없이 끝난다.
6. FC1~FC3 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 FC1 11, FC2 15, FC3 7.
7. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): FC1~FC3 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음.
8. Jacobian (conserving, `LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:7)`, `NetworkPoint(z, x, Float64[], 0.0)`, z = [ω_H, ω_R, v_S, τ], x = [X]): `evaluate!`의 J를 z에 대한 중앙 차분 (간격 1e-7 max(1, |z_i|))과 비교한다 (|J − 차분| ≤ 1e-6 max(1, max|J|)). z = [0.7, 0.2, 3e-4, 0.3], 모드와 X: (c 1, zone 4) X 0.008, (c −1, zone 4) X 0.008, (c 0, zone 4) X 0.008, (c 2, zone 2) X 0.001, (c 1, zone 1) X −0.001, (c 1, zone 5) X 0.0131, (c 1, zone 3, speed 2, ω_e 0.1) X 0.004, (c 3, zone 3, speed 1) X 0.004. `direction=:negative` (X −0.008)로 (c 1, zone 4).
9. CLI: 예제 (FC2)가 fixture FC2 (DOPRI5 rtol 1e-8, atol 1e-11)와 `==`. CLI 키 (`model = "clutch"`)가 API 부품과 같은 결과를 낸다 (FC1과 FC3, 사례 글). `model = "rigid"`는 오류 ("unknown Dog Clutch model rigid; available: twomode, backlash, dynamicmodal, clutch"). `model = "clutch"`에서 `thermal_port` 키는 오류다.

## 벤치마크 (`benchmarks/bench_friction_dog_clutch.jl`, `run.jl`이 자동으로 찾는다)

줄 `FRICTION_DOG_CLUTCH <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`. 상대 오차는 네 출력마다 (최대 절대 차이 / 기준 최대 크기)의 최대다 (기준 최대가 0이면 1로 나눈다). B4 줄은 `FRICTION_PROBE <이름> <방법> torque=<최대 절대 차이> x=<…> w=<ω_H, ω_R의 최대 절대 차이> skipped=<뺀 기록 수> events=<사건 수>`.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ FC1 3e-9, FC2 2e-7, FC3 2e-8 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 FC1 11, FC2 15, FC3 7 |
| B4 검은 상자 시험 | 11개 × DOPRI5, BDF (rtol 1e-10, atol 1e-13, `n_steps` 1000). Nuri 사건 시각과 1e-9 s 안의 기록은 뺀다 (039, 040과 같다). 최대 절대 차이 ≤ 아래 표, 사건 수 = 아래 표, 뺀 기록 수 ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| FC1 | 2e-7, 4e-9, 4e-11 | 7e-6, 9e-8, 1e-9 | 2e-5, 9e-8, 2e-9 |
| FC2 | 6e-6, 3e-8, 2e-10 | 2e-4, 3e-6, 9e-8 | 1e-4, 4e-6, 9e-8 |
| FC3 | 8e-6, 2e-7, 2e-9 | 3e-5, 6e-7, 2e-8 | 2e-5, 6e-7, 2e-8 |

시제품 측정 (자동 절대 허용치 꺼짐, `measure.jl`):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| FC1 | 3.34e-8, 1.09e-9, 1.27e-11 | 2.10e-6, 2.73e-8, 3.03e-10 | 3.40e-6, 2.98e-8, 6.65e-10 |
| FC2 | 1.99e-6, 7.44e-9, 4.49e-11 | 3.41e-5, 8.96e-7, 2.96e-8 | 3.31e-5, 1.04e-6, 2.75e-8 |
| FC3 | 2.40e-6, 4.07e-8, 3.49e-10 | 9.15e-6, 1.99e-7, 4.27e-9 | 6.51e-6, 1.86e-7, 3.96e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): FC1 1.50e-10/3.47e-10/6.85e-10, FC2 2.66e-8/5.62e-8/5.41e-8, FC3 1.22e-9/4.90e-9/4.59e-9.

B4 한계 (시제품 측정 최대 (DOPRI5와 BDF)의 3배를 유효 숫자 1개로 올림. 토크는 1e-10, X와 ω는 1e-12보다 작게 하지 않는다. 시험 CSV는 유효 숫자 15개라 토크 1000 둘레에서 5e-11이 기록 정밀도다):

| 이름 | 토크 | X | ω | 사건 | 뺀 기록 | 시제품 (DOPRI5 / BDF) 토크, X, ω |
|---|---|---|---|---|---|---|
| G1 | 2e-10 | 1e-12 | 1e-12 | 1 | 0 | 5.0e-11 / 5.0e-11, 0 / 0, 2.8e-13 / 2.3e-13 |
| G3 | 2e-10 | 1e-12 | 2e-8 | 1 | 0 | 5.0e-11 / 5.0e-11, 0 / 0, 5.6e-9 / 7.8e-10 |
| G5 | 2e-10 | 1e-12 | 8e-11 | 4 | 2 | 5.1e-11 / 5.1e-11, 1.7e-18, 1.8e-11 / 2.4e-11 |
| G6 | 2e-10 | 1e-12 | 4e-8 | 2 | 0 | 5.0e-11 / 5.0e-11, 8.7e-19, 3.8e-9 / 1.0e-8 |
| H1 | 7e-7 | 7e-12 | 3e-9 | 4 | 0 | 9.0e-9 / 2.2e-7, 5.9e-13 / 2.3e-12, 6.9e-11 / 6.7e-10 |
| H2 | 1e-10 | 1e-12 | 5e-12 | 0 | 0 | 0 / 0, 5.1e-14 / 1.2e-13, 0 / 1.6e-12 |
| H5 | 1e-10 | 5e-12 | 6e-12 | 1 | 0 | 0 / 0, 2.4e-13 / 1.5e-12, 0 / 2.0e-12 |
| H6 | 7e-7 | 2e-11 | 3e-9 | 9 | 1 | 9.0e-9 / 2.2e-7, 1.5e-12 / 4.5e-12, 6.9e-11 / 6.7e-10 |
| H9 | 2e-6 | 3e-11 | 7e-8 | 4 | 0 | 1.5e-7 / 3.9e-7, 1.2e-12 / 8.9e-12, 2.3e-8 / 1.0e-9 |
| B1 | 7e-7 | 5e-12 | 2e-9 | 5 | 1 | 6.3e-9 / 2.2e-7, 9.0e-13 / 1.6e-12, 1.8e-11 / 4.2e-10 |
| B2 | 1e-10 | 2e-11 | 2e-12 | 2 | 1 | 0 / 0, 1.0e-12 / 4.0e-12, 9.8e-14 / 6.0e-13 |

conserving의 토크 차이가 큰 이유: 미끄러짐 토크 λ(X) T_max의 기울기가 1000/0.007 = 1.4e5 N·m/m라 X 차이 1e-12가 1.4e-7이 된다.

## 시험 속도 판정 (검수 에이전트, 2026-12-03, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`, 자동 절대 허용치 꺼짐), MATLAB은 `simscape_friction_dog_clutch_timing.m`이다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| FC1 | 0.031 / 0.033 | 0.047 / 0.061 | 0.047 / 0.059 |
| FC2 | 0.092 / 0.13 | 0.21 / 0.30 | 0.21 / 0.29 |
| FC3 | 0.031 / 0.036 | 0.042 / 0.081 | 0.040 / 0.082 |

판정: 합격 (최대 0.30). 구현은 시제품보다 느려지면 안 된다 (모드 인코드·디코드에서 할당 금지, `evaluate!`에서 배열을 만들지 않는다). 최대가 0.7 이하이므로 검수의 번갈아 측정은 3회차다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~9, 벤치마크 B1~B4 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `friction_dog_clutch_work_precision.jl`이 CSV를 쓴다 (201줄). 속도 판정은 검수 에이전트가 한다.

## 기존 테스트 변경

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/backlash_dog_clutch.jl` 364~365행 | `model = "clutch"`은 오류 "unknown Dog Clutch model clutch; available: twomode, backlash, dynamicmodal" | `model = "rigid"`은 오류 "unknown Dog Clutch model rigid; available: twomode, backlash, dynamicmodal, clutch" | clutch가 이제 지원된다 (`clutch`는 Simscape의 Friction clutch approximation 이름이다, 040 문제 0.12) |
| `packages/NuriNetwork/test/dog_clutch.jl` 190~191행 | `model = "clutch"`은 오류 | `model = "rigid"`은 오류 | 같은 이유 |
| `packages/NuriNetwork/test/modal_dog_clutch.jl` 309~310행 | `model = "clutch"`은 오류 (같은 오류 문장) | `model = "rigid"`, 문장은 위 첫 행과 같다 | 같은 이유 |

기준값과 허용 오차는 바꾸지 않는다.

## 범위 밖

- 열 포트 (`thermal_port = model`: 온도 표의 max_torque, 열 질량): 하지 않는다 (032~040과 같다).
- Synchronizer, Double-Sided Synchronizer: 다음 작업 (042).
- 기존 마찰 클러치의 같은 계열 결함 (041 준비에서 찾음, 다른 작업): `DiscFrictionClutch` 등 문턱 감시 함수가 있는 클러치가 잠긴 채 입력 계단으로 정지 한계를 넘으면 모드 정리가 끝없이 되풀이된다 (압력 2e5 상수, 토크 계단 → "network modes did not settle"). 032 3인자 `next_mode`의 반올림 미끄럼 방향 뒤집기. NuriODE 재시작 δ 안의 교차를 잃음.
- max_torque = Inf (Simscape는 받는다).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 법칙을 검은 상자 시험으로 정한다 | 문서에 식이 없다. 시제품이 시험 20개를 T 5e-11 (기록 정밀도), X 9e-12, ω 1e-8 이하로 재현한다 | 036~040 |
| `FrictionClutch` 하위 타입, ConeClutch처럼 클러치·연결 모드를 묶는다 | 미끄럼·잠김·되맞춤 규칙이 032와 같다 (G1~G8이 032 규칙 그대로 맞음). 링 법칙은 039와 같다 | 034 |
| PS도 zone을 모드에 둔다 (035 네 번째 감시 함수를 쓰지 않는다) | 문턱 감시 함수 판은 FC1 1.505 s 토크 계단에서 "modes did not settle" (잠김 → 미끄럼 → 감시 4 양수로 다시 잠김 → …). 기존 Disc 클러치에도 같은 결함이 있다 | 이 작업 |
| 미끄럼 모드의 감시 5를 반올림 미끄럼에서 무시한다 | FC1 NDF rtol 1e-6이 잠김 뒤 Δω 7e-15로 방향을 뒤집어 2.0 틀렸다 | 032 `settled_mode`의 1e-12 기준 |
| 사건 뒤 zone 맞춤 | FC1 BDF rtol 1e-8이 같은 순간의 zone 교차를 잃어 1.5 틀렸다 | 039 0.6 (사건 뒤 부호 다시 정함) |
| λ를 [0, 1]로 자른다 | PS는 입력 기울기를 몰라 zone 맞춤의 허용 거리 규칙을 쓸 수 없다. 잘못된 zone에서도 음의 한계를 막는다 | 이 작업 |
| radius를 검사만 한다 | Simscape가 0을 거부하지만 결과에 쓰지 않는다 (F7, H4) | 039 PS의 conserving 매개변수 |
| 예제는 FC2와 DOPRI5 | conserving 키를 가장 많이 쓰고 막힘, 결합, 멈춤, 빼냄을 모두 쓴다 | 039, 040 |
| B1, B2, B4 한계는 측정의 3배 | 023~040과 같은 규칙 | 040 |
