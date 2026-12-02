# 040 — Simscape Driveline Dog Clutch (Dynamic modal)와 충격량 되맞춤 경로

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/038-dog-clutch.md`(Dog Clutch Two-mode, 잠김 충격량 되맞춤), `docs/tasks/039-backlash-dog-clutch.md`(형식, CLI 표 `DOG_CLUTCH_COMPONENTS`), `docs/tasks/031-hard-stop-impact.md`(충돌 멈춤 `:impact`, 떠날 때 ±v_tol, 충격량 되맞춤 `impulse_reset!`), `docs/tasks/032-driveline-clutches.md`(C6의 최대 걸음)를 읽는다. 참고: `prototypes/040-dog-clutch-modal/notes.md`(검은 상자 시험 결과), `prototypes/040-dog-clutch-modal/dm_prototype.jl`(시제품 부품 `DogModalP`와 되맞춤 경로 `@eval` 패치, 시험 모델 `modal_probe`, `MODAL_CASES`), `prototypes/040-dog-clutch-modal/dm_models.jl`(시험 모델 `build_md_system`, `md_method`), `prototypes/040-dog-clutch-modal/reference.jl`(BigFloat 기준해), `prototypes/040-dog-clutch-modal/measure.jl`(B1~B4 측정), `prototypes/040-dog-clutch-modal/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_modal_dog_clutch.m`(Simscape 시험 모델 MD1~MD3), `benchmarks/matlab/simscape_modal_dog_clutch_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 삼항 연산자, `@eval` 패치, 전역 `Ref`). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~039의 규칙은 그대로 둔다.

## 목표

1. Dog Clutch의 Dynamic modal 모델을 회로망 부품 `ModalDogClutch`로 더한다. 변속 연결은 conserving (직선 보존 포트)만이다 (Simscape도 이 모델에서 `shift_linkage`를 무시한다, 시험 C16).
2. 한 부품이 두 곳에서 속도를 되맞출 수 있도록 충격량 되맞춤에 경로 (channel)를 더한다. 기본 경로 1은 지금 동작과 같다 (기존 결과는 문자까지 같다).
3. 시험 모델 MD1~MD3를 독립 기준해와 Simscape에 비교하고, Simscape 검은 상자 시험 8개를 재현하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Dog Clutch "Dynamic modal" (R2026a `dog_clutch.sscp` 암호화, 문서 `sdl/ref/dogclutch.html`, 열 포트 없음)

법칙은 검은 상자 시험으로 정했다 (`notes.md`, 시험 N1~N7, Q1~Q7, S1~S6, U1~U4, C1~C16). 기호:

- w = `engagement_threshold_rad_s` (Simscape `w_threshold`), gap = `ring_hub_gap_m`, h = `tooth_height_m`, ov = `engagement_overlap_m`.
- b_e = `engaged_viscous_N_s_m` (`engaged_fric_transl`), b_d = `disengaged_viscous_N_s_m` (`disengaged_fric_transl`).
- v_tol = `velocity_tolerance_m_s` (`v_tol`), f_tol = `force_tolerance_N` (`f_tol`).
- k_b = `block_stiffness_N_m` (`engagement_block_stiffness`), c_b = `block_damping_N_s_m` (`engagement_block_damping`).
- dir = +1 (`direction = :positive`) 또는 −1 (`:negative`), `back_stop`, X(0) = `initial_position_m` (`init_pos`).
- Simscape의 `engagement_velocity`는 이 모델에서 효과가 없다 (시험 N7). Nuri에는 두지 않는다.

포트, 미지수, 상태:

- 포트 H (1번), R (2번) 회전, S (3번) 직선 (한 포트, 땅 기준, `BacklashDogClutch{:conserving}`과 같다). 입력 없음.
- 상태 X [m] 하나: X′ = v_S. 처음 값 X(0). 출력 X [m] 하나.
- 내부 미지수 둘: τ [N·m] (H에 −τ, R에 +τ를 주는 흐름. `DogClutch`와 같은 부호), q [N] (링 멈춤 반력, S 흐름에 더한다).
- 결합 좌표 u = dir · X [m], u′ = dir · v_S. 속도 차 Δω = ω_H − ω_R [rad/s].

회전 법칙 (rot 부분):

    잠김 (1):  Δω = 0          (강체, 토크 제한 없음)
    풂   (2):  τ = 0
    시험 (3):  τ = −1          (충격량 되맞춤 계산에서만)

- 결합 순간 Δω = 0으로 각운동량 보존 충격을 준다 (시험 N3, N7: ω_H0 0.3, J 0.01/0.02 → 0.1). 038 `DogClutch`의 되맞춤과 같다 (경로 1).
- 잠김 토크 = τ_H J_R / (J_H + J_R) (시험 N6 −0.6667, S6 0.00667).

링 법칙 (ring 부분). S 흐름 = dir · F_u + q:

    F_u = b u′                                      (자유, 접촉, 되맞춤 자유, 되맞춤 시험)
    F_u = k_b (u − gap − ov) + c_b u′               (막힘. 링 점성 b는 없다)
    b = b_e (잠김), b_d (풂과 시험)

    자유와 막힘:  q = 0
    접촉 (뒤, 앞): v_S = 0  (q는 반력)
    되맞춤 자유:  q = 0,  되맞춤 시험: q = 1   (충격량 되맞춤 계산에서만)

- 막힘에서 링 점성이 없다: 시험 Q6 (k_b 1e4, c_b 10)의 6 mm 뒤 가속도에서 감쇠가 9.8 ≈ c_b다. 처음 시제품은 b_d를 더해 X가 4.3e-3 틀렸다.
- 막힘 힘은 양쪽 방향이다 (당기면 u < gap + ov로 들어간다, 시험 N4: −50 N → 5.995 mm, S1: −1000 N → 5.9 mm). 막힘 동안 앞 멈춤은 없다 (Q6: 16.9 mm까지 간다).
- 멈춤은 반발 0인 충돌 멈춤이다 (Q1: 0.52 m/s로 닿고 되튀지 않음, Q4). 닿으면 링 속도를 0으로 되맞추고 접촉 모드로 간다. 반력이 f_tol을 넘어 링을 떼면 링 속도를 ±v_tol로 되맞춘다 (S4: 뒤에서 +0.1, S5: 앞에서 −0.1, Q1, Q2: 시작 v(0) = 0.1). 031 `MechanicalHardStop` `:impact`의 규칙과 같다.
- 뒤 멈춤 u = 0 (`back_stop`일 때만). 앞 멈춤 u = gap + h (잠김일 때만).

전환 (시험 N1~N6, S1~S6, MD3):

- 결합: 풀린 링이 u = gap + ov를 위로 지날 때 |Δω| ≤ w이면 잠김 (충격). 아니면 막힘.
- 막힘에서 결합: |Δω| ≤ w이고 u ≥ gap + ov일 때 (둘 다). MD3: Δω가 띠 안인데 u = 5.8 mm라 Simscape는 막힘에 남는다. 처음 시제품은 u를 보지 않아 0.31 s부터 틀렸다.
- 막힘에서 풂: u < gap (S2).
- 잠김에서 풂: u < gap (S6: 토크가 X = 2.98 mm에서 0이다. 결합은 gap까지 남는다). 잠김이 풀리면 링은 자유다 (앞 접촉에 있었어도).
- 방향 negative는 모든 것의 거울이다 (U1). back_stop false이면 링이 0 아래로 자유롭게 간다 (U2).
- 처음 결합에서 속도 차가 있으면 Simscape는 초기화 충돌 경고와 함께 두 속도의 평균을 준다 (U3, U4, N5: 0.15). 물리 법칙이 아니라 초기화 결과로 보고, Nuri는 운동량 보존을 쓴다 (038과 같다). 시험 모델은 이 경우를 쓰지 않는다.

Simscape 검사 (시험 C1~C16). 모든 값은 유한해야 한다 (w는 Inf 허용, NaN 오류):

- w > 0, gap > 0, ov > 0, ov < h, k_b > 0, c_b > 0, b_e ≥ 0, b_d ≥ 0, v_tol ≥ 0 (0 허용), f_tol ≥ 0, 0 ≤ dir · X(0) ≤ gap + h.

### 모드와 감시 함수 (시제품 `dm_prototype.jl`, 번호는 이 명세를 따른다)

모드는 정수 하나다: mode = rot + 3 (ring − 1), 1 ≤ mode ≤ 24.

- rot: 1 잠김, 2 풂, 3 시험.
- ring: 1 자유, 2 뒤 접촉, 3 앞 접촉, 4 막힘 (Δω > w), 5 막힘 (|Δω| ≤ w, u < gap + ov라 아직 결합 못 함), 6 막힘 (Δω < −w), 7 되맞춤 자유, 8 되맞춤 시험.
- 디코드: rot = mod(mode − 1, 3) + 1, ring = div(mode − 1, 3) + 1. 인코드·디코드 도우미를 한 곳에 둔다.

감시 함수 7개, 방향 모두 +1. 모든 감시 함수를 −1로 채운 뒤 아래에서 쓰는 것만 덮어쓴다:

| 모드 | 감시 함수 |
|---|---|
| ring 1, rot ≠ 1 (풀린 자유) | g1 = u − gap − ov. g2 = −u (back_stop일 때만) |
| ring 1, rot 1 (잠긴 자유) | g2 = u − gap − h. g7 = gap − u |
| ring 2 (뒤 접촉) | g3 = dir · q − f_tol |
| ring 3 (앞 접촉) | g3 = −dir · q − f_tol. g7 = gap − u |
| ring 4 | g4 = gap − u. g5 = w − Δω |
| ring 5 | g4 = gap − u. g1 = u − gap − ov. g5 = Δω − w. g6 = −Δω − w |
| ring 6 | g4 = gap − u. g6 = w + Δω |

- 속도 띠의 쪽 (ring 4, 5, 6)을 모드에 두는 이유: min(w ∓ Δω, u − gap − ov) 하나로 감시하면 링이 6 mm 둘레에서 떨 때 빈 사건이 9~11개 생겼다 (N1, N2, N4, S1).
- 접촉 반력의 부호는 시험 S4, S5로 확인했다.

`velocity_reset(component, mode, guard, view, point)`는 아래 순서로 첫 조건이 맞는 4개 값 (새 모드, 목표 속도, 맞춤 위치, 경로)을 돌려준다. 맞는 것이 없으면 `nothing`이다. rate = u′ = dir · v_S:

1. ring 1, rot ≠ 1, 감시 1, |Δω| ≤ w → ((rot 1, ring 1), 0, `nothing`, 1).
2. ring 4 또는 6, 감시 5 또는 6, u ≥ gap + ov → ((1, 1), 0, `nothing`, 1).
3. ring 5, 감시 1 → ((1, 1), 0, `nothing`, 1).
4. ring 1, rot ≠ 1, 감시 2, rate < 0 → ((rot, 2), 0, 0.0, 2).
5. ring 1, rot 1, 감시 2, rate > 0 → ((rot, 3), 0, dir (gap + h), 2).
6. ring 2, 감시 3 → ((rot, 1), dir · v_tol, 0.0, 2).
7. ring 3, 감시 3 → ((rot, 1), −dir · v_tol, dir (gap + h), 2).

- 4, 5의 rate 조건과 6, 7의 위치 맞춤 이유: 접촉 중 반올림으로 X가 −4e-19가 되면 떠난 직후 g2 = −u가 이미 양수라 링이 바로 다시 닿았다 (시험 N6, τ_H −1). 떠날 때 위치를 경계에 맞추고, 충돌은 멈춤 쪽으로 움직일 때만 받는다.

`next_mode(component, mode, guard, view, point)` (5인자, `velocity_reset`이 `nothing`일 때):

- ring 1, rot ≠ 1, 감시 1 (결합 못 함) → (rot, 4) (Δω > 0이면), 그 밖 (rot, 6).
- ring 4, 5, 6, 감시 4 → (rot, 1).
- ring 4 또는 6, 감시 5 또는 6 (u < gap + ov) → (rot, 5).
- ring 5, 감시 5 → (rot, 4). ring 5, 감시 6 → (rot, 6).
- 감시 7 → (2, 1).
- 그 밖: 모드를 바꾸지 않는다.

그 밖의 함수:

- `initial_mode`: back_stop이고 dir · X(0) ≤ 0이면 (2, 2) = 5, 그 밖 (2, 1) = 2. 시작 모드 정리가 나머지를 맞춘다 (예: X(0) 13 mm이면 감시 1 → 잠김 충격, 그다음 링이 앞 멈춤에 닿는다).
- `resets_while_settling` true (038과 같다). `is_linear` true. `resolves_after_reset`, `mode_after_reset`은 기본값.
- `reset_free_mode(c, mode, channel)`: 경로 1이면 (rot 2, ring 그대로), 경로 2이면 (rot 그대로, ring 7). `reset_probe_mode(c, mode, channel)`: 경로 1이면 (3, ring 그대로), 경로 2이면 (rot 그대로, 8). 2인자 판은 경로 1이다.
- `reset_channel_velocity(c, channel, view, point)`: 경로 1이면 Δω, 경로 2이면 v_S (포트 3의 across). `reset_channel_state(c, channel)`: 1 (두 경로 모두 상태 X).

### 충격량 되맞춤 경로 (`component_interface.jl`, `impulse_reset.jl`)

지금 `impulse_reset!`은 포트 1 − 2의 상대 속도와 상태 1의 위치 맞춤만 다룬다. Dynamic modal은 회전 잠김 (포트 H − R, 각운동량)과 링 멈춤 (포트 S − 땅, 링 운동량) 두 곳에서 되맞춘다. 경로를 더한다:

- `velocity_reset`의 요청은 3개 또는 4개 값이다. 넷째 값이 경로 (정수)다. 3개이면 경로 1이다.
- 새 공개 함수 (docstring, export):
  - `reset_channel_velocity(component, channel, view, point)`: 그 경로의 상대 속도. 기본값 `across_difference(point, view)`.
  - `reset_channel_state(component, channel)`: 맞춤 위치를 넣을 부품 상태 번호. 기본값 1.
  - `reset_free_mode(component, mode, channel)`: 기본값 `reset_free_mode(component, mode)`.
  - `reset_probe_mode(component, mode, channel)`: 기본값 `reset_probe_mode(component, mode)`.
- `impulse_reset!`은 경로를 읽어 위 네 함수를 쓴다 (시제품 패치와 같다). 다른 계산 순서는 바꾸지 않는다 (기존 결과가 문자까지 같아야 한다).
- `velocity_reset`의 docstring에 넷째 값을 적는다.

### 시험 모델 (`dm_models.jl`, `simscape_modal_dog_clutch.m`, 2026-12-03, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

공통: 클러치 매개변수는 따로 적지 않으면 기본값이다 (w 5 rpm, gap 3 mm, h 10 mm, ov 3 mm, b_e 100, b_d 50, v_tol 0.1, f_tol 0.001, k_b 1e7, c_b 300, back_stop 켬). 토크 센서 `ts`는 관성 H 마디 a와 클러치 H 마디 h 사이다. 부품 순서와 이름은 시제품 `build_md_system`과 같다: `sh` (a), `sr` (b), `jh`, `jr`, 감쇠들, `th` (a − 기준, 입력 1), `ts` (a − h), `dog` (h − b − s), `m` (s), `fs` (s − 기준, 입력 2).

| 모델 | 구성 | 시간 | 사건 (Nuri, 블록 사건 포함) | Simscape 대 기준해 |
|---|---|---|---|---|
| MD1 | `jh` 0.05 (a, 20 rad/s), `jr` 0.1 (b), `dh` 0.05 (a − 기준), `dr` 0.1 (b − 기준), `dc` 2 (a − b). τ_H = 계단 0.5 s +2, 2.5 s −2. `m` 1 kg. F = 계단 0 s +40, 1.0 s −100, 2.0 s +120 | 4 s | 12 | 2.2e-8 |
| MD2 | `dog` (direction negative, X(0) −13 mm). `jh` 0.02 (a, 5), `jr` 0.04 (b, 5), `dr` 0.3 (b − 기준). τ_H = `SineWave(; amplitude=1.5, angular_frequency_rad_s=3π)`. `m` 0.5 kg. F = −30 + 계단 0.5 s +45, 0.56 s −45, 1.0 s +90 | 2 s | 7 | 9.3e-10 |
| MD3 | `dog` (back_stop false, k_b 1e5, c_b 50, X(0) 1 mm). `jh` 0.01 (a, 3), `jr` 0.01 (b), `dc` 0.05 (a − b). τ_H = 0.04. `m` 0.2 kg. F = `SineWave(; amplitude=30, angular_frequency_rad_s=4π)` | 1 s | 6 | 1.6e-10 |

- 계단은 `Step(시각, 0, 크기; zero_crossing=true)` 블록을 `Sum(ones(n))`으로 더한다 (시제품 `add_steps!`, 이름 `<신호>_<k>`). MD2의 F는 `Constant(-30)` (`fbase`)과 계단 합 (`fstep`)을 `Sum([1, 1])` (`f`)로 더한다.
- 출력: [ω_H, ω_R, T, X] (회로망 출력 1, 3, 5, 6행). 기록 101개.
- MD1: 막힘 → 결합 (속도 차 감소) → 앞 멈춤 → 앞에서 떠남, 풂, 뒤 멈춤 → (구동 토크로 속도 차) 막힘 → 결합. MD2: 처음 결합과 앞 멈춤, 결합 안에서 앞 멈춤을 떠나 되돌아옴, 1.0 s에 풂, 뒤 멈춤, 음의 방향. MD3: 막힘 진동, 막힘에서 풂, 음의 위치 (뒤 멈춤 없음), 막힘에서 결합 (u 조건), 앞 멈춤, 앞에서 떠남과 풂.
- **MD3의 최대 걸음:** 링이 앞 멈춤에 붙은 동안 상태가 거의 변하지 않아 DOPRI5 걸음이 커진다. 떠남 감시 함수 (g3)는 사인 힘 (입력)에만 기대므로 한 걸음 (0.65 → 약 1.0 s)이 교차 두 번을 건너뛰어 양 끝이 모두 음수다 (rtol 1e-7~1e-9에서 0.75 s의 떠남을 놓친다). 032 C6 (`clutch_fixtures.jl`)처럼 MD3에만 `with_maximum_step(method, t_end / 50)`을 준다 (Simulink 기본 최대 걸음과 같다). 일반 고침 (입력에만 기대는 감시 함수)은 다른 작업이다.
- 기준해 (`reference.jl`): 손 미분식, 감시 함수 이분법, 걸음 시작의 모드 정리, 연속 신호는 시각 t, 계단은 걸음 가운데 시각으로 구간을 고른다. 128비트 BigFloat 고정 간격 RK4, 기록 간격당 MD1 4000, MD2 1000, MD3 1000걸음과 그 2배, 4배의 두 단계 외삽 (두 단계 차이 X: MD1 1.6e-14, MD2 1e-19, MD3 1.1e-18).
- 파일: `benchmarks/data/modal_dog_clutch_reference_<MD1, MD2, MD3>.csv`, `benchmarks/data/simscape_modal_dog_clutch_<MD1, MD2, MD3>.csv` (열 t_s, w_h, w_r, torque, x).

### 검은 상자 시험 재현 (B4, `modal_probe_<이름>.csv`, Simscape ode15s RelTol 1e-10, AbsTol 1e-12, 1001 기록)

시험 모델 (시제품 `modal_probe`, 부품 순서와 이름이 같다): `jh` (a, 관성 J_H, ω_H0), `jr` (b, J_R, ω_R0), `th` (a − 기준, 입력 1 = `Constant(τ_H)`), `ts` (a − h), `dog` (h − b − s), `m` (s, 질량), `fs` (s − 기준, 입력 2 = `Step(0, 0, F1; zero_crossing=true)` + `Step(t2, 0, F2; zero_crossing=true)`, `Sum([1, 1])`), `sh` (a), `sr` (b). 출력 1행 T, 2행 X, 3행 ω_H, 5행 ω_R. 기본값: J_H 0.01, ω_H0 0, J_R 0.02, ω_R0 0, τ_H 0, 질량 0.5 kg, F1 0, F2 0, t2 1 s.

| 이름 | 시험 모델 값 | 클러치 | 시간 | 시험하는 것 |
|---|---|---|---|---|
| N3 | ω_H0 0.3, F1 50 | 기본값 | 0.3 s | 결합 충격 (0.1 rad/s), 앞 멈춤 |
| N6 | ω_H0 1, τ_H −1, F1 50 | 기본값 | 0.3 s | 막힘에서 결합, 잠김 토크, 시작 떠남 |
| Q1 | F1 50 | 기본값 | 0.1 s | 시작에서 떠남 (v 0.1), 점성 b_d, b_e, 앞 멈춤 |
| Q4 | F1 −50 | X(0) 5 mm | 0.1 s | 뒤 멈춤 충돌 |
| Q6 | ω_H0 1, F1 50 | k_b 1e4, c_b 10 | 0.1 s | 막힘 스프링 (점성 없음, 앞 멈춤 없음) |
| S2 | ω_H0 1, F1 50, F2 −150, t2 0.3 | k_b 1e4 | 0.5 s | 막힘에서 풂 |
| S4 | F1 −50, F2 100, t2 0.05 | 기본값 | 0.1 s | 뒤 멈춤에서 떠남 (+v_tol) |
| S6 | ω_H0 0.3, τ_H 0.01, F1 50, F2 −100, t2 0.1 | 기본값 | 0.2 s | 앞에서 떠남 (−v_tol), 잠김에서 풂 |

## 구현할 것

1. 되맞춤 경로: 위 "충격량 되맞춤 경로". `component_interface.jl`에 함수 넷 (docstring), `impulse_reset.jl` 고침, `NuriNetwork.jl` export.
2. 새 파일 `packages/NuriNetwork/src/modal_dog_clutch.jl`: `ModalDogClutch`. 위 법칙, 모드, 감시 함수, 되맞춤, 검사. docstring에 식, 모드, 단위를 쓴다. 내보낸다. 생성자 키워드와 기본값 (Simscape 기본값, SI):
   - `engagement_threshold_rad_s=5 * 2π / 60`, `ring_hub_gap_m=0.003`, `tooth_height_m=0.01`, `engagement_overlap_m=0.003`
   - `back_stop=true` (Bool, `BacklashDogClutch`와 같은 오류), `engaged_viscous_N_s_m=100`, `disengaged_viscous_N_s_m=50`
   - `velocity_tolerance_m_s=0.1`, `force_tolerance_N=0.001`, `direction=:positive` (`:positive` 또는 `:negative`, `BacklashDogClutch`와 같은 오류)
   - `block_stiffness_N_m=1e7`, `block_damping_N_s_m=300`, `initial_position_m=0`
   - 파일 머리 주석과 모드 상수에 위 "모드와 감시 함수"를 요약한다.
   - `evaluate!`의 J: τ 행 (잠김 `stamp_across_difference!`, 그 밖 ∂/∂τ = 1), 흐름 (`stamp_internal_flow!`로 H −1, R +1), S 마디 J[S, S] += b 또는 c_b (막힘), J[S, q] = 1, q 행 (접촉 ∂/∂v_S = 1, 그 밖 ∂/∂q = 1). `evaluate!`에서 배열을 만들지 않는다.
3. CLI (`network_case.jl`): `DOG_CLUTCH_COMPONENTS`에 `dynamicmodal=(ModalDogClutch, (...))`를 더한다 (twomode, backlash 다음, 셋째). 키 (Simscape 이름 → 키워드): `w_threshold` → `engagement_threshold_rad_s` (Inf 허용, TOML `inf`), `ring_hub_gap` → `ring_hub_gap_m`, `tooth_height` → `tooth_height_m`, `engagement_overlap` → `engagement_overlap_m`, `back_stop` → `back_stop`, `engaged_fric_transl` → `engaged_viscous_N_s_m`, `disengaged_fric_transl` → `disengaged_viscous_N_s_m`, `v_tol` → `velocity_tolerance_m_s`, `f_tol` → `force_tolerance_N`, `direction` → `direction` (기존 `Symbol(value)` 분기), `engagement_block_stiffness` → `block_stiffness_N_m`, `engagement_block_damping` → `block_damping_N_s_m`, `init_pos` → `initial_position_m`. `shift_linkage` 키는 받지 않는다 (알 수 없는 키 오류). 회로망 마디는 세 개다 (`nodes = ["h", "b", "s"]`).
4. 예제 `examples/system/modal_dog_clutch.toml`: 모델 **MD1** (아래 fixture와 같은 부품, 같은 순서, 같은 이름). 블록 순서와 이름은 시제품 `build_md_system`과 같다: `physical_network` (`net`), `sum` (`tau`), 계단 `tau_1`, `tau_2`, `sum` (`f`), 계단 `f_1`, `f_2`, `f_3`. fixture도 같은 순서다. method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 4, n_steps = 100. 예제를 모두 도는 기존 검사 셋을 확인한다: `bench_system_speed.jl` 이름 목록에 `modal_dog_clutch`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (검수 에이전트가 시제품 MD1~MD3으로 같은 검사를 돌려 끝 값 차이 5.5e-14 이하를 확인했다), `sparse_network.jl`.
5. 공용 파일 `benchmarks/modal_dog_clutch_fixtures.jl`: 모듈 `ModalDogClutchFixtures`. MD1~MD3 (`build_modal_dog_clutch_system(name; linear_solver=:auto)`, 패키지 부품), 풀이법 도우미 `modal_dog_clutch_method(name, method)` (MD3이면 `with_maximum_step(method, 1.0 / 50)`, 그 밖 그대로. 위 "MD3의 최대 걸음"을 docstring에 적는다), 검은 상자 시험 8개 (`build_modal_probe_system(name)`, 위 B4 표), 출력 행 [1, 3, 5, 6], 기준·Simscape·시험 CSV 읽기, 상대 오차, 끝 시각, 사건 시각 빼기 도우미. 039 `backlash_dog_clutch_fixtures.jl`과 같은 구조.
6. 속도 측정 `benchmarks/compare/modal_dog_clutch_work_precision.jl`: 문제 MD1~MD3 (`modal_dog_clutch_method`를 쓴다), dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 3 × 67 = 201줄. 자동 절대 허용치는 끈다 (기본값). `backlash_dog_clutch_work_precision.jl`과 같은 구조.
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"modal_dog_clutch"`: Nuri 스크립트 `modal_dog_clutch_work_precision.jl`, MATLAB 함수 `simscape_modal_dog_clutch_timing`, 쌍 셋 (dopri5/ode45, bdf/ode15s, ndf/ode15s), 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.
8. 데이터 파일 (검수 에이전트가 미리 넣었다): `benchmarks/data/modal_dog_clutch_reference_<MD1, MD2, MD3>.csv`, `benchmarks/data/simscape_modal_dog_clutch_<MD1, MD2, MD3>.csv`, `benchmarks/data/modal_probe_<N3, N6, Q1, Q4, Q6, S2, S4, S6>.csv` (Simscape 검은 상자 시험, 열 t_s, torque, x, w_h, w_r, 1001줄).

## 단위 테스트 (`packages/NuriNetwork/test/modal_dog_clutch.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-13이다. "시험 모델"은 위 B4의 시험 모델이다. 기록 시각은 `n_steps`로 맞춘다.

1. 인터페이스 (`ModalDogClutch()`): 포트 3 (회전, 회전, 직선), 입력 0, 출력 1, 상태 1, 내부 미지수 2, 감시 함수 7, 방향 (1, 1, 1, 1, 1, 1, 1), `is_linear` true, `resets_while_settling` true, `initial_states` = [X0]. 처음 모드: 기본값 5, X(0) 0.008이면 2, `back_stop=false`이면 2, (`direction=:negative`, X(0) 0)이면 5. 모드 인코드·디코드: (rot 1, ring 3) ↔ 7, (2, 5) ↔ 14, (3, 8) ↔ 24, 왕복이 같다.
2. 검사 오류: w 0, w −1, w NaN, gap 0, ov 0, ov = h, ov > h, b_e −1, b_d −1, v_tol −0.1, f_tol −1, k_b 0, c_b 0, X(0) −0.001, X(0) 0.0131, (`direction=:negative`, X(0) 0.008), `direction=:up`, `back_stop=1`, gap Inf, k_b NaN. 오류가 아닌 것: w Inf, b_e 0, b_d 0, v_tol 0, f_tol 0, X(0) = gap + h, (`:negative`, X(0) −0.008).
3. 되맞춤 경로 기본값: `DogClutch()`에서 `reset_free_mode(c, 1, 1) == reset_free_mode(c, 1)`, `reset_probe_mode(c, 1, 1) == reset_probe_mode(c, 1)`, `reset_channel_state(c, 1) == 1`, `reset_channel_velocity(c, 1, view, point) == ω_1 − ω_2` (임의 view와 point). `ModalDogClutch()`: `reset_free_mode(c, 7, 1) == 8` ((1, 3) → (2, 3)), `reset_free_mode(c, 7, 2) == 19` ((1, 7)), `reset_probe_mode(c, 7, 1) == 9`, `reset_probe_mode(c, 7, 2) == 22` ((1, 8)), 경로 2의 `reset_channel_velocity`는 v_S.
4. 해석해 (시험 모델):
   - Q1: X(0.005) = 0.005 − 0.009 (1 − e^(−0.5)) (1e-10). X(0.1) = 0.013 (1e-12). (시작에서 v = 0.1로 떠나고 m v′ = 50 − 50 v.)
   - N3: ω_H(0.3) = ω_R(0.3) = 0.1 (1e-12).
   - N2 (ω_H0 1, F1 50, 0.3 s): X(0.3) = 0.006 + 50/1e7 (1e-10), T(0.3) = 0 (막힘에 남는다).
   - S1 (ω_H0 1, F1 50, F2 −1050, t2 0.1, 0.2 s): X(0.2) = 0.0059 (1e-10).
   - S6: T(0.05) = 0.01 · 0.02 / 0.03 (1e-12). T(0.2) = 0 (풂).
   - S5 (ω_H0 0.3, F1 50, F2 −100, t2 0.1, 0.2 s, `n_steps` 200): X(0.101) = 0.013 − 0.0005 + 0.002 (1 − e^(−0.2)) (1e-10).
   - `back_stop=false`, F1 −50, 0.1 s: X(0.05) = −(0.05 − 0.01 (1 − e^(−5))) (1e-10).
   - 거울: Q1과 N3을 `direction=:negative`, F1 −50으로 돌리면 X는 부호만 반대, ω와 T는 같다 (1e-12).
5. 사건과 막힘 (DOPRI5 rtol 1e-10): 사건 수 N3 2, N6 2, Q1 2, Q4 1, Q6 1, S2 4, S4 3, S6 5 (B4 표와 같다). Q6: 기록 X의 최댓값 > 0.0135 (막힘에는 앞 멈춤 13 mm가 없다), 모든 기록의 T = 0. S2: X(0.5) < 0.003이고 T(0.5) = 0.
6. MD1~MD3 (DOPRI5 rtol 1e-10, `modal_dog_clutch_method`): 기준해 상대 오차 ≤ B1 한계, 사건 수 MD1 12, MD2 7, MD3 6.
7. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10, `modal_dog_clutch_method`): MD1~MD3 출력 차이 ≤ 1e-10 · max(1, 최대 크기), 사건 수 같음 (시제품 1.4e-14 이하).
8. Jacobian (`LocalView([1, 2, 3], 4:5, 1:1, 1:0, 1:1, 1:7)`, `NetworkPoint(z, x, Float64[], 0.0)`, z = [ω_H, ω_R, v_S, τ, q], x = [X]): `evaluate!`의 J를 z에 대한 중앙 차분 (간격 1e-7 max(1, |z_i|))과 비교한다 (|J − 차분| ≤ 1e-6 max(1, max|J|)). z = [0.7, 0.2, 3e-4, 0.3, 2.0], X 0.008. 모드: (1, 1), (2, 1), (3, 1), (2, 2), (1, 3), (2, 4), (2, 5), (2, 7), (2, 8). `direction=:negative` (X −0.008)로 (1, 1)과 (2, 4).
9. CLI: 예제 (MD1)가 fixture MD1 (DOPRI5 rtol 1e-8, atol 1e-11)과 `==`. CLI 키 (`model = "dynamicmodal"`)가 API 부품과 같은 결과를 낸다 (MD2와 MD3, 사례 글. MD3은 `maximum_step = 0.02`). `model = "clutch"`는 오류 ("unknown Dog Clutch model clutch; available: twomode, backlash, dynamicmodal"). `model = "dynamicmodal"`과 `shift_linkage` 키는 오류다.

## 벤치마크 (`benchmarks/bench_modal_dog_clutch.jl`, `run.jl`이 자동으로 찾는다)

줄 `MODAL_DOG_CLUTCH <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`. 상대 오차는 네 출력 [ω_H, ω_R, T, X]마다 (최대 절대 차이 / 기준 최대 크기)의 최대다 (기준 최대가 0이면 1로 나눈다). B4 줄은 `MODAL_PROBE <이름> <방법> torque=<최대 절대 차이> x=<최대 절대 차이> w=<ω_H, ω_R의 최대 절대 차이> skipped=<뺀 기록 수> events=<사건 수>`. 모든 풀이에 `modal_dog_clutch_method`를 쓴다 (B4는 그대로).

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ MD1 7e-8, MD2 2e-8, MD3 3e-9 (시제품 최대의 3배) |
| B3 사건 수 | 9개 풀이 (3방법 × 3 rtol) 모두 MD1 12, MD2 7, MD3 6 |
| B4 검은 상자 시험 | 8개 × DOPRI5, BDF (rtol 1e-10, atol 1e-13, `n_steps` 1000). 기록 시각이 Nuri 사건 시각과 1e-9 s 안이면 뺀다 (039와 같다). 토크 [N·m], X [m], ω [rad/s]의 최대 절대 차이 ≤ 아래 표, 사건 수 = 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MD1 | 3e-6, 2e-8, 6e-11 | 8e-5, 6e-7, 4e-9 | 6e-5, 9e-7, 2e-8 |
| MD2 | 6e-6, 1e-7, 6e-10 | 2e-5, 5e-7, 1e-8 | 2e-5, 5e-7, 1e-8 |
| MD3 | 3e-8, 6e-10, 5e-12 | 4e-6, 8e-8, 2e-9 | 3e-6, 7e-8, 2e-9 |

시제품 측정 (자동 절대 허용치 꺼짐, `measure.jl`, MD3은 최대 걸음 0.02 s):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MD1 | 6.74e-7, 6.30e-9, 1.94e-11 | 2.54e-5, 1.93e-7, 1.27e-9 | 1.92e-5, 2.79e-7, 5.10e-9 |
| MD2 | 1.97e-6, 3.03e-8, 1.73e-10 | 4.74e-6, 1.47e-7, 3.19e-9 | 5.04e-6, 1.37e-7, 3.19e-9 |
| MD3 | 9.86e-9, 1.68e-10, 1.52e-12 | 1.02e-6, 2.58e-8, 6.16e-10 | 6.78e-7, 2.09e-8, 6.33e-10 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): MD1 2.17e-8/2.05e-8/1.66e-8, MD2 9.88e-10/3.52e-9/3.52e-9, MD3 1.63e-10/7.00e-10/7.18e-10. Simscape 대 기준해: MD1 2.17e-8, MD2 9.26e-10, MD3 1.63e-10 (차이의 대부분은 Simscape 쪽이다).

B4 한계 (시제품 측정 최대 (DOPRI5와 BDF)의 3배를 유효 숫자 1개로 올림. 토크는 1e-14, X와 ω는 1e-12보다 작게 하지 않는다):

| 이름 | 토크 | X | ω | 사건 | 뺀 기록 | 시제품 (DOPRI5 / BDF) X, ω |
|---|---|---|---|---|---|---|
| N3 | 1e-14 | 9e-12 | 1e-12 | 2 | 0 | 3.7e-13 / 2.8e-12, 1.4e-17 / 5.2e-15 |
| N6 | 1e-14 | 2e-11 | 2e-12 | 2 | 0 | 9.4e-13 / 4.2e-12, 5.0e-13 / 5.1e-13 |
| Q1 | 1e-14 | 9e-12 | 1e-12 | 2 | 0 | 6.4e-13 / 2.8e-12, 2.9e-17 / 2.9e-17 |
| Q4 | 1e-14 | 8e-12 | 1e-12 | 1 | 0 | 9.4e-14 / 2.5e-12, 0 / 0 |
| Q6 | 1e-14 | 2e-10 | 1e-12 | 1 | 0 | 1.5e-12 / 5.5e-11, 0 / 8.5e-14 |
| S2 | 1e-14 | 9e-12 | 2e-12 | 4 | 1 | 1.6e-12 / 2.8e-12, 0 / 5.1e-13 |
| S4 | 1e-14 | 7e-12 | 1e-12 | 3 | 1 | 1.6e-12 / 2.1e-12, 2.9e-17 / 2.9e-17 |
| S6 | 1e-14 | 9e-12 | 6e-12 | 5 | 1 | 2.1e-12 / 2.9e-12, 7.3e-15 / 2.0e-12 |

시제품 토크 차이는 모두 3.4e-16 이하다. 사건 수와 뺀 기록 수는 DOPRI5와 BDF가 같다.

## 시험 속도 판정 (검수 에이전트, 2026-12-03, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`, 자동 절대 허용치 꺼짐, MD3 최대 걸음 0.02 s), MATLAB은 `simscape_modal_dog_clutch_timing.m`이다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| MD1 | 0.12 / 0.16 | 0.19 / 0.34 | 0.20 / 0.29 |
| MD2 | 0.068 / 0.13 | 0.085 / 0.13 | 0.078 / 0.13 |
| MD3 | 0.12 / 0.22 | 0.14 / 0.27 | 0.13 / 0.27 |

판정: 합격 (최대 0.34). 구현은 시제품보다 느려지면 안 된다 (모드 인코드·디코드에서 할당 금지, `evaluate!`에서 배열을 만들지 않는다). 최대가 0.7 이하이므로 검수의 번갈아 측정은 3회차다 (`docs/timing-method.md`).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~9, 벤치마크 B1~B4 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다). 되맞춤 경로를 더한 뒤에도 031~039의 줄 (`HARD_STOP`, `CLUTCH`, `DOG_CLUTCH`, `BACKLASH_DOG_CLUTCH` 등)은 문자까지 같아야 한다.
3. 루트 `Pkg.test()` 통과.
4. `modal_dog_clutch_work_precision.jl`이 CSV를 쓴다 (201줄). 속도 판정 (번갈아 측정 3회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/backlash_dog_clutch.jl` 364~365행 | `model = "dynamicmodal"`은 오류 "unknown Dog Clutch model dynamicmodal; available: twomode, backlash" | `model = "clutch"`은 오류 "unknown Dog Clutch model clutch; available: twomode, backlash, dynamicmodal" | dynamicmodal이 이제 지원된다 |
| `packages/NuriNetwork/test/dog_clutch.jl` 190~191행 CLI 오류 검사 | `model = "dynamicmodal"`은 오류 | `model = "clutch"`은 오류 | 같은 이유 |

`dog_clutch.jl` 183행 `DogClutch(; model=:dynamicmodal)` 오류는 그대로다 (API에서 Dynamic modal은 `ModalDogClutch`다). 기준값과 허용 오차는 바꾸지 않는다.

## 범위 밖

- Dog Clutch의 Friction clutch approximation 모델, Synchronizer: 다음 작업 (041, 042).
- PS 변속 연결: Simscape가 Dynamic modal에서 `shift_linkage`를 무시한다 (C16).
- 열 포트: 하지 않는다.
- 처음 결합에서 속도 차가 있을 때 Simscape의 평균 (초기화 결과, U3, U4): 따라 하지 않는다.
- 입력에만 기대는 감시 함수를 큰 걸음이 건너뛰는 일반 결함 (032 문제 1.6, 이 작업의 MD3): 다른 작업. 이 작업은 MD3에 최대 걸음을 준다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 법칙을 검은 상자 시험으로 정한다 | 소스가 암호화되어 있고 문서에 식이 없다. 시제품이 시험 17개를 X 5.5e-11, ω 2.8e-11, T 3.3e-16 이하로 재현한다 | 032, 036~039 |
| 되맞춤 경로를 인터페이스에 더한다 | 한 부품이 회전 잠김과 링 멈춤 두 곳에서 되맞춘다. 경로 1 기본값은 지금 계산과 같아 기존 결과가 바뀌지 않는다 | 038 (회전 잠김), 031 (멈춤 충돌) |
| 막힘에서 링 점성을 뺀다 | Q6가 c_b만 맞는다 (b_d를 더하면 4.3e-3 틀림) | 검은 상자 시험 |
| 막힘에서 결합에 u ≥ gap + ov도 요구한다 | MD3에서 Simscape는 u = 5.8 mm에서 막힘에 남는다 | 이 작업 |
| 속도 띠의 쪽을 모드에 둔다 | min 형태 감시는 빈 사건 9~11개를 냈다 | 038 (V 모양 감시를 둘로 나눔) |
| 충돌은 멈춤 쪽으로 움직일 때만, 떠날 때 위치를 맞춘다 | N6에서 반올림 X −4e-19로 다시 닿았다 | 031 (모서리 위치 맞춤) |
| 처음 결합의 속도 차는 운동량 보존 | Simscape의 평균은 초기화 충돌 경고와 함께 나온다 | 038 |
| MD3에 최대 걸음 t_end/50 | 앞 멈춤에 붙은 동안 큰 걸음이 입력 감시 함수의 교차 두 번을 건너뛴다. Simulink 기본 최대 걸음과 같다 | 032 C6 |
| 예제는 MD1과 DOPRI5 | 결합, 막힘, 앞·뒤 멈춤, 구동 토크를 모두 쓰고 희소·조밀 검사를 시제품으로 통과했다 | 038, 039 |
| B1, B2, B4 한계는 측정의 3배 | 023~039와 같은 규칙 | 039 |
| 번갈아 측정 3회차 | 시험 최대가 0.7 이하 (`docs/timing-method.md`) | 사용자 결정 (2026-12-03) |
