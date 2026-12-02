# 038 — Simscape Driveline Dog Clutch (Two-mode)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 3), `docs/tasks/032-*.md`(마찰 클러치의 잠김, 충격량 되맞춤 `velocity_reset`/`impulse_reset!`), `docs/tasks/035-clutch-threshold-guard.md`(감시 함수와 모드 정리 인터페이스), `docs/tasks/036-disc-brake.md`(암호화된 블록의 작업 형식)를 읽는다. 참고: `prototypes/038-dog-clutch/notes.md`(문서와 검은 상자 시험 결과), `prototypes/038-dog-clutch/dog_prototype.jl`(부품 `DogClutchP`와 모드 정리 패치), `prototypes/038-dog-clutch/dog_models.jl`(시험 모델 `build_model`), `prototypes/038-dog-clutch/reference.jl`(BigFloat 기준해), `prototypes/038-dog-clutch/nuri_wp.jl`(속도 시험), `benchmarks/matlab/simscape_dog_clutch.m`(Simscape 시험 모델 G1~G3), `benchmarks/matlab/simscape_dog_clutch_timing.m`(Simscape 속도 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 이름, 삼항 연산자, `@eval` 패치). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~037의 규칙은 그대로 둔다.

## 목표

1. Dog Clutch의 Two-mode 모델을 회로망 부품으로 더한다 (Simscape 소스 암호화, 법칙은 검은 상자 시험으로 정함).
2. 모드 정리 (시작과 사건 뒤)에서도 충격량 되맞춤을 부를 수 있게 회로망 인터페이스를 넓힌다 (부품이 고름, 기본 끔).
3. 시험 모델 G1~G3을 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Dog Clutch Two-mode (R2026a `dog_clutch.sscp` 암호화, 문서 `sdl/ref/dogclutch.html`, 열 포트 없음)

- 포트 H (허브, 1번), R (링, 2번), 회전. 입력 S (논리 신호 또는 변속 위치 z [m]). 출력 X.
- 내부 미지수 τ [N·m]: H에 주는 토크 (R에는 −τ). 상태 없음.
- 모드: 1 잠김 (ω_H − ω_R = 0, 강체, 토크 제한 없음), 2 풂 (τ = 0), 3 충격량 시험 (되맞춤 계산에서만, τ = −1, 032 `CLUTCH_PROBE_MODE`와 같은 뜻). 처음 모드는 2이고 시작 모드 정리가 정한다.
- 결합 조건 E (검은 상자 시험, `notes.md`):
  - 논리 (`linkage = :logic`, Simscape "Logic-controlled"): S == 1 (정확히 1. 0.999, 1.001, 2, 0.5, −1은 결합하지 않음).
  - PS (`linkage = :position`, Simscape "Physical signal"): z ≥ gap + overlap.
  - 그리고 |Δω| ≤ w_thr, Δω = ω_H − ω_R.
- 결합하면 운동량 보존 충격으로 Δω = 0으로 맞춘다 (032 `impulse_reset!`의 계산과 같다. 기어로 반사된 관성과 시작 시점도 같은 규칙으로 Simscape와 맞음).
- 풂 조건: 논리 S == 0 (정확히 0. 0.5, 0.999, −1, 2는 풀지 않음). PS z < gap. 그 밖의 S 값에서는 지금 모드를 유지한다 (이력).
- 시작: `initial_state_engaged`와 관계없이 시작 모드 = E (참이면 충격). Simscape의 `initial_state_engaged`는 Two-mode에서 결과에 영향이 없다 (시험 Q3, U1, U2). Nuri에는 이 매개변수를 두지 않는다.
- 출력 X: 논리는 잠김 1, 풂 0. PS는 풂 min(max(z, 0), gap + overlap), 잠김 min(max(z, 0), gap + h) [m].
- 감시 함수 3개, 방향 (+1, +1, +1):
  - 풂 모드: g1 = w_thr − Δω, g2 = w_thr + Δω. 논리: S == 1이 아니면 둘 다 −1. PS: g1 = min(w_thr − Δω, z − gap − overlap), g2 = min(w_thr + Δω, z − gap − overlap). g3 = −1.
  - 잠김 모드: g1 = g2 = −1. g3 = 논리: S == 0이면 1, 아니면 −1. PS: gap − z.
  - |Δω|에 대한 V 모양 함수 w_thr − |Δω| 하나를 쓰면 안 된다: 한 걸음이 띠 [−w, w]를 건너뛰면 걸음 양 끝이 모두 음수라 교차를 놓친다 (시제품 시험 A에서 결합하지 않음).
- `next_mode` (5인자)와 `velocity_reset`: 풂 모드의 감시 1, 2는 E와 |Δω| ≤ w_thr를 그 점에서 확인한다. 참이면 `velocity_reset`이 `(1, 0.0, nothing)` (잠김, 목표 Δω 0)을 돌려주고, 거짓이면 모드를 바꾸지 않는다 (`nothing`). 잠김 모드의 감시 3은 모드 2로 바꾼다 (되맞춤 없음).
- `reset_free_mode`는 2, `reset_probe_mode`는 3. `resolves_after_reset`는 기본값 (false). `is_linear`는 true.
- w_thr = Inf를 받는다 (Simscape도 받음). 그때 g1, g2는 논리에서 Inf, PS에서 z − gap − overlap이다.
- Simscape 검사 (`dog_checks.m`): w_thr > 0 (Inf 허용). PS 방식만: gap > 0, overlap > 0, h > 0, overlap < h. 논리 방식은 위치 매개변수를 검사하지 않는다 (overlap 0도 받음).
- Simscape의 다른 세 모델 (Friction clutch approximation, Dynamic with backlash, Dynamic modal)은 이 작업에서 오류다.

### 모드 정리 되맞춤 (회로망 인터페이스, `component_interface.jl`, `mode_settling.jl`, `network_block.jl`)

- 현재 충격량 되맞춤은 부품 감시 함수 사건 (`apply_event!` → `velocity_reset` → `impulse_reset!`)에서만 불린다. 시작 (`start_mode!`)과 다른 블록 사건 뒤의 모드 정리 (`refresh_mode!` → `settle_network_modes!`)는 `next_mode`만 부른다. 그래서 논리 입력 계단이나 시작에서 결합하면 속도 차가 남는다.
- 새 인터페이스 `resets_while_settling(component)`: 기본 false. `DogClutch`는 true.
- `settle_network_modes!(work, block, x, u, t, probe=nothing; reset=false)`: `reset`이 참이고 부품이 `resets_while_settling`이면, 방향이 0이 아닌 감시 함수의 값이 양수일 때 먼저 그 점 (탐침점이 아닌 현재 점 p, 회로망을 다시 푼 해)에서 `velocity_reset`을 부른다. 요청이 있으면 `impulse_reset!(p.x, block, p.u, p.t, work, i, component, view, request)`로 상태 x를 고치고 다음 정리 회차로 간다 (모드 바뀜으로 센다). 요청이 없으면 지금처럼 `next_mode`를 쓴다.
- `reset`이 거짓이고 부품이 `resets_while_settling`이면, 양수 감시 함수에 대해 `velocity_reset`이 요청을 돌려주는 모드 바뀜은 하지 않는다 (그 감시 함수를 건너뛴다). 되맞춤 없이 잠김으로 바꾸면 "inconsistent dependent states" 오류가 난다 (시제품에서 확인).
- `NuriSystem.refresh_mode!`와 `NuriSystem.start_mode!`의 `NetworkBlock` 메서드는 `reset=true`로 부른다. `NuriSystem.derivatives!`와 `NuriSystem.outputs!`의 `NetworkBlock` 감싸개는 `settle_network_modes!`를 `reset=false`로 직접 부른다 (상태 x를 바꾸면 안 된다).
- 기존 부품은 모두 `resets_while_settling` = false라서 기존 결과는 비트 단위로 같아야 한다 (합격 기준 2).
- 시제품: `dog_prototype.jl`의 `@eval NuriNetwork begin ... end` 블록이 이 변경이다 (기존 함수 전체를 다시 정의한 것. 패키지에서는 기존 함수에 위 분기만 더한다).

### 시험 모델 (`simscape_dog_clutch.m`, `dog_models.jl`, 2026-12-02, Simscape ode15s RelTol 1e-10, AbsTol 1e-12)

| 모델 | 구성 (시제품 `build_model`과 같다. 부품 순서도 같다) | 시간 | 모드 바뀜 | Simscape 대 기준해 |
|---|---|---|---|---|
| G1 | 논리. 관성 H 0.5 (5 rad/s), 관성 R 1 (0), Dog Clutch (H − R), 감쇠 0.2 (H − 기준), 0.1 (R − 기준), 토크 1 (H), 4 (R). S = 계단의 합: 0.52 s에 1, 3.03 s에 0, 3.12 s에 1 | 5 s | 1.1868 결합 (속도 띠), 3.03 풂, 3.12 결합 (계단, 충격) | 6.1e-11 |
| G2 | 논리. 관성 H 1 (0.3 rad/s), 관성 R 2 (0), Dog Clutch (H − r), Simple Gear 비 3 (r − 관성 R, 반대 방향), 스프링 4 (관성 R − 기준), 토크 0.5 sin 3t (H). S: 0.21 s에 1, 2.53 s에 0, 3.47 s에 1 | 6 s | 0.21 결합 (계단, 충격), 2.53 풂, 4.1532 결합 (속도 띠) | 7.8e-10 |
| G3 | PS. 관성 H 0.4 (3 rad/s), 관성 R 0.6 (3.8 rad/s), Dog Clutch (H − R), 감쇠 0.05, 스프링 0.5 (R − 기준), 토크 0.6 sin 2t (H). z = 0.008 + 0.007 sin 1.5t [m] | 6 s | 0.2550 결합 (아래에서 띠), 2.6248 풂 (z < 3 mm), 5.3917 결합 | 6.7e-10 |

- 출력: [ω_H, ω_R, X] (회로망 출력 1, 3, 5행: 센서 H의 각속도, 센서 R의 각속도, Dog Clutch X). 기록 101개. 계단 시각은 기록 시각과 겹치지 않는다 (Simscape는 사건 시각의 기록에 사건 뒤 값, Nuri는 사건 앞 값을 쓴다).
- 계단은 `Step(t, 0, Δ; zero_crossing=true)`의 합 (`Sum`)이다. G3의 z와 사인 토크는 `SineWave`다.
- 기준해 (`reference.jl`): 손 미분식 (풂·잠김 모드), 운동량 보존 충격, 계단 시각 나누기, 감시 함수 이분법 120회. 128비트 BigFloat 고정 간격 RK4, 기록 간격당 2000, 4000, 8000걸음의 두 단계 외삽 (두 단계 차이 G1 6.7e-33, G2 3.1e-27, G3 3.7e-28). 모드 바뀜 시각은 Nuri와 같다.
- 파일: `benchmarks/data/dog_clutch_reference_<G1, G2, G3>.csv`, `benchmarks/data/simscape_dog_clutch_<G1, G2, G3>.csv`.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/dog_clutch.jl`: `DogClutch` (위 법칙, 검사, docstring에 식, 모드, 단위). 내보낸다. 키워드와 기본값:
   - `model=:two_mode` (다른 값은 "only the two-mode Dog Clutch model is supported" 오류. Simscape의 `clutch`, `backlash`, `dynamicmodal`은 다음 작업)
   - `linkage=:logic` (`:logic` 또는 `:position`)
   - `engagement_threshold_rad_s=5 * 2pi / 60` (w_thr, Simscape `w_threshold` 5 rpm)
   - `ring_hub_gap_m=0.003`, `tooth_height_m=0.01`, `engagement_overlap_m=0.003`
2. 인터페이스 변경 (위 "모드 정리 되맞춤"): `component_interface.jl`에 `resets_while_settling` (docstring, 내보냄), `mode_settling.jl`의 `settle_network_modes!`와 `settle_one_mode!`에 `reset` 분기, `network_block.jl`의 네 메서드.
3. CLI (`network_case.jl`) 타입 `dog_clutch`, 키 (Simscape 이름, 값은 SI): `model` ("twomode"만, 다른 값은 오류), `shift_linkage_twomode` ("logic" → `:logic`, "PS" → `:position`), `w_threshold`, `ring_hub_gap`, `tooth_height`, `engagement_overlap`.
   - 주의: 지금 `network_component_from_params`는 키 `model`을 모두 Hard Stop 모델 표 (`HARD_STOP_MODELS`)로 보낸다. `dog_clutch`는 그 분기 앞에서 생성자로 골라 (`constructor === DogClutch && key === :model`, `DiscFrictionClutch`의 `unidirectional`과 같은 방식) 새 표 `DOG_CLUTCH_MODELS = (twomode=:two_mode,)`로 바꾼다. 알 수 없는 값은 기존 `case_entry` 오류 ("unknown Dog Clutch model ..."). 기존 Hard Stop 오류 문장 (`friction_stop.jl` 테스트)은 바뀌면 안 된다.
   - `shift_linkage_twomode`도 새 표 `DOG_CLUTCH_LINKAGES = (logic=:logic, PS=:position)`로 바꾼다 (`Symbol(value)`가 아니다).
   - `w_threshold`는 Inf를 받으므로 유한 검사 도우미 (`finite_mechanical_parameter` 등)를 이 값에 쓰지 않는다 (NaN은 오류).
4. 예제 `examples/system/dog_clutch.toml`: 모델 **G1** (블록 `step` 셋 → `sum` → `physical_network`, `constant` 둘), method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 5, n_steps = 100. 계단 블록은 영점 교차를 켠다 (기존 `step` 블록 키 `zero_crossing = true`). 예제를 모두 도는 기존 검사 세 개를 확인한다: `bench_system_speed.jl` 이름 목록에 `dog_clutch`, `system_speed.jl`의 "희소와 밀집 BDF 끝 값" (사건 없이 `solve_ode`로 풀므로 풂 모드에 머문다. 풂 모드는 선형이라 문제없다), `sparse_network.jl`.
5. 공용 파일 `benchmarks/dog_clutch_fixtures.jl`: G1~G3 (패키지 부품, 부품 추가 순서와 이름은 시제품 `build_model`과 같다), 출력 행 [1, 3, 5], 기준·Simscape CSV 읽기, 상대 오차.
6. 속도 측정 `benchmarks/compare/dog_clutch_work_precision.jl`: 문제 G1~G3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46. CSV 3 × 67 = 201줄. 자동 절대 허용치는 끈다 (기본값).
7. `alternating_timing.jl`의 `MEASUREMENTS`에 `"dog_clutch"`: MATLAB 함수 `simscape_dog_clutch_timing`, 쌍 셋, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/dog_clutch.jl`, `runtests.jl`에 더한다)

풀이는 따로 적지 않으면 DOPRI5 rtol 1e-10, atol 1e-12이다. "계단"은 `Step(t, 0, Δ; zero_crossing=true)`, 여러 계단은 `Sum`으로 더한다. 관성 H (J_H, ω_H0)와 관성 R (J_R, ω_R0)를 Dog Clutch (H − R)로 잇는 모델을 "두 관성 모델"이라 한다 (센서 H, 센서 R, 필요하면 R에 `ControlledTorqueSource`).

1. 인터페이스: `DogClutch()`는 포트 2 (회전), 입력 1, 출력 1, 내부 미지수 1, 상태 0, 감시 함수 3, 방향 (1, 1, 1), `is_linear` true, 처음 모드 2, `resets_while_settling` true. 기존 부품 (`FundamentalFrictionClutch()`, `RotationalHardStop()`)은 `resets_while_settling` false.
2. 검사 오류 (경계값은 Simscape가 거부하는 값만): w_thr 0, −1, NaN. `linkage=:position`에서 gap 0, overlap 0, h 0, overlap 0.01 (= h), overlap 0.012 (> h). `model=:clutch`, `linkage=:foo`. 오류가 아닌 것: `linkage=:logic`과 overlap 0, w_thr Inf. CLI: `model = "backlash"`는 오류.
3. 결합 규칙 (두 관성 모델, 1e-12 · max(1, |값|) 안에서):
   - (a) J_H 1 (1), J_R 2 (0.8), S 계단 1 (1 s), 3 s: 끝 ω_H = ω_R = 0.8666666666666667 (운동량 보존, Simscape 시험 B와 같음).
   - (b) J_H 1 (0.4), J_R 1 (0), S 계단 1 (1 s): 끝 0.2, 0.2. 같은 모델에서 ω_H0 0.6이면 끝 0.6, 0 (결합 안 함).
   - (c) J_H 1 (10), J_R 1 (0), R에 토크 2 (계단 0 s), S 계단 1 (0.5 s), 8 s: 끝 ω_H = ω_R = 13 (1e-9), 결합 시각 (10 − w_thr)/2의 사건이 있다 (1e-9).
   - (d) S 값: J_H 1 (0.4), J_R 1 (0), S 계단 0.5 / 2 / −1 (1 s): 결합 안 함 (끝 0.4, 0). S 1 (1 s) 다음 2 s에 S를 0.5로 (계단 −0.5), R에 토크 0.1 (1.5 s): 끝 ω_H = ω_R (풀리지 않음). 같은 모델에서 2 s에 S를 0으로: 끝 ω_H ≠ ω_R (풂).
   - (e) 시작: J_H 1 (1), J_R 1 (0.8), S 계단 1 (0 s), 1 s: 첫 기록 (t = 0)과 끝에서 ω_H = ω_R = 0.9. 같은 모델에서 ω_H0 = 1.6 (차이 > w_thr)이면 첫 기록 1.6, 0.8 (결합 안 함).
   - (f) 기어: 관성 H 1 (0.4) — Dog Clutch (H − r) — Simple Gear 비 2 (r − j) — 관성 1 (j, 0), S 계단 1 (1 s), 2 s: 끝 ω_H = 0.32, ω_j = −0.16 (Simscape 시험 T3과 같음).
   - (a2) (a)를 영점 교차 없는 계단 (`Step(1, 0, 1)`)으로 바꿔도 끝 값이 같다 (DOPRI5, BDF rtol 1e-8. 시제품 확인).
   - (h) w_thr = Inf: J_H 1 (10), J_R 1 (0), S 계단 1 (1 s), 2 s: 끝 5, 5.
   - (i) BDF, NDF (rtol 1e-8, atol 1e-11)로 (e)를 풀어도 첫 기록 0.9, 0.9 (1e-10).
   - (g) PS: `linkage=:position`, J_H 1 (0.4), J_R 1 (0), z = 0.01 t − 0.02 (t − 2)·[t > 2] (Ramp 둘의 차, 시제품 `ramp`), R에 토크 0.1 (2.5 s), 4 s: 결합 사건 t = 0.6 (z = 6 mm, 1e-9), 풂 사건 t = 3.7 (z = 3 mm, 1e-9), 끝 ω_H 0.26, ω_R 0.29 (1e-9).
4. 출력 X: (b)의 결합 전후 X는 0, 1. (g)에서 t = 0.3 (z 3 mm, 풂) X = 0.003, t = 1.0 (z 10 mm, 잠김) X = 0.01, t = 1.9 (z 19 mm, 잠김) X = 0.013, 결합 전 z = 10 mm인 경우 (ω_H0 2, 결합 안 함) X = 0.006. 기록 시각을 n_steps로 맞춘다. 허용치 1e-12.
5. G1~G3 (DOPRI5 rtol 1e-10): 기준해 상대 오차 ≤ B1 한계, 사건 수 G1 4, G2 4, G3 4 (계단 블록 사건 포함, 시제품과 같다).
6. 상태 보존: (e)의 모델 (S 1, |Δω| < w_thr) 회로망 블록에서 `NuriSystem.derivatives!`와 `NuriSystem.outputs!`를 처음 상태 (ω 1, 0.8)와 입력 [1]로 부르면 오류가 없고, 상태 x가 바뀌지 않고, 출력의 X는 0 (풂 모드에 머묾), 센서 각속도는 1과 0.8이다 (시제품 확인).
7. 희소·조밀 (`linear_solver=:sparse`와 `:dense`, DOPRI5 rtol 1e-10): G1~G3 출력 차이 ≤ 1e-11 · max(1, 최대 크기), 사건 수 같음.
8. CLI 예제 (G1)가 fixture G1 (DOPRI5 rtol 1e-8, atol 1e-11)과 `==`. CLI 키가 API 부품과 같은 결과를 낸다 (G3, 그리고 3 (b)의 논리 모델).

## 벤치마크 (`benchmarks/bench_dog_clutch.jl`, `run.jl`이 자동으로 찾는다)

줄 `DOG_CLUTCH <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<사건 수>`. 상대 오차는 세 출력 [ω_H, ω_R, X]마다 (최대 절대 차이 / 기준 최대 크기)의 최대다.

| 검사 | 판정 |
|---|---|
| B1 기준해 | 3개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ G1 9e-10, G2 2e-8, G3 7e-9 (시제품 최대의 3배) |
| B3 사건 수 | rtol 1e-10의 세 방법 모두 G1 4, G2 4, G3 4 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| G1 | 6e-8, 4e-9, 3e-11 | 5e-6, 2e-8, 7e-10 | 6e-6, 3e-8, 9e-10 |
| G2 | 8e-6, 1e-7, 1e-9 | 4e-5, 8e-7, 3e-8 | 2e-5, 6e-7, 2e-8 |
| G3 | 4e-6, 3e-8, 8e-10 | 2e-5, 3e-7, 6e-9 | 1e-5, 3e-7, 6e-9 |

시제품 측정 (자동 절대 허용치 꺼짐):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| G1 | 1.82e-8, 1.04e-9, 8.93e-12 | 1.55e-6, 3.64e-9, 2.19e-10 | 1.73e-6, 9.95e-9, 2.94e-10 |
| G2 | 2.40e-6, 3.24e-8, 3.33e-10 | 1.01e-5, 2.50e-7, 6.75e-9 | 4.76e-6, 1.97e-7, 5.41e-9 |
| G3 | 1.11e-6, 7.22e-9, 2.60e-10 | 3.66e-6, 8.79e-8, 1.93e-9 | 3.21e-6, 8.34e-8, 1.82e-9 |

Simscape 차이 (rtol 1e-10, DOPRI5/BDF/NDF): G1 6.1e-11/1.8e-10/2.9e-10, G2 7.5e-10/6.2e-9/4.8e-9, G3 6.6e-10/2.3e-9/2.2e-9.

## 시험 속도 판정 (검수 에이전트, 2026-12-02, 1회차)

같은 정확도의 시간 비 (Nuri ÷ MATLAB, 점마다의 비, 중앙/최대). Nuri는 시제품 (`nuri_wp.jl`, 자동 절대 허용치 꺼짐), MATLAB은 `simscape_dog_clutch_timing.m`이다.

| 모델 | dopri5/ode45 | bdf/ode15s | ndf/ode15s |
|---|---|---|---|
| G1 | 0.022 / 0.023 | 0.023 / 0.029 | 0.024 / 0.030 |
| G2 | 0.031 / 0.062 | 0.052 / 0.099 | 0.050 / 0.10 |
| G3 | 0.020 / 0.037 | 0.023 / 0.042 | 0.023 / 0.043 |

판정: 합격 (최대 0.10).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다). 인터페이스 변경은 기본 끔이라 기존 결과가 비트 단위로 같아야 한다.
3. 루트 `Pkg.test()` 통과.
4. `dog_clutch_work_precision.jl`이 CSV를 쓴다 (201줄). 속도 판정 (번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음. 기존 테스트의 `refresh_mode!`, `start_mode!` 감싸개 (`interface.jl`, `sparse_network.jl`)는 위치 인자만 쓰므로 그대로 동작해야 한다.

## 범위 밖

- Dog Clutch의 Friction clutch approximation, Dynamic with backlash, Dynamic modal 모델 (Synchronizer가 쓰는 세 모델): 다음 작업.
- 열 포트: 하지 않는다.
- 속도 원천에 바로 이은 결합 (Simscape 시험 T2): Nuri의 기존 한계 "dependent states driven by inputs"로 풀리지 않는다. 테스트하지 않는다.
- 클러치 포트가 질량 없는 마디인 결합 (Simscape 시험 T1, 스프링 — 클러치): Nuri에서 "inconsistent dependent states"로 풀리지 않는다 (시제품 확인). 테스트하지 않는다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 법칙을 검은 상자 시험으로 정한다 | 소스가 암호화되어 있고 문서에 Two-mode 모드 차트 규칙이 없다 | 032, 036, 037 |
| Two-mode를 먼저 한다 | 블록의 기본 모델이고 매개변수가 적다. 나머지 세 모델은 Synchronizer와 같이 다음 작업에서 한다 | 묶음 3 계획 |
| S == 1, S == 0의 정확한 비교 | Simscape가 0.999, 1.001, 0.5, 2, −1을 모두 "그대로 유지"로 다룬다 (시험 G, L, Q, R) | 검은 상자 시험 |
| 결합 감시 함수를 둘로 나눈다 | V 모양 함수는 한 걸음이 띠를 건너뛸 때 교차를 놓친다 (시제품 시험 A에서 결합 실패) | 037 (꺾임 감시) |
| 모드 정리 되맞춤은 부품이 고르고 기본 끔 | 입력 계단과 시작의 결합에 운동량 보존이 필요하다 (Simscape B, Q3, Q5, Q6과 같음). 기본 끔으로 기존 결과를 지킨다 | 035 (인터페이스 확장, 기존 결과 불변) |
| `derivatives!`/`outputs!` 감싸개는 되맞춤 안 함 | 출력·도함수 계산이 상태를 바꾸면 안 된다 | 검토 의견 |
| 예제는 G1과 DOPRI5 | 사건 없는 희소·조밀 검사에서 풂 모드 (선형)에 머물러 안전하다 (메모 12) | 037 1.1 |
| B1 한계는 측정의 3배 | 023~037과 같은 규칙 | 037 B1 |
