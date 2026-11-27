# 018 — ARGESIM C21 줄 진자 (구조 변경 이벤트)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/015-state-events.md`, `docs/tasks/017b-electrical-network.md`의 6절(시작 탐침), `docs/tasks/017c-fixed-step-events.md`를 읽는다. 참고 시제품은 `prototypes/018-rope-pendulum/`의 `rope_pendulum_block.jl`(블록), `reference.jl`(기준해), `pendulum_check.jl`, `pendulum_work_precision.jl`, `pendulum_fixed_orders.jl`(측정)이다. 시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 004~017c의 규칙은 그대로 둔다.

## 목표

1. NuriSystem에 ARGESIM C21 4절의 줄 진자 블록 `RopePendulum`을 더한다. 흔들림(자유도 1)과 낙하(자유도 2)를 사건으로 바꾸는 구조 변경 시스템이다. 최대 상태 공간 방식으로 만든다: 상태 6개를 늘 두고, 쓰지 않는 구간의 상태는 미분을 0으로 고정한다.
2. C21의 과제 "기본 모의"(정지 시각), "풀이기 의존성", "외부 에너지 공급"(반동 계수 γ)을 자체 고정밀 기준해와 출판 해답(Modelica, Simulink)으로 검증한다.
3. 같은 정확도에서 MATLAB `ode45`, `ode15s`보다 빠르다 (`docs/timing-method.md`).

## 배경

### 정의 (Körner, Breitenecker, SNE 26(2), 2016, 식 (39)~(46))

φ는 위쪽 수직에서 잰 각이다 (φ = 0이 꼭대기, φ = π가 가장 낮은 점). 질량 m, 감쇠 k, 줄 길이 l, 중력 g.

- 흔들림: φ̈ = (g/l) sin φ − (k/m) φ̇. 줄 힘 F = m (l φ̇² − g cos φ) (식 (41)).
- 낙하: m ẍ = −k ẋ, m ÿ = −m g − k ẏ. 위치는 x = l sin φ, y = l cos φ (y가 위쪽).
- 사건 F (흔들림 → 낙하): F가 아래로 0을 지난다 (식 (45)).
- 사건 S (낙하 → 흔들림): x² + y² − l²가 위로 0을 지난다 (식 (46)).
- 전환 (Modelica 해답, Disselkamp 외, SNE 28(2), 2018, 47쪽과 같다):
  - F: x = l sin φ, y = l cos φ, ẋ = l φ̇ cos φ, ẏ = −l φ̇ sin φ.
  - S: φ = atan2(x, y) (연속이 되도록 2π의 정수배를 더한다), φ̇ = (y ẋ − x ẏ) / l². 반지름 방향 속도는 버린다.
- ψ = φ − π를 [−π, π]로 줄인 값 (가장 낮은 점에서 잰 각).
- 표준 값: m = 1.5 kg, k = 0.9 kg/s, l = 1 m, g = 9.81 m/s², φ(0) = π/4, φ̇(0) = 15 1/s.
- 기본 모의: 흔들림 중 φ̇ = 0인 시각(꼭대기)에서 |ψ| ≤ π/10인 첫 시각이 정지 시각이다.
- 외부 에너지 공급: 정지 뒤 첫 ψ = 0 통과에서 φ̇ ← γ φ̇. γ는 (i) 처음과 같은 운동 (이동 거리 D = 5π/4 뒤 |φ̇| = 15), (ii) 다음 낙하가 가장 높은 점(이 명세의 φ ≡ 0 mod 2π, ψ = ±π)에서 시작 (D = π, |φ̇| = √(g/l)), (iii) 회전 뒤 가장 높은 점에서 낙하 (D = 3π, |φ̇| = √(g/l)). 정의 원문은 (ii)를 "φ = π"로 적었는데, 이것은 가장 낮은 점에서 잰 각이다. (iii)의 원문 "두 바퀴 회전"은 모호하다. Modelica 해답과 같이 가장 짧은 해석 D = 3π를 쓴다 (문제 기록 018 1.3).

### 자체 기준해 (`prototypes/018-rope-pendulum/reference.jl`, 2026-11-27)

BigFloat 256비트. 흔들림은 40차 테일러 급수(걸음 1/256 s, sin φ와 cos φ 계수는 점화식), 낙하는 닫힌 해, 사건 시각은 BigFloat 근 찾기다. 512비트·56차·1/512 s와 30자리까지 같다. 파일: `benchmarks/data/c21_pendulum_events.csv` (사건 종류 F, S, apex, stop, bottom과 시각, 상태), `benchmarks/data/c21_pendulum_kick.csv` (γ).

| 값 | 자체 기준해 | Modelica 해답 (2018) | Simulink 해답 (2021) |
|---|---|---|---|
| F 시각 [s] | 1.92199901978636 | — | — |
| S 시각 [s] | 2.66149889405836 | — | — |
| 정지 시각 [s] | 7.59627140587139 | 7.5962714 | 7.5965376 (2.7e-4 틀림) |
| γ (i) | −21.99113444 | −21.9911 | 같음 |
| γ (ii) | −10.15012246 | −10.1501 | 같음 |
| γ (iii) | −14.19817120 | −14.1982 | 같음 |

γ는 Modelica 해답과 같은 방법으로 구한다: 반동 지점(가장 낮은 점)에서 이동 거리 D 뒤 |φ̇| = ω_f가 되는 처음 각속도 ω₀를 흔들림 식을 거꾸로 적분해 찾고, γ = ω₀ / (반동 직전 φ̇). (i) D = 5π/4, ω_f = 15, (ii) D = π, ω_f = √(g/l), (iii) D = 3π, ω_f = √(g/l). 방향은 반동 직전 운동과 반대다 (γ < 0, 출판값과 같다).

### 시제품 측정 (`rope_pendulum_block.jl`, 2026-11-27)

- DOPRI5, BDF, NDF (atol = 1e-3 rtol), t_end = 10 s: F 1번, S 1번, 꼭대기 7번. F, S, 꼭대기 시각의 최대 오차: DOPRI5 1.05e-5 / 2.80e-8 / 2.29e-10 (rtol 1e-6 / 1e-8 / 1e-10), BDF 1.98e-5 / 3.15e-7 / 5.71e-9, NDF 3.42e-5 / 1.31e-7 / 5.29e-9.
- 반동 (DOPRI5 1e-10, 기준 γ): (i) 반동 뒤 첫 F의 |ψ|, |φ̇|가 처음 F와 같다. (ii) π를 돈 뒤 꼭대기에서 낙하 (각 오차 1.3e-7 rad). (iii) 3π를 돈 뒤 꼭대기에서 낙하 (1.8e-7 rad).
- 고정 간격 (017c), F, S, 꼭대기 5개(< 8 s)의 최대 오차: Heun 차수 1.99, 2.00, 2.00 (h = 2e-3 … 2.5e-4), RK4 3.96, 3.98, 3.99 (h = 1e-2 … 1.25e-3).
- Euler는 맞지 않는다: F 순간 줄 힘이 0이라 실제 느슨함 x² + y² − l²은 시간의 3제곱으로 자라지만, Euler 걸음은 접선 방향으로 곧게 나가 반지름이 h²v²만큼 커진다. 그래서 S가 F와 같은 시각에 잘못 일어난다 (문제 기록 018 1.2). 이 작업은 Euler를 판정하지 않는다.
- 시간 한 회차 (시제품 대 MATLAB R2026a `benchmarks/matlab/c21_pendulum.m`): DOPRI5 약 0.1 ms 대 `ode45` 약 1.2 ms, BDF·NDF 약 0.3~2 ms 대 `ode15s` 약 3~16 ms.

## 구현할 것

### 1. 새 파일 `packages/NuriSystem/src/rope_pendulum.jl`

```julia
RopePendulum(; mass_kg=1.5, damping_kg_s=0.9, length_m=1.0, gravity_m_s2=9.81,
    angle0_rad=π/4, rate0_rad_s=15.0, kick_factor=1.0, kick_amplitude_rad=π/10)
```

- 검사 (`ArgumentError`): 모든 값이 유한, mass_kg > 0, length_m > 0, damping_kg_s ≥ 0, gravity_m_s2 ≥ 0, kick_amplitude_rad > 0.
- 입력 0개. 상태 6개 [φ, ω, x, ẋ, y, ẏ]. 처음 상태는 [φ₀, ω₀, l sin φ₀, l ω₀ cos φ₀, l cos φ₀, −l ω₀ sin φ₀].
- 출력 8개: 1 φ [rad] (낙하 중에는 atan2(x, y)에 2π의 정수배를 더해 고정된 상태 φ와 가장 가까운 값), 2 φ̇ [1/s] (낙하 중에는 (y ẋ − x ẏ)/(x² + y²)), 3 x [m], 4 y [m], 5 ψ [rad], 6 줄 힘 F [N] (낙하 중 0), 7 느슨함 x² + y² − l² [m²] (흔들림 중 0), 8 모드 (흔들림 1.0, 낙하 0.0). 흔들림 중 x, y는 φ에서 계산한다.
- 모드 (가변 구조체): `falling`, `armed`, `kicked` (모두 처음 `false`).
- 미분: 흔들림은 φ̇ = ω, ω̇ = (g/l) sin φ − (k/m) ω, 나머지 0. 낙하는 φ, ω의 미분 0, ẋ' = −(k/m) ẋ, ẏ' = −g − (k/m) ẏ.
- 감시 함수 (반동 없음 `kick_factor == 1`이면 1~3, 있으면 1~4):

| 번호 | 흔들림 | 낙하 | 방향 | 종료 |
|---|---|---|---|---|
| 1 F | m (l ω² − g cos φ) | 1.0 | −1 | 예 |
| 2 S | −1.0 | x² + y² − l² | +1 | 예 |
| 3 꼭대기 | ω | 1.0 | 0 | 반동이 있으면 예, 없으면 아니오 (관찰) |
| 4 가장 낮은 점 | sin φ | 1.0 | 0 | 예 |

- 사건 적용: 1 → 위 F 전환, `falling = true`. 2 → 위 S 전환, `falling = false`. 3 → `kicked`가 아니고 |ψ| ≤ kick_amplitude_rad이면 `armed = true`. 4 → `armed`이고 `kicked`가 아니고 cos φ < 0이면 ω ← γ ω, `kicked = true` (그 밖에는 바꾸지 않는다).
- `start_mode!`: F(x₀) < 0이면 낙하로 시작한다. F(x₀) = 0이면 탐침 상태의 F 부호를 쓴다. `refresh_mode!`는 기본(아무것도 하지 않음)을 쓴다 (사건이 정한 모드를 지킨다).
- `derivative_dependencies`: 시제품과 같다 (모드에 상관없는 합집합: φ̇ ← [2], ω̇ ← [1, 2], ẋ ← [4], ẋ' ← [4], ẏ ← [6], ẏ' ← [6]). `output_dependencies`: 모든 출력이 상태 1~6에 의존한다 (두 모드의 합집합을 넘는 안전한 상한. 시제품 목록은 상태 2가 빠져 틀렸다, 문제 기록 018 1.4).
- docstring에 지배방정식, 전환, 감시 함수, 출력 단위를 적는다. Euler(1차)는 F 직후 S를 잘못 낼 수 있다는 것을 한 줄로 적는다.

### 2. CLI 블록 종류 `rope_pendulum`

`register_block_type!("rope_pendulum", …)`. 키 `mass`, `damping`, `length`, `gravity`, `angle0`, `rate0`, `kick_factor`, `kick_amplitude` (모두 선택, 기본값은 위와 같다). 모르는 키는 기존 블록과 같은 방식으로 오류를 낸다. 예제 `examples/system/c21_pendulum.toml`: 블록 `pendulum` 하나, `[simulation]` t_end = 10, n_steps = 1000, method = "dopri5", relative_tolerance = 1e-10, absolute_tolerance = 1e-13. 머리 주석은 한국어 한 줄이다.

### 3. 시간 측정

- `benchmarks/compare/pendulum_work_precision.jl`: 시제품 `pendulum_work_precision.jl`과 같은 문제(0~8 s), 지표(scd = −log10(F, S 시각과 8 s 전 꼭대기 5개 시각의 최대 절대 오차)), 허용 오차(rtol = 10^−(3 + m/4), m = 4, 6, …, 32, atol = 1e-3 rtol), 시간 측정(0.1 s 묶음 7번, 처음 2번 버림)을 쓴다. CSV 열은 다른 측정과 같다. nfevals 열에는 0을 쓴다.
- `benchmarks/compare/alternating_timing.jl`에 측정 `"pendulum"`을 더한다: MATLAB 함수 `c21_pendulum` (이미 커밋함), 쌍 `("dopri5", "ode45")`, `("bdf", "ode15s")`, `("ndf", "ode15s")`, 보고만 할 쌍 없음.

## 단위 테스트

새 파일 `packages/NuriSystem/test/rope_pendulum.jl` (`runtests.jl`에 추가). 1~6은 DOPRI5 (rtol 1e-12, atol 1e-14)를 쓴다.

1. **작은 진폭.** φ₀ = π + 1e-3, ω₀ = 0, t_end = 6. 선형화 ψ̈ = −(g/l) ψ − (k/m) ψ̇의 φ̇ = 0 시각 tₙ = n π / ω_d (ω_d = √(g/l − (k/2m)²))와 꼭대기 사건 시각(5개)이 3e-7 s 안에서 같다 (시제품 1.05e-7 s, 비선형 보정 포함). F 사건 없음.
2. **낙하로 시작.** φ₀ = 0, ω₀ = 0 (꼭대기에 정지, F < 0). 처음 모드 출력 0.0. S 1번, 시각이 y(t) = l − (g/c) t + (g/c²)(1 − e^{−ct}) = −l (c = k/m)의 근(BigFloat 이분법)과 1e-12 s 안에서 같다 (시제품 1.05e-14 s). 끝에서 모드 1.0, |ψ| ≤ 1e-12, |φ̇| ≤ 1e-12.
3. **전환 (블록 함수 직접 호출).** 표준 값 블록. (가) 흔들림 상태 φ = 1.0, ω = 2.0에서 `apply_event!(…, 1, mode)` 뒤 모드가 낙하이고, 낙하 모드의 출력 φ, φ̇, x, y가 사건 전(흔들림 모드) 출력과 1e-12 안에서 같다. (나) 낙하 상태 x = l sin 2.5, y = l cos 2.5, ẋ = 1.0, ẏ = −0.5 (고정된 φ = 2.5 + 2π)에서 `apply_event!(…, 2, mode)` 뒤 모드가 흔들림이고 φ = 2.5 + 2π, ω = (y ẋ − x ẏ)/l²와 1e-12 안에서 같다. 출력 x, y는 바뀌지 않는다 (1e-12).
4. **반동 없음과 있음.** `kick_factor == 1`이면 감시 함수 3개, 꼭대기 사건은 관찰. 기준 γ (ii)로 t_end = 10: 반동이 한 번 (8.134299 s 근처, 기준 반동 시각과 1e-8 s 안), 반동 뒤 첫 F의 |ψ|가 π와 1e-6 안.
5. **CLI.** `run_case(load_case("examples/system/c21_pendulum.toml"))`가 API로 만든 같은 시스템의 `simulate` 결과와 `==`로 같다. 모르는 키 `masss`가 `ArgumentError`를 낸다.
6. **검사 오류.** mass_kg = 0, length_m = −1, damping_kg_s = −0.1, kick_amplitude_rad = 0, angle0_rad = NaN이 각각 `ArgumentError`를 낸다.

## 벤치마크

새 파일 `benchmarks/bench_rope_pendulum.jl`. 출력 줄은 `PENDULUM <검사> …` 형식이다. 기존 줄은 글자 하나도 바뀌지 않는다 (새 예제가 기존 구조 벤치마크에 더하는 `System speed 구조 c21_pendulum` 한 줄은 허용한다). 기준값, 출처, 한계의 근거를 코드 주석에 적는다.

| 검사 | 방법 | 판정 | 시제품 |
|---|---|---|---|
| B1 기본 모의 (t_end = 10, atol = 1e-3 rtol) | DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 | F 1번, S 1번, 꼭대기 7번. F, S, 꼭대기 시각의 최대 오차 ≤ 한계 (아래 표). 정지 시각(꼭대기 중 |ψ| ≤ π/10인 첫 시각)이 기준 정지 시각과 같은 꼭대기다 | 배경 |
| B2 출판값 | DOPRI5 1e-10 | 정지 시각 대 Modelica 7.5962714: ≤ 1e-7 s. Simulink 7.5965376과의 차이는 출력만 한다. 기준 γ 대 출판 γ (−21.9911, −10.1501, −14.1982): ≤ 5e-5 (출판값 반올림) | 5.9e-9 s |
| B3 반동 (기준 γ, t_end = 14) | DOPRI5 1e-10 | 반동 1번. (i) 반동 뒤 첫 F의 ||ψ| − |ψ_F,기준|| ≤ 1e-6 rad, ||φ̇| − |φ̇_F,기준|| ≤ 1e-6 1/s. (ii) 반동 뒤 첫 F의 |ψ| ≥ π − 1e-6, 이동 거리(F의 φ − 반동 사건의 φ)와 π의 차이 ≤ 1e-6. (iii) 같은 방법으로 3π | 1.3e-7, 1.8e-7 rad |
| B4 고정 간격 (t_end = 8, n_steps = 8/h) | Heun h = 2e-3, 1e-3, 5e-4, 2.5e-4. RK4 h = 1e-2, 5e-3, 2.5e-3, 1.25e-3 | F, S, 꼭대기 5개 시각의 최대 오차. 차수 Heun ≥ 1.9, RK4 ≥ 3.8. 가장 작은 걸음 Heun ≤ 5.5e-7, RK4 ≤ 2.0e-11 | 1.99~2.00, 4.95e-7 / 3.96~3.99, 1.82e-11 |

B1 한계 (최대 오차 [s], 시제품의 약 2배):

| | rtol 1e-6 | 1e-8 | 1e-10 |
|---|---|---|---|
| DOPRI5 | 2e-5 | 6e-8 | 5e-10 |
| BDF | 4e-5 | 6e-7 | 1.2e-8 |
| NDF | 7e-5 | 3e-7 | 1.1e-8 |

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~6과 벤치마크 B1~B4가 모두 통과한다.
2. `benchmarks/run.jl`의 기존 줄과 기존 CLI 예제 출력이 글자 하나도 바뀌지 않는다 (위의 새 예제 구조 줄 하나는 예외).
3. 루트 `Pkg.test()`가 통과한다.
4. 시간 (검수 에이전트가 실행): `alternating_timing.jl pendulum 10`에서 모든 쌍이 맞춘 점 5개 이상, 중앙값 ≤ 1.0. 기존 속도 판정 3가지(block_speed main 대비, events_system, electrical)는 기존 코드를 바꾸지 않으므로 다시 하지 않는다.
5. 보고서에 B1~B4 표와 한 회차의 `pendulum_work_precision.jl` 결과를 적는다.

## 범위 밖

- Euler로 이 문제를 맞게 푸는 것 (배경, 문제 기록 018 1.2).
- S 직후 줄 힘이 음수인 경우 (줄이 팽팽해지자마자 다시 느슨해짐). C21 표준 값에서는 일어나지 않는다.
- 색인 3 DAE 형식 (식 (47), (48))과 하이브리드 분해 방식.
- 일반 2D 다물체 블록 (단계 2의 Simscape Multibody는 묶음 범위 밖).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 최대 상태 공간 (상태 6개, 비활성 고정) | NuriSystem 블록은 상태 수가 고정이다. C21 정의와 ROADMAP 018이 이 방식을 든다 | `LimitedSecondOrderIntegrator`의 정지 모드 |
| 비활성 감시 함수에 상수 (±1) | 015 블록과 같은 규칙. 모드가 바뀌면 왼쪽 값을 다시 탐침하므로 상수에서 실제 값으로의 점프를 교차로 보지 않는다 | `LimitedSecondOrderIntegrator` |
| 꼭대기 사건은 반동이 있을 때만 종료 | 준비 상태는 `apply_event!`에서만 바꿀 수 있다. 반동이 없으면 관찰로 두어 재시작을 줄인다 | — |
| 기준해를 BigFloat 테일러 급수로 | 흔들림은 닫힌 해가 없다. 고차 급수는 걸음과 차수를 바꿔 자체 검사할 수 있다 | 015, 017b 기준해 |
| 정지 시각은 Modelica 값으로 판정 | 자체 기준해가 Modelica 값과 8자리 같고 Simulink 값과 2.7e-4 s 다르다 | 015 1.6 (출판값 재현 실패 기록) |
| Euler 제외 | F 순간의 3차 분리를 1차 방법이 풀지 못한다 | 문제 기록 018 1.2 |
